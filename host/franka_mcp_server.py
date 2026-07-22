#!/usr/bin/env python3
"""Network-facing MCP server for the Franka ROS stack.

This process intentionally runs outside the manually started ROS launch.  It can
therefore answer status requests while FCI is disabled and will never queue a
motion command for later execution.
"""

from __future__ import annotations

from contextlib import asynccontextmanager
from dataclasses import dataclass
import json
import logging
import math
import os
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

from mcp.server.fastmcp import FastMCP
from mcp.server.transport_security import TransportSecuritySettings
from starlette.applications import Starlette
from starlette.routing import Mount
import uvicorn


LOG = logging.getLogger("franka_mcp_server")


@dataclass
class Config:
    listen_host: str
    listen_port: int
    gateway_url: str
    gateway_timeout: float
    token: str
    allowed_hosts: set[str]
    allowed_origins: set[str]
    waypoint_output_rate: float
    enable_move_gripper: bool

    @classmethod
    def from_environment(cls):
        listen_host = os.environ.get("FRANKA_MCP_HOST", "172.16.0.1").strip()
        listen_port = int(os.environ.get("FRANKA_MCP_PORT", "8443"))
        configured_hosts = {
            host.strip()
            for host in os.environ.get("FRANKA_MCP_ALLOWED_HOSTS", "").split(",")
            if host.strip()
        }
        allowed_hosts = configured_hosts or {
            listen_host,
            "%s:%d" % (listen_host, listen_port),
        }
        origins = {
            origin.strip()
            for origin in os.environ.get("FRANKA_MCP_ALLOWED_ORIGINS", "").split(",")
            if origin.strip()
        }
        return cls(
            listen_host=listen_host,
            listen_port=listen_port,
            gateway_url=os.environ.get(
                "FRANKA_MCP_GATEWAY_URL", "http://127.0.0.1:8765"
            ).rstrip("/"),
            gateway_timeout=float(
                os.environ.get("FRANKA_MCP_GATEWAY_TIMEOUT", "2.0")
            ),
            token=os.environ.get("FRANKA_MCP_TOKEN", "").strip(),
            allowed_hosts=allowed_hosts,
            allowed_origins=origins,
            waypoint_output_rate=float(
                os.environ.get("FRANKA_MCP_WAYPOINT_OUTPUT_RATE", "200.0")
            ),
            enable_move_gripper=os.environ.get(
                "FRANKA_MCP_ENABLE_MOVE_GRIPPER", "false"
            ).strip().lower()
            in {"1", "true", "yes", "on"},
        )


class GatewayClient:
    def __init__(self, config):
        self.config = config

    def request(self, method, path, payload=None):
        body = None
        headers = {"Accept": "application/json"}
        if payload is not None:
            body = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            headers["Content-Type"] = "application/json"
        request = Request(
            self.config.gateway_url + path,
            data=body,
            headers=headers,
            method=method,
        )
        try:
            with urlopen(request, timeout=self.config.gateway_timeout) as response:
                response_body = response.read().decode("utf-8")
                return {
                    "transport_ok": True,
                    "status": response.status,
                    "body": json.loads(response_body),
                }
        except HTTPError as exc:
            try:
                response_body = exc.read().decode("utf-8")
                body_value = json.loads(response_body)
            except (OSError, UnicodeDecodeError, json.JSONDecodeError):
                body_value = {}
            return {
                "transport_ok": True,
                "status": exc.code,
                "body": body_value,
            }
        except (OSError, URLError, TimeoutError) as exc:
            return {
                "transport_ok": False,
                "status": None,
                "body": {
                    "ok": False,
                    "error_code": "ROS_GATEWAY_UNAVAILABLE",
                    "message": str(exc),
                },
            }


class Runtime:
    def __init__(self, config):
        self.config = config
        self.gateway = GatewayClient(config)

    def _gateway_status(self):
        result = self.gateway.request("GET", "/status")
        if not result["transport_ok"]:
            return None
        body = result["body"]
        return body if isinstance(body, dict) else None

    def status(self):
        gateway = self._gateway_status()
        gateway_fci = bool(gateway and gateway.get("fci_connected", False))
        fci_connected = gateway_fci
        robot_ready = bool(
            fci_connected and gateway and gateway.get("robot_ready", False)
        )
        if gateway is None:
            lifecycle_state = "ROS_STACK_UNAVAILABLE"
            last_error = "ROS gateway unavailable"
        elif gateway_fci:
            lifecycle_state = "RUNNING"
            last_error = ""
        else:
            lifecycle_state = "FCI_LOST"
            last_error = "FCI state unavailable"

        result = {
            "service_ready": True,
            "fci_connected": fci_connected,
            "robot_ready": robot_ready,
            # Keep the legacy field name for client compatibility.
            "supervisor_state": lifecycle_state,
            "robot_mode": (
                gateway.get("robot_mode")
                if gateway is not None
                else None
            ),
            "robot_mode_name": (
                gateway.get("robot_mode_name")
                if gateway is not None
                else None
            ),
            "current_errors": (
                gateway.get("current_errors", [])
                if gateway is not None
                else []
            ),
            "control_command_success_rate": (
                gateway.get("control_command_success_rate")
                if gateway is not None
                else None
            ),
            "state_age": gateway.get("state_age") if gateway else None,
            "ros_process_running": gateway is not None,
            "gateway_connected": gateway is not None,
            "last_error": last_error,
        }
        if gateway is not None:
            result["active_command"] = gateway.get("active_command")
            result["waypoint_output_rate"] = gateway.get(
                "waypoint_output_rate", self.config.waypoint_output_rate
            )
        return result

    @staticmethod
    def _validate_vector(values, name):
        if not isinstance(values, list) or len(values) != 7:
            return {
                "ok": False,
                "accepted": False,
                "error_code": "INVALID_REQUEST",
                "message": "%s must contain exactly 7 values" % name,
            }
        try:
            converted = [float(value) for value in values]
        except (TypeError, ValueError):
            return {
                "ok": False,
                "accepted": False,
                "error_code": "INVALID_REQUEST",
                "message": "%s contains a non-numeric value" % name,
            }
        if not all(math.isfinite(value) for value in converted):
            return {
                "ok": False,
                "accepted": False,
                "error_code": "INVALID_REQUEST",
                "message": "%s contains a non-finite value" % name,
            }
        return None

    def _control_guard(self):
        status = self.status()
        if not status["fci_connected"]:
            return {
                "ok": False,
                "accepted": False,
                "error_code": "FCI_DISCONNECTED",
                "message": "FCI is not connected; command was not queued",
                "status": status,
            }
        if not status["robot_ready"]:
            return {
                "ok": False,
                "accepted": False,
                "error_code": "ROBOT_NOT_READY",
                "message": "robot is not ready for motion",
                "status": status,
            }
        return None

    def get_robot_state(self, full=False):
        result = self.gateway.request("GET", "/state?full=%d" % int(full))
        if not result["transport_ok"]:
            return {
                "ok": False,
                "state_available": False,
                "error_code": "FCI_DISCONNECTED",
                "message": "ROS state gateway is unavailable",
                "status": self.status(),
            }
        body = result["body"]
        if not isinstance(body, dict):
            return {
                "ok": False,
                "state_available": False,
                "error_code": "INVALID_GATEWAY_RESPONSE",
            }
        body["state_available"] = bool(body.get("ok", False))
        if not body["ok"]:
            body["status"] = self.status()
        return body

    def joint_interpolation(self, target, duration=2.0):
        invalid = self._validate_vector(target, "target")
        if invalid:
            return invalid
        guard = self._control_guard()
        if guard:
            return guard
        try:
            duration_value = float(duration)
        except (TypeError, ValueError):
            return {
                "ok": False,
                "accepted": False,
                "error_code": "INVALID_REQUEST",
                "message": "duration must be numeric",
            }
        result = self.gateway.request(
            "POST",
            "/command/joint_interpolation",
            {"target": target, "duration": duration_value},
        )
        return result["body"]

    def waypoint_trajectory(self, waypoints, source_rate=40.0, output_rate=200.0):
        if not isinstance(waypoints, list) or not waypoints:
            return {
                "ok": False,
                "accepted": False,
                "error_code": "INVALID_REQUEST",
                "message": "waypoints must be a non-empty list",
            }
        for index, waypoint in enumerate(waypoints):
            invalid = self._validate_vector(waypoint, "waypoints[%d]" % index)
            if invalid:
                return invalid
        guard = self._control_guard()
        if guard:
            return guard
        result = self.gateway.request(
            "POST",
            "/command/waypoint_trajectory",
            {
                "waypoints": waypoints,
                "source_rate": source_rate,
                "output_rate": output_rate,
            },
        )
        return result["body"]

    def open_gripper(self):
        guard = self._control_guard()
        if guard:
            return guard
        result = self.gateway.request("POST", "/command/gripper/open", {})
        return result["body"]

    def close_gripper(self, force=None):
        guard = self._control_guard()
        if guard:
            return guard
        if force is None:
            result = self.gateway.request("POST", "/command/gripper/close", {})
        else:
            try:
                force_value = float(force)
            except (TypeError, ValueError):
                return {
                    "ok": False,
                    "accepted": False,
                    "error_code": "INVALID_REQUEST",
                    "message": "force must be numeric",
                }
            if not math.isfinite(force_value):
                return {
                    "ok": False,
                    "accepted": False,
                    "error_code": "INVALID_REQUEST",
                    "message": "force must be finite",
                }
            result = self.gateway.request(
                "POST", "/command/gripper/close_force", {"force": force_value}
            )
        return result["body"]

    def move_gripper(self, width):
        try:
            width_value = float(width)
        except (TypeError, ValueError):
            return {
                "ok": False,
                "accepted": False,
                "error_code": "INVALID_REQUEST",
                "message": "width must be numeric",
            }
        if not math.isfinite(width_value):
            return {
                "ok": False,
                "accepted": False,
                "error_code": "INVALID_REQUEST",
                "message": "width must be finite",
            }
        guard = self._control_guard()
        if guard:
            return guard
        result = self.gateway.request(
            "POST", "/command/gripper/move", {"width": width_value}
        )
        return result["body"]


class SecurityMiddleware:
    def __init__(self, app, config):
        self.app = app
        self.config = config

    @staticmethod
    async def _reject(send, status, message):
        body = json.dumps({"error": message}).encode("utf-8")
        await send(
            {
                "type": "http.response.start",
                "status": status,
                "headers": [
                    (b"content-type", b"application/json"),
                    (b"content-length", str(len(body)).encode("ascii")),
                ],
            }
        )
        await send({"type": "http.response.body", "body": body})

    async def __call__(self, scope, receive, send):
        if scope["type"] != "http":
            await self.app(scope, receive, send)
            return

        headers = {
            key.decode("latin-1").lower(): value.decode("latin-1")
            for key, value in scope.get("headers", [])
        }
        origin = headers.get("origin")
        if origin and origin not in self.config.allowed_origins:
            await self._reject(send, 403, "origin is not allowed")
            return

        authorization = headers.get("authorization", "")
        expected = "Bearer " + self.config.token
        if not self.config.token or authorization != expected:
            await self._reject(send, 401, "missing or invalid bearer token")
            return

        await self.app(scope, receive, send)


def build_app(runtime, config):
    mcp = FastMCP(
        "franka_robot",
        instructions=(
            "Read Franka state and submit complete joint trajectories. "
            "Do not expose or request raw torque control. Motion commands "
            "are rejected when FCI or the robot is not ready."
        ),
        stateless_http=True,
        json_response=True,
        transport_security=TransportSecuritySettings(
            enable_dns_rebinding_protection=True,
            allowed_hosts=sorted(config.allowed_hosts),
            allowed_origins=sorted(config.allowed_origins),
        ),
    )

    @mcp.tool()
    def get_status() -> dict[str, Any]:
        """Return MCP, ROS gateway, FCI, robot readiness, and error status."""
        return runtime.status()

    @mcp.tool()
    def get_robot_state() -> dict[str, Any]:
        """Return the latest structured joint, torque, pose, and force state."""
        return runtime.get_robot_state(full=False)

    @mcp.tool()
    def get_full_robot_state() -> dict[str, Any]:
        """Return the structured state plus the complete FrankaState message."""
        return runtime.get_robot_state(full=True)

    @mcp.tool()
    def move_to_joint_target(
        target: list[float], duration: float = 2.0
    ) -> dict[str, Any]:
        """Move to one absolute seven-joint target in radians over duration seconds."""
        return runtime.joint_interpolation(target, duration)

    @mcp.tool()
    def track_joint_trajectory(
        waypoints: list[list[float]],
        source_rate: float = 40.0,
        output_rate: float = 200.0,
    ) -> dict[str, Any]:
        """Track one complete open-loop joint trajectory from seven-joint radian waypoints."""
        return runtime.waypoint_trajectory(waypoints, source_rate, output_rate)

    @mcp.tool()
    def open_gripper() -> dict[str, Any]:
        """Open the Franka Hand using the existing configured open command."""
        return runtime.open_gripper()

    @mcp.tool()
    def close_gripper(force: float | None = None) -> dict[str, Any]:
        """Close the Franka Hand; an optional force is in newtons."""
        return runtime.close_gripper(force)

    def move_gripper(width: float) -> dict[str, Any]:
        """Move the Franka Hand to an absolute opening width in meters."""
        return runtime.move_gripper(width)

    if config.enable_move_gripper:
        mcp.tool()(move_gripper)

    mcp_app = mcp.streamable_http_app()

    @asynccontextmanager
    async def lifespan(_app):
        async with mcp.session_manager.run():
            yield

    app = Starlette(
        routes=[Mount("/", app=mcp_app)],
        lifespan=lifespan,
    )
    return SecurityMiddleware(app, config)


def main():
    logging.basicConfig(
        level=os.environ.get("FRANKA_MCP_LOG_LEVEL", "INFO").upper(),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    config = Config.from_environment()
    if not config.token:
        raise RuntimeError("FRANKA_MCP_TOKEN must be configured")

    cert_file = os.environ.get("FRANKA_MCP_TLS_CERT", "").strip()
    key_file = os.environ.get("FRANKA_MCP_TLS_KEY", "").strip()
    if bool(cert_file) != bool(key_file):
        raise RuntimeError(
            "FRANKA_MCP_TLS_CERT and FRANKA_MCP_TLS_KEY must be configured together"
        )

    runtime = Runtime(config)
    app = build_app(runtime, config)
    LOG.info("MCP move_gripper tool enabled: %s", config.enable_move_gripper)
    uvicorn_options = {
        "host": config.listen_host,
        "port": config.listen_port,
        "log_level": os.environ.get("FRANKA_MCP_LOG_LEVEL", "info").lower(),
        "access_log": False,
    }
    if cert_file:
        uvicorn_options["ssl_certfile"] = cert_file
        uvicorn_options["ssl_keyfile"] = key_file
        LOG.info("MCP server listening with TLS on %s:%d", config.listen_host, config.listen_port)
    else:
        LOG.warning("MCP server is listening without TLS")
    uvicorn.run(app, **uvicorn_options)


if __name__ == "__main__":
    main()
