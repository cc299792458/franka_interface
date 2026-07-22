#!/usr/bin/env python3
"""Local ROS gateway used by the host-side Franka MCP server.

The gateway is deliberately part of the manually started ROS launch.  It is not a
second libfranka client and it is not reachable from the robot network.  The
host-side MCP process talks to this loopback HTTP endpoint only while the ROS
stack is alive.
"""

import bisect
import json
import math
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
import xml.etree.ElementTree as ElementTree

import rospy
from franka_msgs.msg import FrankaState
from std_msgs.msg import Empty, Float64, Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


MODE_NAMES = {
    FrankaState.ROBOT_MODE_OTHER: "OTHER",
    FrankaState.ROBOT_MODE_IDLE: "IDLE",
    FrankaState.ROBOT_MODE_MOVE: "MOVE",
    FrankaState.ROBOT_MODE_GUIDING: "GUIDING",
    FrankaState.ROBOT_MODE_REFLEX: "REFLEX",
    FrankaState.ROBOT_MODE_USER_STOPPED: "USER_STOPPED",
    FrankaState.ROBOT_MODE_AUTOMATIC_ERROR_RECOVERY: "AUTOMATIC_ERROR_RECOVERY",
}


class GatewayError(Exception):
    def __init__(self, code, message, status=400, details=None):
        super().__init__(message)
        self.code = code
        self.message = message
        self.status = status
        self.details = details or {}


def _json_value(value):
    """Convert ROS message values into JSON-compatible values."""
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, (list, tuple)):
        return [_json_value(item) for item in value]
    if hasattr(value, "to_sec"):
        return value.to_sec()
    if hasattr(value, "__slots__"):
        return {
            slot: _json_value(getattr(value, slot))
            for slot in value.__slots__
        }
    return str(value)


class GatewayHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class GatewayRequestHandler(BaseHTTPRequestHandler):
    server_version = "FrankaROSGateway/1.0"

    def log_message(self, format_string, *args):
        rospy.loginfo("franka_mcp_ros_gateway: " + format_string, *args)

    def _write_json(self, payload, status=200):
        encoded = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(encoded)))
        self.end_headers()
        self.wfile.write(encoded)

    def _read_json(self):
        try:
            content_length = int(self.headers.get("Content-Length", "0"))
        except ValueError as exc:
            raise GatewayError("INVALID_REQUEST", "invalid Content-Length") from exc

        if content_length <= 0 or content_length > 8 * 1024 * 1024:
            raise GatewayError("INVALID_REQUEST", "request body is empty or too large")

        try:
            body = self.rfile.read(content_length).decode("utf-8")
            value = json.loads(body)
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise GatewayError("INVALID_REQUEST", "request body is not valid JSON") from exc

        if not isinstance(value, dict):
            raise GatewayError("INVALID_REQUEST", "request body must be a JSON object")
        return value

    def _handle(self, callback):
        try:
            result = callback()
        except GatewayError as exc:
            result = {
                "ok": False,
                "error_code": exc.code,
                "message": exc.message,
                "details": exc.details,
            }
            self._write_json(result, exc.status)
            return
        except Exception as exc:  # pragma: no cover - defensive process boundary
            rospy.logerr("franka_mcp_ros_gateway: request failed: %s", exc)
            self._write_json(
                {
                    "ok": False,
                    "error_code": "INTERNAL_ERROR",
                    "message": "gateway request failed",
                },
                500,
            )
            return
        self._write_json(result)

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        gateway = self.server.gateway
        if path == "/health":
            self._handle(gateway.health)
        elif path == "/status":
            self._handle(gateway.status)
        elif path == "/state":
            full = "full=1" in self.path or "full=true" in self.path
            self._handle(lambda: gateway.robot_state(full=full))
        else:
            self._write_json({"ok": False, "error_code": "NOT_FOUND"}, 404)

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        gateway = self.server.gateway
        if path == "/command/joint_interpolation":
            self._handle(
                lambda: gateway.joint_interpolation(self._read_json())
            )
        elif path == "/command/waypoint_trajectory":
            self._handle(
                lambda: gateway.waypoint_trajectory(self._read_json())
            )
        elif path == "/command/gripper/open":
            self._handle(lambda: gateway.open_gripper(self._read_json()))
        elif path == "/command/gripper/close":
            self._handle(lambda: gateway.close_gripper(self._read_json()))
        elif path == "/command/gripper/close_force":
            self._handle(
                lambda: gateway.close_gripper_force(self._read_json())
            )
        elif path == "/command/gripper/move":
            self._handle(lambda: gateway.move_gripper(self._read_json()))
        else:
            self._write_json({"ok": False, "error_code": "NOT_FOUND"}, 404)


class FrankaROSGateway:
    def __init__(self):
        self.arm_id = rospy.get_param("~arm_id", "panda")
        self.joint_names = rospy.get_param(
            "~joint_names", [f"{self.arm_id}_joint{i}" for i in range(1, 8)]
        )
        self.bind_address = rospy.get_param("~bind_address", "127.0.0.1")
        self.port = int(rospy.get_param("~port", 8765))
        self.state_topic = rospy.get_param(
            "~state_topic", "/franka_state_controller/franka_states"
        )
        self.debug_topic = rospy.get_param(
            "~debug_topic", "/joint_impedance_controller/debug_tau"
        )
        self.waypoint_topic = rospy.get_param(
            "~waypoint_topic", "/joint_waypoint_player/trajectory"
        )
        self.linear_target_topic = rospy.get_param(
            "~linear_target_topic", "/joint_linear_interpolator/target"
        )
        self.linear_clear_topic = rospy.get_param(
            "~linear_clear_topic", "/joint_linear_interpolator/clear"
        )
        self.gripper_open_topic = rospy.get_param(
            "~gripper_open_topic", "/gripper_interface/open"
        )
        self.gripper_close_topic = rospy.get_param(
            "~gripper_close_topic", "/gripper_interface/close"
        )
        self.gripper_move_topic = rospy.get_param(
            "~gripper_move_topic", "/gripper_interface/move"
        )
        self.gripper_close_force_topic = rospy.get_param(
            "~gripper_close_force_topic", "/gripper_interface/close_force"
        )
        self.gripper_min_width = float(
            rospy.get_param("~gripper_min_width", 0.0)
        )
        self.gripper_max_width = float(
            rospy.get_param("~gripper_max_width", 0.08)
        )
        self.gripper_min_force = float(
            rospy.get_param("~gripper_min_force", 1.0)
        )
        self.gripper_max_force = float(
            rospy.get_param("~gripper_max_force", 70.0)
        )
        self.state_timeout = float(rospy.get_param("~state_timeout", 1.0))
        self.waypoint_output_rate = float(
            rospy.get_param("~waypoint_output_rate", 200.0)
        )
        self.max_waypoints = int(rospy.get_param("~max_waypoints", 4000))
        self.max_trajectory_duration = float(
            rospy.get_param("~max_trajectory_duration", 60.0)
        )
        self.linear_min_duration = float(
            rospy.get_param("~linear_min_duration", 1.0)
        )
        self.linear_max_duration = float(
            rospy.get_param("~linear_max_duration", 30.0)
        )
        self.max_start_error = float(
            rospy.get_param("~max_start_error", 0.35)
        )
        self.require_joint_limits = bool(
            rospy.get_param("~require_joint_limits", True)
        )

        self._validate_parameters()
        self._lock = threading.RLock()
        self._command_lock = threading.Lock()
        self._latest_state = None
        self._latest_state_message = None
        self._latest_debug = None
        self._last_state_monotonic = None
        self._last_dq = None
        self._last_dq_time = None
        self._ddq_estimated = [0.0] * 7
        self._active_command = None
        self._joint_limits = self._load_joint_limits()

        self._waypoint_pub = rospy.Publisher(
            self.waypoint_topic, JointTrajectory, queue_size=1
        )
        self._linear_target_pub = rospy.Publisher(
            self.linear_target_topic, Float64MultiArray, queue_size=1
        )
        self._linear_clear_pub = rospy.Publisher(
            self.linear_clear_topic, Empty, queue_size=1
        )
        self._gripper_open_pub = rospy.Publisher(
            self.gripper_open_topic, Empty, queue_size=1
        )
        self._gripper_close_pub = rospy.Publisher(
            self.gripper_close_topic, Empty, queue_size=1
        )
        self._gripper_move_pub = rospy.Publisher(
            self.gripper_move_topic, Float64, queue_size=1
        )
        self._gripper_close_force_pub = rospy.Publisher(
            self.gripper_close_force_topic, Float64, queue_size=1
        )
        self._state_sub = rospy.Subscriber(
            self.state_topic, FrankaState, self._state_callback, queue_size=1
        )
        self._debug_sub = rospy.Subscriber(
            self.debug_topic,
            Float64MultiArray,
            self._debug_callback,
            queue_size=1,
        )

        self._http_server = GatewayHTTPServer(
            (self.bind_address, self.port), GatewayRequestHandler
        )
        self._http_server.gateway = self
        self._http_thread = threading.Thread(
            target=self._http_server.serve_forever,
            name="franka-mcp-gateway-http",
            daemon=True,
        )
        self._http_thread.start()
        rospy.loginfo(
            "franka_mcp_ros_gateway: listening on %s:%d",
            self.bind_address,
            self.port,
        )

    def _validate_parameters(self):
        if len(self.joint_names) != 7:
            raise ValueError("~joint_names must contain exactly 7 names")
        if self.state_timeout <= 0.0:
            raise ValueError("~state_timeout must be positive")
        if self.waypoint_output_rate <= 0.0:
            raise ValueError("~waypoint_output_rate must be positive")
        if self.max_waypoints <= 0:
            raise ValueError("~max_waypoints must be positive")
        if self.max_trajectory_duration <= 0.0:
            raise ValueError("~max_trajectory_duration must be positive")
        if self.linear_min_duration <= 0.0:
            raise ValueError("~linear_min_duration must be positive")
        if self.linear_max_duration < self.linear_min_duration:
            raise ValueError("linear duration limits are inconsistent")
        if self.max_start_error <= 0.0:
            raise ValueError("~max_start_error must be positive")
        if self.gripper_min_width < 0.0:
            raise ValueError("~gripper_min_width must be non-negative")
        if self.gripper_max_width <= self.gripper_min_width:
            raise ValueError("gripper width limits are inconsistent")
        if self.gripper_min_force <= 0.0:
            raise ValueError("~gripper_min_force must be positive")
        if self.gripper_max_force < self.gripper_min_force:
            raise ValueError("gripper force limits are inconsistent")

    def _load_joint_limits(self):
        description = rospy.get_param("/robot_description", "")
        if not description:
            message = "robot_description is unavailable; joint limits cannot be loaded"
            if self.require_joint_limits:
                rospy.logwarn("franka_mcp_ros_gateway: %s", message)
            return None

        try:
            root = ElementTree.fromstring(description)
        except ElementTree.ParseError as exc:
            rospy.logwarn(
                "franka_mcp_ros_gateway: invalid robot_description: %s", exc
            )
            return None

        limits = {}
        for joint in root.findall("joint"):
            name = joint.attrib.get("name")
            limit = joint.find("limit")
            if name is None or limit is None:
                continue
            try:
                lower = float(limit.attrib["lower"])
                upper = float(limit.attrib["upper"])
            except (KeyError, ValueError):
                continue
            limits[name] = (lower, upper)

        missing = [name for name in self.joint_names if name not in limits]
        if missing:
            rospy.logwarn(
                "franka_mcp_ros_gateway: joint limits missing for %s", missing
            )
            return None
        return [limits[name] for name in self.joint_names]

    @staticmethod
    def _error_names(errors):
        return [
            name
            for name in errors.__slots__
            if bool(getattr(errors, name))
        ]

    def _state_flags_locked(self):
        age = None
        if self._last_state_monotonic is not None:
            age = max(0.0, time.monotonic() - self._last_state_monotonic)

        state_available = self._latest_state is not None and age is not None
        fci_connected = bool(state_available and age <= self.state_timeout)
        errors = []
        robot_mode = None
        robot_mode_name = None
        success_rate = None
        if self._latest_state is not None:
            robot_mode = self._latest_state["robot_mode"]
            robot_mode_name = self._latest_state["robot_mode_name"]
            errors = list(self._latest_state["current_errors"])
            success_rate = self._latest_state["control_command_success_rate"]

        robot_ready = bool(
            fci_connected
            and robot_mode == FrankaState.ROBOT_MODE_MOVE
            and not errors
        )
        return {
            "gateway_ready": True,
            "state_available": bool(state_available and age <= self.state_timeout),
            "state_age": age,
            "fci_connected": fci_connected,
            "robot_ready": robot_ready,
            "robot_mode": robot_mode,
            "robot_mode_name": robot_mode_name,
            "current_errors": errors,
            "control_command_success_rate": success_rate,
            "active_command": self._active_command_snapshot_locked(),
        }

    def _active_command_snapshot_locked(self):
        if self._active_command is None:
            return None
        remaining = max(
            0.0, self._active_command["end_time"] - time.monotonic()
        )
        if remaining <= 0.0:
            self._active_command = None
            return None
        return {
            "id": self._active_command["id"],
            "kind": self._active_command["kind"],
            "remaining": remaining,
        }

    def _state_callback(self, msg):
        if len(msg.q) != 7 or len(msg.dq) != 7:
            rospy.logerr_throttle(
                1.0,
                "franka_mcp_ros_gateway: FrankaState must contain 7 q and dq values",
            )
            return

        now = time.monotonic()
        dq = [float(value) for value in msg.dq]
        with self._lock:
            if self._last_dq is not None and self._last_dq_time is not None:
                dt = now - self._last_dq_time
                if 1.0e-4 <= dt <= 0.5:
                    raw_ddq = [
                        (current - previous) / dt
                        for current, previous in zip(dq, self._last_dq)
                    ]
                    alpha = 0.2
                    self._ddq_estimated = [
                        alpha * current + (1.0 - alpha) * previous
                        for current, previous in zip(raw_ddq, self._ddq_estimated)
                    ]
            self._last_dq = dq
            self._last_dq_time = now
            errors = self._error_names(msg.current_errors)
            self._latest_state_message = msg
            self._latest_state = {
                "robot_mode": int(msg.robot_mode),
                "robot_mode_name": MODE_NAMES.get(int(msg.robot_mode), "UNKNOWN"),
                "current_errors": errors,
                "last_motion_errors": self._error_names(msg.last_motion_errors),
                "control_command_success_rate": float(
                    msg.control_command_success_rate
                ),
                "q": [float(value) for value in msg.q],
                "dq": dq,
                "ddq_d": [float(value) for value in msg.ddq_d],
                "tau_J": [float(value) for value in msg.tau_J],
                "dtau_J": [float(value) for value in msg.dtau_J],
                "tau_J_d": [float(value) for value in msg.tau_J_d],
                "tau_ext_hat_filtered": [
                    float(value) for value in msg.tau_ext_hat_filtered
                ],
                "O_F_ext_hat_K": [
                    float(value) for value in msg.O_F_ext_hat_K
                ],
                "O_T_EE": [float(value) for value in msg.O_T_EE],
                "O_T_EE_d": [float(value) for value in msg.O_T_EE_d],
                "m_ee": float(msg.m_ee),
                "m_load": float(msg.m_load),
                "m_total": float(msg.m_total),
            }
            self._last_state_monotonic = now
            if errors or msg.robot_mode != FrankaState.ROBOT_MODE_MOVE:
                self._active_command = None

    def _debug_callback(self, msg):
        if len(msg.data) < 49:
            rospy.logerr_throttle(
                1.0,
                "franka_mcp_ros_gateway: debug_tau has %d values; expected at least 49",
                len(msg.data),
            )
            return
        values = [float(value) for value in msg.data]
        with self._lock:
            self._latest_debug = {
                "tau_commanded": values[0:7],
                "tau_measured": values[7:14],
                "tau_J_d_debug": values[14:21],
                "coriolis": values[21:28],
                "q_controller_target": values[35:42],
                "dq_filtered": values[42:49],
                "received_at": time.time(),
            }

    def health(self):
        with self._lock:
            result = self._state_flags_locked()
        result["ok"] = True
        return result

    def status(self):
        with self._lock:
            result = self._state_flags_locked()
        result["ok"] = True
        result["waypoint_output_rate"] = self.waypoint_output_rate
        return result

    def robot_state(self, full=False):
        with self._lock:
            flags = self._state_flags_locked()
            state = dict(self._latest_state) if self._latest_state else None
            debug = dict(self._latest_debug) if self._latest_debug else None
            ddq_estimated = list(self._ddq_estimated)
            message = self._latest_state_message

        if state is None or not flags["state_available"]:
            return {
                "ok": False,
                "error_code": "FCI_DISCONNECTED",
                "message": "FrankaState is not available",
                "status": flags,
            }

        result = {
            "ok": True,
            "status": flags,
            "q": state["q"],
            "dq": state["dq"],
            "ddq_estimated": ddq_estimated,
            "ddq_d": state["ddq_d"],
            "tau_J": state["tau_J"],
            "dtau_J": state["dtau_J"],
            "tau_J_d": state["tau_J_d"],
            "tau_ext_hat_filtered": state["tau_ext_hat_filtered"],
            "O_F_ext_hat_K": state["O_F_ext_hat_K"],
            "O_T_EE": state["O_T_EE"],
            "O_T_EE_d": state["O_T_EE_d"],
            "m_ee": state["m_ee"],
            "m_load": state["m_load"],
            "m_total": state["m_total"],
            "current_errors": state["current_errors"],
            "last_motion_errors": state["last_motion_errors"],
            "debug": debug,
        }
        if full and message is not None:
            result["franka_state"] = _json_value(message)
        return result

    def _require_ready(self):
        with self._lock:
            flags = self._state_flags_locked()
        if not flags["fci_connected"]:
            raise GatewayError(
                "FCI_DISCONNECTED",
                "FCI state heartbeat is unavailable",
                status=503,
                details={"status": flags},
            )
        if not flags["robot_ready"]:
            raise GatewayError(
                "ROBOT_NOT_READY",
                "robot is not ready for motion",
                status=409,
                details={"status": flags},
            )
        return flags

    @staticmethod
    def _finite_vector(values, name):
        if not isinstance(values, list) or len(values) != 7:
            raise GatewayError(
                "INVALID_REQUEST",
                "%s must contain exactly 7 values" % name,
            )
        try:
            result = [float(value) for value in values]
        except (TypeError, ValueError) as exc:
            raise GatewayError(
                "INVALID_REQUEST", "%s contains a non-numeric value" % name
            ) from exc
        if not all(math.isfinite(value) for value in result):
            raise GatewayError(
                "INVALID_REQUEST", "%s contains a non-finite value" % name
            )
        return result

    def open_gripper(self, _request):
        self._require_ready()
        self._ensure_publisher(self._gripper_open_pub, "gripper open interface")
        self._gripper_open_pub.publish(Empty())
        return {
            "ok": True,
            "accepted": True,
            "command": "open_gripper",
        }

    def close_gripper(self, _request):
        self._require_ready()
        self._ensure_publisher(self._gripper_close_pub, "gripper close interface")
        self._gripper_close_pub.publish(Empty())
        return {
            "ok": True,
            "accepted": True,
            "command": "close_gripper",
        }

    def close_gripper_force(self, request):
        self._require_ready()
        try:
            force = float(request.get("force"))
        except (TypeError, ValueError) as exc:
            raise GatewayError("INVALID_REQUEST", "force must be numeric") from exc
        if not math.isfinite(force):
            raise GatewayError("INVALID_REQUEST", "force must be finite")
        if force < self.gripper_min_force or force > self.gripper_max_force:
            raise GatewayError(
                "INVALID_REQUEST",
                "force is outside the configured gripper range",
                details={
                    "min_force": self.gripper_min_force,
                    "max_force": self.gripper_max_force,
                },
            )
        self._ensure_publisher(
            self._gripper_close_force_pub, "gripper close-force interface"
        )
        message = Float64()
        message.data = force
        self._gripper_close_force_pub.publish(message)
        return {
            "ok": True,
            "accepted": True,
            "command": "close_gripper",
            "force": force,
            "interface": "gripper_interface/close_force",
        }

    def move_gripper(self, request):
        self._require_ready()
        try:
            width = float(request.get("width"))
        except (TypeError, ValueError) as exc:
            raise GatewayError("INVALID_REQUEST", "width must be numeric") from exc
        if not math.isfinite(width):
            raise GatewayError("INVALID_REQUEST", "width must be finite")
        if width < self.gripper_min_width or width > self.gripper_max_width:
            raise GatewayError(
                "INVALID_REQUEST",
                "width is outside the configured gripper range",
                details={
                    "min_width": self.gripper_min_width,
                    "max_width": self.gripper_max_width,
                },
            )
        self._ensure_publisher(self._gripper_move_pub, "gripper move interface")
        message = Float64()
        message.data = width
        self._gripper_move_pub.publish(message)
        return {
            "ok": True,
            "accepted": True,
            "command": "move_gripper",
            "width": width,
        }

    def _validate_joint_limits(self, waypoint):
        if self._joint_limits is None:
            if self.require_joint_limits:
                raise GatewayError(
                    "JOINT_LIMITS_UNAVAILABLE",
                    "robot joint limits are not available",
                    status=503,
                )
            return
        violations = []
        for index, (value, limits) in enumerate(zip(waypoint, self._joint_limits)):
            lower, upper = limits
            if value < lower or value > upper:
                violations.append(
                    {
                        "joint": self.joint_names[index],
                        "value": value,
                        "lower": lower,
                        "upper": upper,
                    }
                )
        if violations:
            raise GatewayError(
                "JOINT_LIMIT_VIOLATION",
                "target is outside the URDF joint limits",
                details={"violations": violations},
            )

    def _ensure_publisher(self, publisher, name):
        if publisher.get_num_connections() <= 0:
            raise GatewayError(
                "ROS_ENDPOINT_UNAVAILABLE",
                "%s has no subscriber" % name,
                status=503,
            )

    def _clear_other_commands(self):
        # Both local trajectory nodes publish to the same torque-controller
        # command topic, so the gateway clears both before accepting a command.
        self._linear_clear_pub.publish(Empty())
        self._waypoint_pub.publish(JointTrajectory())

    def _reserve_command(self, kind, duration):
        with self._lock:
            active = self._active_command_snapshot_locked()
            if active is not None:
                raise GatewayError(
                    "COMMAND_IN_PROGRESS",
                    "another local trajectory is still executing",
                    status=409,
                    details={"active_command": active},
                )
            command_id = uuid.uuid4().hex
            self._active_command = {
                "id": command_id,
                "kind": kind,
                "end_time": time.monotonic() + max(0.0, duration),
            }
            return command_id

    def joint_interpolation(self, request):
        self._require_ready()
        target = self._finite_vector(request.get("target"), "target")
        try:
            duration = float(request.get("duration", self.linear_min_duration))
        except (TypeError, ValueError) as exc:
            raise GatewayError("INVALID_REQUEST", "duration must be numeric") from exc
        if not math.isfinite(duration):
            raise GatewayError("INVALID_REQUEST", "duration must be finite")
        if duration < self.linear_min_duration or duration > self.linear_max_duration:
            raise GatewayError(
                "INVALID_REQUEST",
                "duration is outside the configured range",
                details={
                    "min_duration": self.linear_min_duration,
                    "max_duration": self.linear_max_duration,
                },
            )
        self._validate_joint_limits(target)
        self._ensure_publisher(self._linear_target_pub, "linear interpolator")
        command_id = self._reserve_command("joint_interpolation", duration)
        try:
            self._clear_other_commands()
            message = Float64MultiArray()
            message.data = target + [duration]
            self._linear_target_pub.publish(message)
        except Exception:
            with self._lock:
                self._active_command = None
            raise
        return {
            "ok": True,
            "accepted": True,
            "command_id": command_id,
            "kind": "joint_interpolation",
            "target": target,
            "duration": duration,
        }

    def waypoint_trajectory(self, request):
        self._require_ready()
        waypoints_value = request.get("waypoints")
        if not isinstance(waypoints_value, list):
            raise GatewayError("INVALID_REQUEST", "waypoints must be a list")
        if not waypoints_value or len(waypoints_value) > self.max_waypoints:
            raise GatewayError(
                "INVALID_REQUEST",
                "waypoint count is outside the configured range",
                details={"max_waypoints": self.max_waypoints},
            )
        try:
            source_rate = float(request.get("source_rate", 40.0))
            output_rate = float(
                request.get("output_rate", self.waypoint_output_rate)
            )
        except (TypeError, ValueError) as exc:
            raise GatewayError(
                "INVALID_REQUEST", "source_rate and output_rate must be numeric"
            ) from exc
        if not math.isfinite(source_rate) or source_rate <= 0.0:
            raise GatewayError("INVALID_REQUEST", "source_rate must be positive")
        if not math.isfinite(output_rate) or output_rate <= 0.0:
            raise GatewayError("INVALID_REQUEST", "output_rate must be positive")
        if abs(output_rate - self.waypoint_output_rate) > 1.0e-6:
            raise GatewayError(
                "OUTPUT_RATE_NOT_AVAILABLE",
                "the local waypoint player uses a fixed output rate",
                details={"configured_output_rate": self.waypoint_output_rate},
            )

        waypoints = []
        for index, value in enumerate(waypoints_value):
            waypoint = self._finite_vector(value, "waypoints[%d]" % index)
            self._validate_joint_limits(waypoint)
            waypoints.append(waypoint)

        duration = (len(waypoints) - 1) / source_rate
        if duration > self.max_trajectory_duration:
            raise GatewayError(
                "TRAJECTORY_TOO_LONG",
                "trajectory duration exceeds the configured limit",
                details={"duration": duration, "max_duration": self.max_trajectory_duration},
            )

        with self._lock:
            debug = dict(self._latest_debug) if self._latest_debug else None
        if debug is None or debug.get("q_controller_target") is None:
            raise GatewayError(
                "CONTROLLER_TARGET_UNAVAILABLE",
                "current controller target is not available",
                status=503,
            )
        start_error = [
            target - current
            for target, current in zip(
                waypoints[0], debug["q_controller_target"]
            )
        ]
        max_error = max(abs(value) for value in start_error)
        if max_error > self.max_start_error:
            raise GatewayError(
                "TRAJECTORY_START_MISMATCH",
                "first waypoint is too far from the current controller target",
                details={
                    "max_error": max_error,
                    "allowed_error": self.max_start_error,
                    "controller_target": debug["q_controller_target"],
                },
            )

        self._ensure_publisher(self._waypoint_pub, "waypoint player")
        command_id = self._reserve_command("waypoint_trajectory", duration)
        try:
            self._clear_other_commands()
            message = JointTrajectory()
            message.joint_names = list(self.joint_names)
            for index, waypoint in enumerate(waypoints):
                point = JointTrajectoryPoint()
                point.positions = list(waypoint)
                point.time_from_start = rospy.Duration.from_sec(index / source_rate)
                message.points.append(point)
            self._waypoint_pub.publish(message)
        except Exception:
            with self._lock:
                self._active_command = None
            raise
        return {
            "ok": True,
            "accepted": True,
            "command_id": command_id,
            "kind": "waypoint_trajectory",
            "points": len(waypoints),
            "source_rate": source_rate,
            "output_rate": self.waypoint_output_rate,
            "duration": duration,
        }

    def shutdown(self):
        self._http_server.shutdown()
        self._http_server.server_close()


def main():
    rospy.init_node("franka_mcp_ros_gateway")
    gateway = FrankaROSGateway()
    try:
        rospy.spin()
    finally:
        gateway.shutdown()


if __name__ == "__main__":
    main()
