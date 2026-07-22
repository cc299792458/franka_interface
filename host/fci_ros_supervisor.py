#!/usr/bin/env python3
"""Host-side lifecycle manager for the containerized Franka ROS stack."""

import json
import logging
import os
from pathlib import Path
import queue
import signal
import shlex
import socket
import socketserver
import subprocess
import sys
import threading
import time


LOG = logging.getLogger("fci_ros_supervisor")
EVENT_PREFIX = "FCI_SUPERVISOR_EVENT "
MANAGED_ROS_NODES = {
    "/franka_control",
    "/franka_gripper",
    "/franka_mcp_ros_gateway",
    "/gripper_interface",
    "/joint_impedance_controller",
    "/joint_impedance_controller_spawner",
    "/joint_linear_interpolator",
    "/joint_waypoint_player",
    "/joint_state_publisher",
    "/robot_state_publisher",
    "/state_controller_spawner",
}


class Config:
    def __init__(self):
        self.container = os.environ.get("FCI_CONTAINER", "franka_fci_dev")
        self.robot_ip = os.environ.get("FCI_ROBOT_IP", "172.16.0.2")
        self.robot_port = int(os.environ.get("FCI_ROBOT_PORT", "1337"))
        self.auto_start = os.environ.get("FCI_AUTO_START", "false").strip().lower() in {
            "1",
            "true",
            "yes",
            "on",
        }
        self.workspace = os.environ.get("FCI_WORKSPACE", "/root/catkin_ws")
        self.source_script = os.environ.get(
            "FCI_SOURCE_SCRIPT", "/root/catkin_ws/src/franka_interface/scripts/start_full_system.sh"
        )
        self.watch_script = os.environ.get(
            "FCI_WATCH_SCRIPT", "/root/catkin_ws/src/franka_interface/scripts/fci_state_watch.py"
        )
        state_dir = os.environ.get("FCI_SUPERVISOR_STATE_DIR", "/run/fci_ros_supervisor")
        self.state_dir = Path(state_dir)
        self.status_path = self.state_dir / "status.json"
        self.control_socket = self.state_dir / "control.sock"
        self.heartbeat_timeout = float(os.environ.get("FCI_HEARTBEAT_TIMEOUT", "1.0"))
        self.startup_timeout = float(os.environ.get("FCI_STARTUP_TIMEOUT", "10.0"))
        self.startup_stable_time = float(os.environ.get("FCI_STARTUP_STABLE_TIME", "2.0"))
        self.retry_min = float(os.environ.get("FCI_RETRY_MIN", "2.0"))
        self.retry_max = float(os.environ.get("FCI_RETRY_MAX", "30.0"))
        self.fci_probe_timeout = float(
            os.environ.get("FCI_PROBE_TIMEOUT", "0.5")
        )
        self.fci_probe_period = float(
            os.environ.get("FCI_PROBE_PERIOD", "1.0")
        )
        self.poll_period = float(os.environ.get("FCI_POLL_PERIOD", "0.1"))


def now_iso():
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


class ControlServer(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    daemon_threads = True
    allow_reuse_address = True


class ControlHandler(socketserver.StreamRequestHandler):
    def handle(self):
        line = self.rfile.readline().decode("utf-8").strip()
        if not line:
            return
        try:
            request = json.loads(line)
            response = self.server.supervisor.handle_control(request)
        except Exception as exc:
            LOG.exception("control request failed")
            response = {"ok": False, "error": str(exc)}
        self.wfile.write((json.dumps(response) + "\n").encode("utf-8"))


class Supervisor:
    def __init__(self, config):
        self.config = config
        self.events = queue.Queue()
        self.stop_event = threading.Event()
        self.lock = threading.RLock()
        self.launch_process = None
        self.watch_process = None
        self.control_server = None
        self.first_heartbeat = None
        self.last_heartbeat = None
        self.latest = {}
        self.next_start = 0.0
        self.retry_delay = config.retry_min
        self.last_error = ""
        self.last_status_write = 0.0
        self.stack_started_at = None
        self.last_container_check = 0.0
        self.cached_container_running = False
        self.last_fci_probe = 0.0
        self.cached_fci_reachable = False
        self.start_requested = False
        self.status = {
            "state": "WAITING_FOR_START",
            "fci_connected": False,
            "robot_mode": None,
            "robot_mode_name": None,
            "current_errors": [],
            "control_command_success_rate": None,
            "container_running": False,
            "ros_process_running": False,
            "fault_latched": False,
            "last_transition": now_iso(),
            "last_error": "",
        }

    def _set_state(self, state, error=None):
        with self.lock:
            if self.status["state"] != state:
                LOG.info("state: %s -> %s", self.status["state"], state)
                self.status["last_transition"] = now_iso()
            self.status["state"] = state
            if error is not None:
                self.last_error = error
            self.status["last_error"] = self.last_error
            self.status["fault_latched"] = False

    def snapshot(self):
        with self.lock:
            result = dict(self.status)
            result["current_errors"] = list(self.status["current_errors"])
            result["fault_latched"] = False
            result["ros_process_running"] = self._launch_running()
            return result

    def _write_status(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_status_write < 0.25:
            return
        self.last_status_write = now
        self.config.state_dir.mkdir(parents=True, exist_ok=True)
        temporary = self.config.status_path.with_suffix(".tmp")
        temporary.write_text(json.dumps(self.snapshot(), indent=2, sort_keys=True) + "\n")
        os.chmod(temporary, 0o644)
        os.replace(temporary, self.config.status_path)

    def _container_exec(self, shell_command):
        source = (
            "source /opt/ros/noetic/setup.bash && "
            "source {workspace}/devel/setup.bash && {command}"
        ).format(
            workspace=shlex.quote(self.config.workspace),
            command=shell_command,
        )
        return ["docker", "exec", self.config.container, "bash", "-lc", source]

    @staticmethod
    def _run_command(command, timeout=5.0):
        try:
            return subprocess.run(
                list(command),
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=timeout,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            LOG.warning("docker command failed: %s", exc)
            return None

    def _run_docker(self, args, timeout=5.0):
        return self._run_command(["docker"] + list(args), timeout=timeout)

    def _container_running(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_container_check < 1.0:
            return self.cached_container_running

        self.last_container_check = now
        result = self._run_docker(
            ["inspect", "--format", "{{.State.Running}}", self.config.container]
        )
        self.cached_container_running = bool(
            result and result.returncode == 0 and result.stdout.strip() == "true"
        )
        return self.cached_container_running

    def _ensure_container(self):
        if self._container_running(force=True):
            self.status["container_running"] = True
            return True

        result = self._run_docker(["start", self.config.container], timeout=10.0)
        if result is None or result.returncode != 0:
            detail = result.stderr.strip() if result else "docker unavailable"
            self.status["container_running"] = False
            self._set_state("CONTAINER_DOWN", detail or "container could not be started")
            return False

        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if self._container_running(force=True):
                self.status["container_running"] = True
                LOG.info("started container %s", self.config.container)
                return True
            time.sleep(0.1)

        self.status["container_running"] = False
        self._set_state("CONTAINER_DOWN", "container exited immediately after docker start")
        return False

    def _fci_endpoint_reachable(self, force=False):
        """Avoid launching ROS until the robot's FCI endpoint is reachable."""
        now = time.monotonic()
        if not force and now - self.last_fci_probe < self.config.fci_probe_period:
            return self.cached_fci_reachable

        self.last_fci_probe = now
        try:
            with socket.create_connection(
                (self.config.robot_ip, self.config.robot_port),
                timeout=self.config.fci_probe_timeout,
            ):
                reachable = True
        except (OSError, ValueError):
            reachable = False

        if reachable != self.cached_fci_reachable:
            LOG.info(
                "FCI endpoint %s:%d is %s",
                self.config.robot_ip,
                self.config.robot_port,
                "reachable" if reachable else "unreachable",
            )
        self.cached_fci_reachable = reachable
        return reachable

    def _existing_ros_stack(self):
        nodes = self._ros_node_names()
        if nodes is None:
            return False
        found = nodes.intersection(MANAGED_ROS_NODES)
        if found:
            self._set_state(
                "UNMANAGED_STACK",
                "existing ROS nodes detected: " + ", ".join(sorted(found)),
            )
            LOG.error("refusing to start a second stack; found %s", sorted(found))
            return True
        return False

    def _ros_node_names(self):
        result = self._run_command(self._container_exec("rosnode list"), timeout=3.0)
        if result is None or result.returncode != 0:
            return None
        return {line.strip() for line in result.stdout.splitlines() if line.strip()}

    def _request_ros_stack_shutdown(self):
        """Ask the in-container ROS launch to stop its known nodes.

        Killing the host-side ``docker exec`` client does not reliably forward a
        signal to the process created inside the container. ROS shutdown is the
        ownership-aware fallback for a stack that this supervisor started.
        """
        node_arguments = " ".join(sorted(MANAGED_ROS_NODES))
        command = "rosnode kill {} >/dev/null 2>&1 || true".format(node_arguments)
        result = self._run_command(self._container_exec(command), timeout=8.0)
        if result is None:
            LOG.warning("could not request shutdown of the in-container ROS stack")

    def _wait_for_ros_stack_shutdown(self, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            nodes = self._ros_node_names()
            if nodes is None or not nodes.intersection(MANAGED_ROS_NODES):
                return
            time.sleep(0.2)
        nodes = self._ros_node_names()
        if nodes is not None:
            remaining = sorted(nodes.intersection(MANAGED_ROS_NODES))
            if remaining:
                LOG.warning("ROS nodes remain after shutdown request: %s", remaining)

    def _start_reader(self, process, kind):
        def read_lines():
            try:
                for line in iter(process.stdout.readline, ""):
                    line = line.rstrip()
                    if kind == "watch" and line.startswith(EVENT_PREFIX):
                        try:
                            self.events.put(("watch", json.loads(line[len(EVENT_PREFIX):])))
                        except json.JSONDecodeError:
                            LOG.warning("invalid watcher event: %s", line)
                    elif line:
                        LOG.info("%s: %s", kind, line)
            finally:
                self.events.put((kind + "_exit", process.poll()))

        threading.Thread(target=read_lines, name=kind + "-reader", daemon=True).start()

    def _start_stack(self):
        if not self._ensure_container() or self._existing_ros_stack():
            return False

        launch_command = "exec bash {script} {robot_ip}".format(
            script=shlex.quote(self.config.source_script),
            robot_ip=shlex.quote(self.config.robot_ip),
        )
        LOG.info("starting full ROS stack in %s", self.config.container)
        try:
            self.launch_process = subprocess.Popen(
                self._container_exec(launch_command),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
        except OSError as exc:
            self.launch_process = None
            self._set_state("WAITING_FOR_FCI", str(exc))
            return False

        self.first_heartbeat = None
        self.last_heartbeat = None
        self.stack_started_at = time.monotonic()
        self.latest = {}
        self.status["fci_connected"] = False
        self.status["container_running"] = True
        self._set_state("STARTING")
        self._start_reader(self.launch_process, "launch")

        watch_command = (
            "exec python3 {script} --loss-timeout {timeout}"
        ).format(
            script=shlex.quote(self.config.watch_script),
            timeout=self.config.heartbeat_timeout,
        )
        try:
            self.watch_process = subprocess.Popen(
                self._container_exec(watch_command),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
        except OSError as exc:
            LOG.error("could not start state watcher: %s", exc)
            self.watch_process = None
        else:
            self._start_reader(self.watch_process, "watch")
        return True

    @staticmethod
    def _stop_process(process, name):
        if process is None or process.poll() is not None:
            return
        LOG.info("stopping %s", name)
        try:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=5.0)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=2.0)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                pass
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

    def _stop_stack(self):
        owns_ros_stack = self.launch_process is not None or self.watch_process is not None
        if owns_ros_stack:
            self._request_ros_stack_shutdown()
        self._stop_process(self.watch_process, "FCI state watcher")
        self._stop_process(self.launch_process, "full ROS stack")
        if owns_ros_stack:
            self._wait_for_ros_stack_shutdown()
        self.watch_process = None
        self.launch_process = None
        self.first_heartbeat = None
        self.last_heartbeat = None
        self.stack_started_at = None
        self.status["ros_process_running"] = False
        self.status["fci_connected"] = False

    def _handle_watch_event(self, event):
        event_type = event.get("event")
        if event_type == "heartbeat":
            self.last_heartbeat = time.monotonic()
            if self.first_heartbeat is None:
                self.first_heartbeat = self.last_heartbeat
            latest = event.get("latest") or {}
            self.latest = latest
            errors = list(latest.get("current_errors") or [])
            self.status["fci_connected"] = True
            self.status["robot_mode"] = latest.get("robot_mode")
            self.status["robot_mode_name"] = latest.get("robot_mode_name")
            self.status["current_errors"] = errors
            self.status["control_command_success_rate"] = latest.get(
                "control_command_success_rate"
            )

            # Lifecycle is based only on the FCI state heartbeat. Robot mode,
            # current errors, and command success remain telemetry only.
            if self.first_heartbeat and (
                time.monotonic() - self.first_heartbeat >= self.config.startup_stable_time
            ):
                self.retry_delay = self.config.retry_min
                self.last_error = ""
                self._set_state("RUNNING")
            else:
                self._set_state("STARTING")
        elif event_type == "lost":
            LOG.warning("FCI state heartbeat lost: %s", event)

    def _drain_events(self):
        while True:
            try:
                kind, value = self.events.get_nowait()
            except queue.Empty:
                return
            if kind == "watch":
                self._handle_watch_event(value)
            elif kind == "launch_exit":
                if not self.stop_event.is_set() and self.launch_process is not None:
                    LOG.warning("full ROS stack exited with code %s", value)
                    self._request_ros_stack_shutdown()
                    self._stop_process(self.watch_process, "FCI state watcher")
                    self.watch_process = None
                    self.launch_process = None
                    self.status["ros_process_running"] = False
                    self.status["fci_connected"] = False
                    self._set_state("FCI_LOST", "full ROS stack exited")
                    if self.config.auto_start:
                        self.next_start = time.monotonic() + self.retry_delay
                        self.retry_delay = min(
                            self.retry_delay * 2.0, self.config.retry_max
                        )
            elif kind == "watch_exit":
                if self.watch_process is not None and not self.stop_event.is_set():
                    LOG.warning("FCI state watcher exited with code %s", value)

    def _evaluate_health(self):
        if self.launch_process is None:
            return
        if self.last_heartbeat is None:
            if self.stack_started_at is not None and (
                time.monotonic() - self.stack_started_at > self.config.startup_timeout
            ):
                self._handle_connection_loss("no FCI state heartbeat during startup")
            return
        if time.monotonic() - self.last_heartbeat > self.config.heartbeat_timeout:
            self._handle_connection_loss("FCI state heartbeat timeout")

    def _handle_connection_loss(self, reason):
        self.status["fci_connected"] = False
        self.start_requested = False
        self.last_error = reason
        self._stop_stack()
        self._set_state("FCI_LOST", reason)
        if self.config.auto_start:
            self.next_start = time.monotonic() + self.retry_delay
            self.retry_delay = min(self.retry_delay * 2.0, self.config.retry_max)

    def handle_control(self, request):
        command = request.get("command") if isinstance(request, dict) else None
        if command == "status":
            return {"ok": True, "status": self.snapshot()}
        if command == "start":
            if self._launch_running():
                return {
                    "ok": False,
                    "error_code": "ALREADY_RUNNING",
                    "error": "the managed ROS stack is already running",
                    "status": self.snapshot(),
                }
            if self._existing_ros_stack():
                return {
                    "ok": False,
                    "error_code": "UNMANAGED_STACK",
                    "error": "existing ROS nodes are already running",
                    "status": self.snapshot(),
                }
            if not self._fci_endpoint_reachable(force=True):
                self.status["fci_connected"] = False
                self._set_state("FCI_LOST", "FCI endpoint unavailable")
                return {
                    "ok": False,
                    "error_code": "FCI_UNAVAILABLE",
                    "error": "FCI endpoint is unavailable",
                    "status": self.snapshot(),
                }
            self.start_requested = True
            self.next_start = 0.0
            self.retry_delay = self.config.retry_min
            self.last_error = ""
            self._set_state("START_REQUESTED")
            return {"ok": True, "accepted": True, "status": self.snapshot()}
        if command == "clear_fault":
            return {
                "ok": False,
                "error": "fault handling is disabled; supervisor follows FCI heartbeat only",
            }
        return {"ok": False, "error": "unknown command"}

    def _start_control_server(self):
        self.config.state_dir.mkdir(parents=True, exist_ok=True)
        try:
            self.config.control_socket.unlink()
        except FileNotFoundError:
            pass
        self.control_server = ControlServer(str(self.config.control_socket), ControlHandler)
        self.control_server.supervisor = self
        os.chmod(self.config.control_socket, 0o600)
        threading.Thread(
            target=self.control_server.serve_forever,
            name="control-server",
            daemon=True,
        ).start()

    def _stop_control_server(self):
        if self.control_server is not None:
            self.control_server.shutdown()
            self.control_server.server_close()
            self.control_server = None
        try:
            self.config.control_socket.unlink()
        except FileNotFoundError:
            pass

    def run(self):
        self._start_control_server()
        self._write_status(force=True)
        while not self.stop_event.is_set():
            self._drain_events()

            if self.launch_process is None:
                should_start = self.config.auto_start or self.start_requested
                if should_start and time.monotonic() >= self.next_start:
                    if self._fci_endpoint_reachable():
                        self.start_requested = False
                        self._start_stack()
                        if self.launch_process is None and self.config.auto_start:
                            self.next_start = time.monotonic() + self.retry_delay
                            self.retry_delay = min(
                                self.retry_delay * 2.0, self.config.retry_max
                            )
                    else:
                        self.status["fci_connected"] = False
                        self.start_requested = False
                        self._set_state("FCI_LOST", "FCI endpoint unavailable")
                        if self.config.auto_start:
                            self.retry_delay = self.config.retry_min
                            self.next_start = (
                                time.monotonic() + self.config.fci_probe_period
                            )
                elif not should_start and self.status["state"] in {
                    "WAITING_FOR_START",
                    "START_REQUESTED",
                }:
                    self.status["fci_connected"] = False
                    self.last_error = ""
                    self._set_state("WAITING_FOR_START")
            else:
                self._evaluate_health()

            self.status["container_running"] = self._container_running()
            self.status["ros_process_running"] = self._launch_running()
            self._write_status()
            self.stop_event.wait(self.config.poll_period)

        self._stop_stack()
        self._stop_control_server()
        self._write_status(force=True)

    def _launch_running(self):
        return self.launch_process is not None and self.launch_process.poll() is None

    def shutdown(self, _signum=None, _frame=None):
        LOG.info("shutdown requested")
        self.stop_event.set()


def main():
    logging.basicConfig(
        level=os.environ.get("FCI_LOG_LEVEL", "INFO"),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    config = Config()
    supervisor = Supervisor(config)
    signal.signal(signal.SIGINT, supervisor.shutdown)
    signal.signal(signal.SIGTERM, supervisor.shutdown)
    try:
        supervisor.run()
    except KeyboardInterrupt:
        supervisor.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
