#!/usr/bin/env python3
import argparse
import json
import sys
import time

import rosgraph
import rospy
from franka_msgs.msg import FrankaState


MODE_NAMES = {
    FrankaState.ROBOT_MODE_OTHER: "OTHER",
    FrankaState.ROBOT_MODE_IDLE: "IDLE",
    FrankaState.ROBOT_MODE_MOVE: "MOVE",
    FrankaState.ROBOT_MODE_GUIDING: "GUIDING",
    FrankaState.ROBOT_MODE_REFLEX: "REFLEX",
    FrankaState.ROBOT_MODE_USER_STOPPED: "USER_STOPPED",
    FrankaState.ROBOT_MODE_AUTOMATIC_ERROR_RECOVERY: "AUTOMATIC_ERROR_RECOVERY",
}


def error_names(errors):
    return [
        name for name in errors.__slots__ if bool(getattr(errors, name))
    ]


def emit(event, **values):
    payload = {
        "event": event,
        "wall_time": time.time(),
    }
    payload.update(values)
    print("FCI_SUPERVISOR_EVENT " + json.dumps(payload, separators=(",", ":")), flush=True)


class StateWatch:
    def __init__(self, loss_timeout, report_period):
        self.loss_timeout = loss_timeout
        self.report_period = report_period
        self.last_state_time = None
        self.last_report_time = 0.0
        self.lost_reported = False
        self.latest = None

    def callback(self, msg):
        now = time.monotonic()
        errors = error_names(msg.current_errors)
        self.last_state_time = now
        self.lost_reported = False
        self.latest = {
            "robot_mode": int(msg.robot_mode),
            "robot_mode_name": MODE_NAMES.get(int(msg.robot_mode), "UNKNOWN"),
            "current_errors": errors,
            "control_command_success_rate": float(msg.control_command_success_rate),
        }

    def report(self, _event):
        now = time.monotonic()
        if self.last_state_time is None:
            return

        age = now - self.last_state_time
        if age > self.loss_timeout:
            if not self.lost_reported:
                emit("lost", age=age, latest=self.latest)
                self.lost_reported = True
            return

        if now - self.last_report_time < self.report_period:
            return
        self.last_report_time = now
        emit("heartbeat", age=age, latest=self.latest)


def wait_for_master(timeout):
    deadline = time.monotonic() + timeout
    master = rosgraph.Master("/fci_state_watch")
    while time.monotonic() < deadline:
        try:
            master.getPid()
            return True
        except Exception:
            time.sleep(0.2)
    return False


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--state-topic", default="/franka_state_controller/franka_states")
    parser.add_argument("--loss-timeout", type=float, default=1.0)
    parser.add_argument("--report-period", type=float, default=0.2)
    parser.add_argument("--master-timeout", type=float, default=10.0)
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])

    if args.loss_timeout <= 0.0 or args.report_period <= 0.0:
        print("loss and report periods must be positive", file=sys.stderr)
        return 2

    if not wait_for_master(args.master_timeout):
        emit("ros_master_unavailable")
        return 3

    rospy.init_node("fci_state_watch", anonymous=False, disable_signals=True)
    watcher = StateWatch(args.loss_timeout, args.report_period)
    rospy.Subscriber(args.state_topic, FrankaState, watcher.callback, queue_size=1)
    rospy.Timer(rospy.Duration(min(args.report_period, 0.2)), watcher.report)
    rospy.spin()
    return 0


if __name__ == "__main__":
    sys.exit(main())
