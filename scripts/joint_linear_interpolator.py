#!/usr/bin/env python3
import math
import threading

import rospy
from franka_msgs.msg import FrankaState
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray


class JointLinearInterpolator:
    def __init__(self):
        self.arm_id = rospy.get_param("~arm_id", "panda")
        self.joint_names = rospy.get_param(
            "~joint_names", [f"{self.arm_id}_joint{i}" for i in range(1, 8)]
        )
        self.state_topic = rospy.get_param("~state_topic", "/joint_states")
        self.franka_state_topic = rospy.get_param(
            "~franka_state_topic", "/franka_state_controller/franka_states"
        )
        self.command_topic = rospy.get_param(
            "~command_topic", "/joint_impedance_controller/command"
        )
        self.target_topic = rospy.get_param("~target_topic", "~target")
        self.delta_topic = rospy.get_param(
            "~delta_topic", "/joint_linear_interpolator/delta"
        )
        self.clear_topic = rospy.get_param(
            "~clear_topic", "/joint_linear_interpolator/clear"
        )
        self.rate_hz = float(rospy.get_param("~rate", 100.0))
        self.default_duration = float(rospy.get_param("~default_duration", 2.0))
        self.min_duration = float(rospy.get_param("~min_duration", 1.0))
        self.max_duration = float(rospy.get_param("~max_duration", 30.0))
        self.hold_on_non_move = bool(rospy.get_param("~hold_on_non_move", True))

        self._validate_params()

        self._lock = threading.Lock()
        self._latest_q = None
        self._latest_robot_q = None
        self._commanded_q = None
        self._active_trajectory = None
        self._motion_allowed = False
        self._safety_hold_q = None
        self._last_motion_state = None

        self._command_pub = rospy.Publisher(
            self.command_topic, Float64MultiArray, queue_size=1
        )
        self._state_sub = rospy.Subscriber(
            self.state_topic, JointState, self._state_callback, queue_size=1
        )
        self._franka_state_sub = rospy.Subscriber(
            self.franka_state_topic,
            FrankaState,
            self._franka_state_callback,
            queue_size=1,
        )
        self._target_sub = rospy.Subscriber(
            self.target_topic, Float64MultiArray, self._target_callback, queue_size=1
        )
        self._delta_sub = rospy.Subscriber(
            self.delta_topic, Float64MultiArray, self._delta_callback, queue_size=1
        )
        self._clear_sub = rospy.Subscriber(
            self.clear_topic, Empty, self._clear_callback, queue_size=1
        )

    def _validate_params(self):
        if len(self.joint_names) != 7:
            raise ValueError("~joint_names must contain exactly 7 names")
        if self.rate_hz <= 0.0:
            raise ValueError("~rate must be positive")
        if self.min_duration <= 0.0:
            raise ValueError("~min_duration must be positive")
        if self.max_duration < self.min_duration:
            raise ValueError("~max_duration must be >= ~min_duration")
        if self.default_duration <= 0.0:
            raise ValueError("~default_duration must be positive")

    def _state_callback(self, msg):
        name_to_position = dict(zip(msg.name, msg.position))
        try:
            q = [name_to_position[name] for name in self.joint_names]
        except KeyError as exc:
            rospy.logerr_throttle(
                1.0, "joint_linear_interpolator: missing joint in JointState: %s", exc
            )
            return

        with self._lock:
            if self._latest_robot_q is None:
                self._latest_q = q
            if self._commanded_q is None:
                self._commanded_q = list(q)

    @staticmethod
    def _current_error_names(msg):
        return [
            name
            for name in msg.current_errors.__slots__
            if bool(getattr(msg.current_errors, name))
        ]

    def _franka_state_callback(self, msg):
        if len(msg.q) != 7:
            rospy.logerr_throttle(
                1.0, "joint_linear_interpolator: FrankaState.q must contain 7 values"
            )
            return

        error_names = self._current_error_names(msg)
        motion_allowed = (
            msg.robot_mode == FrankaState.ROBOT_MODE_MOVE and not error_names
        )
        motion_state = "MOVE" if motion_allowed else "NON_MOVE"
        if error_names:
            motion_state = "ERROR"

        with self._lock:
            previous_motion_state = self._last_motion_state
            self._last_motion_state = motion_state
            self._latest_robot_q = list(msg.q)
            self._latest_q = list(msg.q)
            if self._commanded_q is None:
                self._commanded_q = list(msg.q)
            self._motion_allowed = motion_allowed

            if self.hold_on_non_move and not motion_allowed:
                self._active_trajectory = None
                self._safety_hold_q = list(msg.q)
                self._commanded_q = list(msg.q)
            elif motion_allowed and previous_motion_state != "MOVE":
                # Do not resume a trajectory that was active before the stop.
                self._active_trajectory = None
                self._safety_hold_q = None

        if motion_state != previous_motion_state:
            if error_names:
                rospy.logwarn(
                    "joint_linear_interpolator: motion inhibited by robot errors: %s",
                    error_names,
                )
            else:
                rospy.loginfo(
                    "joint_linear_interpolator: robot_mode=%d; motion %s",
                    msg.robot_mode,
                    "allowed" if motion_allowed else "inhibited",
                )

    def _target_callback(self, msg):
        if len(msg.data) not in (7, 8):
            rospy.logerr(
                "joint_linear_interpolator: target must contain 7 q values or 7 q values + duration"
            )
            return

        q_goal = list(msg.data[:7])
        duration = self.default_duration
        if len(msg.data) == 8:
            duration = float(msg.data[7])
        duration = min(max(duration, self.min_duration), self.max_duration)

        with self._lock:
            if self._latest_q is None:
                rospy.logerr("joint_linear_interpolator: no joint state received yet")
                return
            if self.hold_on_non_move and not self._motion_allowed:
                rospy.logwarn_throttle(
                    1.0,
                    "joint_linear_interpolator: ignoring target while robot is not in MOVE mode",
                )
                return
            q_start = self._current_commanded_position_locked(rospy.Time.now())
            if q_start is None:
                rospy.logerr("joint_linear_interpolator: no commanded position available")
                return
            self._commanded_q = list(q_start)
            self._active_trajectory = {
                "q_start": q_start,
                "q_goal": q_goal,
                "duration": duration,
                "start_time": rospy.Time.now(),
            }

        rospy.loginfo(
            "joint_linear_interpolator: new target duration=%.3fs q_goal=%s",
            duration,
            q_goal,
        )

    def _delta_callback(self, msg):
        if len(msg.data) != 7:
            rospy.logerr(
                "joint_linear_interpolator: delta must contain exactly 7 values"
            )
            return

        delta = [float(value) for value in msg.data]
        if not all(math.isfinite(value) for value in delta):
            rospy.logerr("joint_linear_interpolator: delta contains a non-finite value")
            return

        duration = min(
            max(self.default_duration, self.min_duration), self.max_duration
        )
        with self._lock:
            if self._latest_q is None:
                rospy.logerr("joint_linear_interpolator: no joint state received yet")
                return
            if self.hold_on_non_move and not self._motion_allowed:
                rospy.logwarn_throttle(
                    1.0,
                    "joint_linear_interpolator: ignoring delta while robot is not in MOVE mode",
                )
                return

            q_start = self._current_commanded_position_locked(rospy.Time.now())
            if q_start is None:
                rospy.logerr("joint_linear_interpolator: no commanded position available")
                return
            q_goal = [position + change for position, change in zip(q_start, delta)]
            self._commanded_q = list(q_start)
            self._active_trajectory = {
                "q_start": q_start,
                "q_goal": q_goal,
                "duration": duration,
                "start_time": rospy.Time.now(),
            }

        rospy.loginfo(
            "joint_linear_interpolator: delta duration=%.3fs delta=%s q_goal=%s",
            duration,
            delta,
            q_goal,
        )

    def _clear_callback(self, _msg):
        with self._lock:
            self._active_trajectory = None
        rospy.loginfo("joint_linear_interpolator: trajectory cleared")

    def _current_commanded_position_locked(self, now):
        if self._active_trajectory is None:
            if self._commanded_q is not None:
                return list(self._commanded_q)
            if self._latest_q is not None:
                return list(self._latest_q)
            return None

        trajectory = self._active_trajectory
        elapsed = (now - trajectory["start_time"]).to_sec()
        duration = trajectory["duration"]
        ratio = min(max(elapsed / duration, 0.0), 1.0)
        q_start = trajectory["q_start"]
        q_goal = trajectory["q_goal"]
        q_cmd = [
            start + ratio * (goal - start)
            for start, goal in zip(q_start, q_goal)
        ]
        if ratio >= 1.0:
            self._active_trajectory = None
        return q_cmd

    def _sample_trajectory(self, now):
        with self._lock:
            if self.hold_on_non_move and self._safety_hold_q is not None:
                return list(self._safety_hold_q)

            if self._active_trajectory is None:
                return None

            q_cmd = self._current_commanded_position_locked(now)
            self._commanded_q = list(q_cmd)
            return q_cmd

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            q_cmd = self._sample_trajectory(rospy.Time.now())
            if q_cmd is not None:
                command = Float64MultiArray()
                command.data = q_cmd + [0.0] * 7
                self._command_pub.publish(command)
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("joint_linear_interpolator")
    node = JointLinearInterpolator()
    node.run()
