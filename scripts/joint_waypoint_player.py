#!/usr/bin/env python3
import bisect
import math
import threading
import time

import rospy
from franka_msgs.msg import FrankaState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory


class JointWaypointPlayer:
    def __init__(self):
        self.arm_id = rospy.get_param("~arm_id", "panda")
        self.joint_names = rospy.get_param(
            "~joint_names", [f"{self.arm_id}_joint{i}" for i in range(1, 8)]
        )
        self.trajectory_topic = rospy.get_param(
            "~trajectory_topic", "/joint_waypoint_player/trajectory"
        )
        self.command_topic = rospy.get_param(
            "~command_topic", "/joint_impedance_controller/command"
        )
        self.franka_state_topic = rospy.get_param(
            "~franka_state_topic", "/franka_state_controller/franka_states"
        )
        self.source_rate_hz = float(rospy.get_param("~source_rate", 40.0))
        self.rate_hz = float(rospy.get_param("~rate", 200.0))
        self.state_timeout = float(rospy.get_param("~state_timeout", 1.0))
        self.hold_on_non_move = bool(rospy.get_param("~hold_on_non_move", True))

        self._validate_params()

        self._lock = threading.Lock()
        self._motion_allowed = False
        self._last_state_monotonic = None
        self._last_motion_state = None
        self._active_trajectory = None

        self._command_pub = rospy.Publisher(
            self.command_topic, Float64MultiArray, queue_size=1
        )
        self._trajectory_sub = rospy.Subscriber(
            self.trajectory_topic,
            JointTrajectory,
            self._trajectory_callback,
            queue_size=1,
        )
        self._franka_state_sub = rospy.Subscriber(
            self.franka_state_topic,
            FrankaState,
            self._franka_state_callback,
            queue_size=1,
        )

        rospy.loginfo(
            "joint_waypoint_player: waiting for %s at %.3f Hz",
            self.trajectory_topic,
            self.rate_hz,
        )

    def _validate_params(self):
        if len(self.joint_names) != 7:
            raise ValueError("~joint_names must contain exactly 7 names")
        if self.source_rate_hz <= 0.0:
            raise ValueError("~source_rate must be positive")
        if self.rate_hz <= 0.0:
            raise ValueError("~rate must be positive")
        if self.state_timeout <= 0.0:
            raise ValueError("~state_timeout must be positive")

    @staticmethod
    def _error_names(msg):
        return [
            name
            for name in msg.current_errors.__slots__
            if bool(getattr(msg.current_errors, name))
        ]

    def _franka_state_callback(self, msg):
        if len(msg.q) != 7:
            rospy.logerr_throttle(
                1.0,
                "joint_waypoint_player: FrankaState.q must contain 7 values",
            )
            return

        errors = self._error_names(msg)
        motion_allowed = (
            msg.robot_mode == FrankaState.ROBOT_MODE_MOVE and not errors
        )
        motion_state = "MOVE" if motion_allowed else "NON_MOVE"
        if errors:
            motion_state = "ERROR"

        with self._lock:
            previous_motion_state = self._last_motion_state
            self._motion_allowed = motion_allowed
            self._last_state_monotonic = time.monotonic()
            self._last_motion_state = motion_state

            if self.hold_on_non_move and not motion_allowed:
                # Do not resume a partially executed trajectory after a stop.
                self._active_trajectory = None

        if motion_state != previous_motion_state:
            if errors:
                rospy.logwarn(
                    "joint_waypoint_player: motion inhibited by robot errors: %s",
                    errors,
                )
            else:
                rospy.loginfo(
                    "joint_waypoint_player: robot_mode=%d; motion %s",
                    msg.robot_mode,
                    "allowed" if motion_allowed else "inhibited",
                )

    def _joint_order(self, message_joint_names):
        if not message_joint_names:
            return list(range(7))

        if len(set(message_joint_names)) != len(message_joint_names):
            raise ValueError("trajectory joint_names contains duplicates")

        name_to_index = {
            name: index for index, name in enumerate(message_joint_names)
        }
        try:
            return [name_to_index[name] for name in self.joint_names]
        except KeyError as exc:
            raise ValueError(
                "trajectory is missing configured joint {}".format(exc.args[0])
            )

    def _extract_trajectory(self, msg):
        if not msg.points:
            return [], []

        order = self._joint_order(msg.joint_names)
        expected_length = len(msg.joint_names) if msg.joint_names else 7
        waypoints = []
        timestamps = []
        has_timing = any(
            point.time_from_start.to_sec() > 0.0 for point in msg.points
        )

        for point_index, point in enumerate(msg.points):
            if len(point.positions) != expected_length:
                raise ValueError(
                    "point {} contains {} positions; expected {}".format(
                        point_index,
                        len(point.positions),
                        expected_length,
                    )
                )

            waypoint = [float(point.positions[index]) for index in order]
            if not all(math.isfinite(value) for value in waypoint):
                raise ValueError(
                    "point {} contains a non-finite position".format(point_index)
                )
            waypoints.append(waypoint)

            if has_timing:
                timestamp = float(point.time_from_start.to_sec())
                if not math.isfinite(timestamp) or timestamp < 0.0:
                    raise ValueError(
                        "point {} contains an invalid time_from_start".format(
                            point_index
                        )
                    )
                timestamps.append(timestamp)

        if has_timing:
            if timestamps[0] != 0.0 or any(
                later <= earlier
                for earlier, later in zip(timestamps, timestamps[1:])
            ):
                raise ValueError(
                    "trajectory time_from_start values must start at zero and increase"
                )
        else:
            timestamps = [index / self.source_rate_hz for index in range(len(waypoints))]

        return waypoints, timestamps

    def _trajectory_callback(self, msg):
        try:
            waypoints, timestamps = self._extract_trajectory(msg)
        except ValueError as exc:
            rospy.logerr("joint_waypoint_player: invalid trajectory: %s", exc)
            return

        with self._lock:
            if not waypoints:
                self._active_trajectory = None
                rospy.loginfo("joint_waypoint_player: trajectory cleared")
                return

            if self.hold_on_non_move and not self._motion_allowed:
                rospy.logwarn(
                    "joint_waypoint_player: ignoring trajectory while motion is inhibited"
                )
                return

            self._active_trajectory = {
                "waypoints": waypoints,
                "timestamps": timestamps,
                "start_time": time.monotonic(),
            }

        rospy.loginfo(
            "joint_waypoint_player: accepted %d waypoints; duration=%.3fs output_rate=%.3f Hz",
            len(waypoints),
            timestamps[-1],
            self.rate_hz,
        )

    def _sample_command(self):
        with self._lock:
            if self._active_trajectory is None:
                return None, False

            state_age = None
            if self._last_state_monotonic is not None:
                state_age = time.monotonic() - self._last_state_monotonic

            if (
                self.hold_on_non_move
                and (
                    not self._motion_allowed
                    or state_age is None
                    or state_age > self.state_timeout
                )
            ):
                self._active_trajectory = None
                return None, False

            waypoints = self._active_trajectory["waypoints"]
            timestamps = self._active_trajectory["timestamps"]
            elapsed = max(0.0, time.monotonic() - self._active_trajectory["start_time"])
            trajectory_duration = timestamps[-1]

            if len(waypoints) == 1 or elapsed >= trajectory_duration:
                waypoint = list(waypoints[-1])
                self._active_trajectory = None
                return waypoint, True

            segment_index = bisect.bisect_right(timestamps, elapsed) - 1
            segment_index = max(0, min(segment_index, len(waypoints) - 2))
            segment_duration = timestamps[segment_index + 1] - timestamps[segment_index]
            interpolation = (
                elapsed - timestamps[segment_index]
            ) / segment_duration
            q_start = waypoints[segment_index]
            q_goal = waypoints[segment_index + 1]
            waypoint = [
                start + interpolation * (goal - start)
                for start, goal in zip(q_start, q_goal)
            ]
            return waypoint, False

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            waypoint, completed = self._sample_command()
            if waypoint is not None:
                command = Float64MultiArray()
                # The controller command is q_d followed by dq_d. This player
                # intentionally supplies positions only and keeps dq_d at zero.
                command.data = waypoint + [0.0] * 7
                self._command_pub.publish(command)

                if completed:
                    rospy.loginfo("joint_waypoint_player: trajectory completed")

            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("joint_waypoint_player")
    JointWaypointPlayer().run()
