#!/usr/bin/env python3
import threading

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class FollowJointTarget:
    def __init__(self):
        self.joint_names = rospy.get_param("~joint_names")
        self.rate = float(rospy.get_param("~rate", 100.0))
        self.alpha = float(rospy.get_param("~alpha", 1.0))
        self.command_topic = rospy.get_param(
            "~command_topic", "/joint_impedance_controller/command"
        )
        self.state_topic = rospy.get_param(
            "~state_topic", "/franka_state_controller/joint_states"
        )

        if len(self.joint_names) != 7:
            raise ValueError("~joint_names must contain exactly 7 names")
        if self.rate <= 0.0:
            raise ValueError("~rate must be positive")
        if self.alpha < 0.0 or self.alpha > 1.0:
            raise ValueError("~alpha must be in [0, 1]")

        self._lock = threading.Lock()
        self._latest_q = None
        self._target_q = None

        self._publisher = rospy.Publisher(
            self.command_topic, Float64MultiArray, queue_size=1
        )
        self._subscriber = rospy.Subscriber(
            self.state_topic, JointState, self._state_callback, queue_size=1
        )

    def _state_callback(self, msg):
        name_to_position = dict(zip(msg.name, msg.position))
        try:
            q = [name_to_position[name] for name in self.joint_names]
        except KeyError as exc:
            rospy.logerr_throttle(
                1.0, "follow_joint_target: missing joint in JointState: %s", exc
            )
            return

        with self._lock:
            self._latest_q = q
            if self._target_q is None:
                self._target_q = list(q)

    def run(self):
        rate = rospy.Rate(self.rate)
        while not rospy.is_shutdown():
            with self._lock:
                latest_q = None if self._latest_q is None else list(self._latest_q)
                if latest_q is not None:
                    if self._target_q is None:
                        self._target_q = list(latest_q)
                    else:
                        self._target_q = [
                            (1.0 - self.alpha) * target + self.alpha * current
                            for target, current in zip(self._target_q, latest_q)
                        ]
                    target_q = list(self._target_q)
                else:
                    target_q = None

            if target_q is not None:
                command = Float64MultiArray()
                command.data = target_q + [0.0] * 7
                self._publisher.publish(command)

            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("follow_joint_target")
    node = FollowJointTarget()
    node.run()
