#!/usr/bin/env python3
import math

import rospy
from std_msgs.msg import Float64MultiArray


DEBUG_TOPIC = "/joint_impedance_controller/debug_tau"
ACTUAL_Q_START = 28
TARGET_Q_START = 35
JOINT_COUNT = 7


def main():
    rospy.init_node("read_joint_target_once", anonymous=True)

    topic = rospy.get_param("~topic", DEBUG_TOPIC)
    timeout = float(rospy.get_param("~timeout", 3.0))

    try:
        msg = rospy.wait_for_message(
            topic, Float64MultiArray, timeout=timeout
        )
    except rospy.ROSException as exc:
        rospy.logerr("Could not read %s: %s", topic, exc)
        return 1

    required_length = TARGET_Q_START + JOINT_COUNT
    if len(msg.data) < required_length:
        rospy.logerr(
            "%s contains %d values; expected at least %d",
            topic,
            len(msg.data),
            required_length,
        )
        return 1

    q_actual = list(msg.data[ACTUAL_Q_START:ACTUAL_Q_START + JOINT_COUNT])
    q_target = list(msg.data[TARGET_Q_START:TARGET_Q_START + JOINT_COUNT])
    error = [target - actual for actual, target in zip(q_actual, q_target)]

    print("q_actual(rad):", q_actual)
    print("q_target(rad):", q_target)
    print("target_minus_actual(rad):", error)
    print(
        "target_minus_actual(deg):",
        [round(math.degrees(value), 3) for value in error],
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
