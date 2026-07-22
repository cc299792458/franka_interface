#!/usr/bin/env python3
import math

import rospy
from std_msgs.msg import Float64MultiArray


def main():
    rospy.init_node("send_joint_step", anonymous=True)

    arm_id = rospy.get_param("~arm_id", "panda")
    joint_index = int(rospy.get_param("~joint_index", 1))
    step_deg = float(rospy.get_param("~step_deg", -5.0))
    delta_topic = rospy.get_param(
        "~delta_topic", "/joint_linear_interpolator/delta"
    )

    if joint_index < 1 or joint_index > 7:
        raise ValueError("~joint_index must be in [1, 7]")

    delta = [0.0] * 7
    delta[joint_index - 1] = math.radians(step_deg)

    publisher = rospy.Publisher(delta_topic, Float64MultiArray, queue_size=1)
    rospy.sleep(0.5)

    command = Float64MultiArray()
    command.data = delta
    publisher.publish(command)
    rospy.sleep(0.5)

    rospy.loginfo(
        "sent %s_joint%d delta %.3f deg; delta=%s",
        arm_id,
        joint_index,
        step_deg,
        delta,
    )


if __name__ == "__main__":
    main()
