#!/usr/bin/env python3
import math

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


def main():
    rospy.init_node("send_joint_step", anonymous=True)

    arm_id = rospy.get_param("~arm_id", "panda")
    joint_index = int(rospy.get_param("~joint_index", 1))
    step_deg = float(rospy.get_param("~step_deg", -5.0))
    state_topic = rospy.get_param("~state_topic", "/joint_states")
    command_topic = rospy.get_param(
        "~command_topic", "/joint_impedance_controller/command"
    )

    if joint_index < 1 or joint_index > 7:
        raise ValueError("~joint_index must be in [1, 7]")

    joint_names = [f"{arm_id}_joint{i}" for i in range(1, 8)]
    state = rospy.wait_for_message(state_topic, JointState, timeout=3.0)
    name_to_position = dict(zip(state.name, state.position))
    q = [name_to_position[name] for name in joint_names]

    q[joint_index - 1] += math.radians(step_deg)

    publisher = rospy.Publisher(command_topic, Float64MultiArray, queue_size=1)
    rospy.sleep(0.5)

    command = Float64MultiArray()
    command.data = q
    publisher.publish(command)
    rospy.sleep(0.5)

    rospy.loginfo(
        "sent %s_joint%d step %.3f deg; q_d=%s",
        arm_id,
        joint_index,
        step_deg,
        q,
    )


if __name__ == "__main__":
    main()
