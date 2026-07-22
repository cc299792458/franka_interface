#!/usr/bin/env python3
import math
import time

import rospy
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


DEBUG_TOPIC = "/joint_impedance_controller/debug_tau"
TRAJECTORY_TOPIC = "/joint_waypoint_player/trajectory"
JOINT_COUNT = 7
TARGET_Q_START = 35


def main():
    rospy.init_node("send_joint_step_trajectory", anonymous=True)

    arm_id = rospy.get_param("~arm_id", "panda")
    joint_index = int(rospy.get_param("~joint_index", 1))
    step_deg = float(rospy.get_param("~step_deg", 5.0))
    duration = float(rospy.get_param("~duration", 2.0))
    source_rate = float(rospy.get_param("~source_rate", 40.0))
    debug_topic = rospy.get_param("~debug_topic", DEBUG_TOPIC)
    trajectory_topic = rospy.get_param("~trajectory_topic", TRAJECTORY_TOPIC)

    if joint_index < 1 or joint_index > JOINT_COUNT:
        raise ValueError("~joint_index must be in [1, 7]")
    if duration <= 0.0:
        raise ValueError("~duration must be positive")
    if source_rate <= 0.0:
        raise ValueError("~source_rate must be positive")

    debug_msg = rospy.wait_for_message(
        debug_topic,
        Float64MultiArray,
        timeout=3.0,
    )
    if len(debug_msg.data) < TARGET_Q_START + JOINT_COUNT:
        raise RuntimeError(
            "{} contains too few values to read q_target".format(debug_topic)
        )

    q_start = list(debug_msg.data[TARGET_Q_START:TARGET_Q_START + JOINT_COUNT])
    q_goal = list(q_start)
    q_goal[joint_index - 1] += math.radians(step_deg)

    point_count = max(2, int(round(duration * source_rate)) + 1)
    trajectory = JointTrajectory()
    trajectory.joint_names = [
        "{}_joint{}".format(arm_id, index) for index in range(1, JOINT_COUNT + 1)
    ]

    for point_index in range(point_count):
        ratio = float(point_index) / float(point_count - 1)
        point = JointTrajectoryPoint()
        point.positions = [
            start + ratio * (goal - start)
            for start, goal in zip(q_start, q_goal)
        ]
        point.time_from_start = rospy.Duration(
            float(point_index) / source_rate
        )
        trajectory.points.append(point)

    publisher = rospy.Publisher(
        trajectory_topic,
        JointTrajectory,
        queue_size=1,
    )
    deadline = time.monotonic() + 5.0
    while publisher.get_num_connections() == 0 and time.monotonic() < deadline:
        if rospy.is_shutdown():
            return 1
        rospy.sleep(0.05)

    if publisher.get_num_connections() == 0:
        raise RuntimeError(
            "no subscriber on {}; start joint_waypoint_player first".format(
                trajectory_topic
            )
        )

    publisher.publish(trajectory)
    rospy.loginfo(
        "sent joint%d trajectory from target: step=%.3f deg duration=%.3f s "
        "source_rate=%.3f Hz points=%d",
        joint_index,
        step_deg,
        duration,
        source_rate,
        point_count,
    )
    rospy.loginfo("q_start=%s", q_start)
    rospy.loginfo("q_goal=%s", q_goal)
    rospy.sleep(0.2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
