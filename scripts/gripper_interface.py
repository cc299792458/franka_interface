#!/usr/bin/env python3
import actionlib
import rospy
from franka_gripper.msg import GraspAction
from franka_gripper.msg import GraspGoal
from franka_gripper.msg import MoveAction
from franka_gripper.msg import MoveGoal
from std_msgs.msg import Empty
from std_msgs.msg import Float64


class GripperInterface:
    def __init__(self):
        self.open_width = float(rospy.get_param("~open_width", 0.08))
        self.open_speed = float(rospy.get_param("~open_speed", 0.05))

        self.close_width = float(rospy.get_param("~close_width", 0.001))
        self.close_speed = float(rospy.get_param("~close_speed", 0.03))
        self.grasp_force = float(rospy.get_param("~grasp_force", 30.0))
        self.min_force = float(rospy.get_param("~min_force", 1.0))
        self.max_force = float(rospy.get_param("~max_force", 70.0))
        self.epsilon_inner = float(rospy.get_param("~epsilon_inner", 0.001))
        self.epsilon_outer = float(rospy.get_param("~epsilon_outer", 0.079))

        self.move_speed = float(rospy.get_param("~move_speed", 0.05))
        self.min_width = float(rospy.get_param("~min_width", 0.0))
        self.max_width = float(rospy.get_param("~max_width", 0.08))

        self.move_action = rospy.get_param(
            "~move_action", "/franka_gripper/move"
        )
        self.grasp_action = rospy.get_param(
            "~grasp_action", "/franka_gripper/grasp"
        )

        self._validate_params()

        self._move_client = actionlib.SimpleActionClient(self.move_action, MoveAction)
        self._grasp_client = actionlib.SimpleActionClient(
            self.grasp_action, GraspAction
        )

        rospy.loginfo("gripper_interface: waiting for %s", self.move_action)
        self._move_client.wait_for_server()
        rospy.loginfo("gripper_interface: waiting for %s", self.grasp_action)
        self._grasp_client.wait_for_server()
        rospy.loginfo("gripper_interface: action servers are ready")

        rospy.Subscriber("~open", Empty, self._open_callback, queue_size=1)
        rospy.Subscriber("~close", Empty, self._close_callback, queue_size=1)
        rospy.Subscriber("~close_force", Float64, self._close_force_callback, queue_size=1)
        rospy.Subscriber("~move", Float64, self._move_callback, queue_size=1)

    def _validate_params(self):
        for name in ("open_speed", "close_speed", "move_speed"):
            if getattr(self, name) <= 0.0:
                raise ValueError(f"~{name} must be positive")
        if self.min_force <= 0.0 or self.max_force < self.min_force:
            raise ValueError("~min_force/~max_force are invalid")
        if self.grasp_force < self.min_force or self.grasp_force > self.max_force:
            raise ValueError(f"~grasp_force must be in [{self.min_force}, {self.max_force}]")
        if self.min_width < 0.0 or self.max_width <= self.min_width:
            raise ValueError("~min_width/~max_width are invalid")
        for name in ("open_width", "close_width"):
            value = getattr(self, name)
            if value < self.min_width or value > self.max_width:
                raise ValueError(f"~{name} must be in [{self.min_width}, {self.max_width}]")
        if self.epsilon_inner < 0.0 or self.epsilon_outer < 0.0:
            raise ValueError("~epsilon_inner and ~epsilon_outer must be non-negative")

    def _send_move(self, width, speed):
        width = self._clamp_width(width)
        goal = MoveGoal(width=width, speed=speed)
        self._move_client.send_goal(goal)
        rospy.loginfo("gripper_interface: move width=%.4f speed=%.4f", width, speed)

    def _send_grasp(self, force):
        force = self._clamp_force(force)
        goal = GraspGoal()
        goal.width = self.close_width
        goal.epsilon.inner = self.epsilon_inner
        goal.epsilon.outer = self.epsilon_outer
        goal.speed = self.close_speed
        goal.force = force
        self._grasp_client.send_goal(goal)
        rospy.loginfo(
            "gripper_interface: grasp width=%.4f eps=[%.4f, %.4f] speed=%.4f force=%.2f",
            goal.width,
            goal.epsilon.inner,
            goal.epsilon.outer,
            goal.speed,
            goal.force,
        )

    def _clamp_width(self, width):
        return min(max(width, self.min_width), self.max_width)

    def _clamp_force(self, force):
        return min(max(force, self.min_force), self.max_force)

    def _open_callback(self, _msg):
        self._send_move(self.open_width, self.open_speed)

    def _close_callback(self, _msg):
        self._send_grasp(self.grasp_force)

    def _close_force_callback(self, msg):
        self._send_grasp(float(msg.data))

    def _move_callback(self, msg):
        self._send_move(float(msg.data), self.move_speed)

    def run(self):
        rospy.spin()


if __name__ == "__main__":
    rospy.init_node("gripper_interface")
    node = GripperInterface()
    node.run()
