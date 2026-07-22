cmake_minimum_required(VERSION 3.0.2)
project(franka_interface)

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  controller_interface
  franka_msgs
  franka_gripper
  franka_hw
  hardware_interface
  pluginlib
  realtime_tools
  roscpp
  rospy
  sensor_msgs
  std_msgs
  trajectory_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
CATKIN_DEPENDS
    actionlib
    controller_interface
    franka_msgs
    franka_gripper
    franka_hw
    hardware_interface
    pluginlib
    realtime_tools
    roscpp
    rospy
    sensor_msgs
    std_msgs
    trajectory_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/joint_impedance_controller.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(FILES franka_interface_plugin.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(PROGRAMS
  scripts/follow_joint_target.py
  scripts/fci_state_watch.py
  scripts/franka_mcp_ros_gateway.py
  scripts/gripper_interface.py
  scripts/joint_linear_interpolator.py
  scripts/joint_waypoint_player.py
  scripts/read_joint_target_once.py
  scripts/recover_franka_errors.sh
  scripts/start_full_system.sh
  scripts/send_joint_step.py
  scripts/send_joint_step_trajectory.py
  scripts/start_franka_control.sh
  scripts/stop_joint_impedance_controller.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
