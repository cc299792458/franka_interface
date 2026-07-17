#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/multi_interface_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <ros/node_handle.h>
#include <ros/publisher.h>
#include <ros/subscriber.h>
#include <std_msgs/Float64MultiArray.h>

namespace franka_interface {

class JointImpedanceController
    : public controller_interface::MultiInterfaceController<
          franka_hw::FrankaModelInterface,
          franka_hw::FrankaStateInterface,
          hardware_interface::EffortJointInterface> {
 public:
  bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle) override;
  void starting(const ros::Time& time) override;
  void update(const ros::Time& time, const ros::Duration& period) override;

 private:
  struct Command {
    std::array<double, 7> q_d{};
    std::array<double, 7> dq_d{};
  };

  static bool readArrayParam(
      const ros::NodeHandle& node_handle,
      const std::string& name,
      std::array<double, 7>* values,
      bool required);

  static bool validateNonNegative(
      const std::array<double, 7>& values,
      const std::string& name);

  static std::array<double, 7> saturateTorqueRate(
      const std::array<double, 7>& tau_d_calculated,
      const std::array<double, 7>& tau_j_d,
      double max_delta_tau);

  void commandCallback(const std_msgs::Float64MultiArrayConstPtr& msg);
  void publishDebug(
      const ros::Time& time,
      const std::array<double, 7>& tau_commanded,
      const std::array<double, 7>& tau_measured,
      const std::array<double, 7>& tau_j_d,
      const std::array<double, 7>& coriolis,
      const std::array<double, 7>& q,
      const std::array<double, 7>& q_d,
      const std::array<double, 7>& dq);

  std::unique_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::unique_ptr<franka_hw::FrankaStateHandle> state_handle_;
  std::vector<hardware_interface::JointHandle> joint_handles_;

  realtime_tools::RealtimeBuffer<Command> command_buffer_;
  ros::Subscriber command_subscriber_;
  realtime_tools::RealtimePublisher<std_msgs::Float64MultiArray> debug_publisher_;

  std::array<double, 7> k_gains_{};
  std::array<double, 7> d_gains_{};

  double coriolis_factor_{1.0};
  double max_delta_tau_{1.0};
  double velocity_filter_alpha_{0.99};
  double publish_rate_{10.0};
  ros::Time last_debug_publish_time_;

  std::array<double, 7> dq_filtered_{};
  std::array<double, 7> hold_q_d_{};
  bool has_initial_target_{false};
  std::atomic<bool> motion_allowed_{false};
  std::atomic<bool> command_valid_{false};
};

}  // namespace franka_interface
