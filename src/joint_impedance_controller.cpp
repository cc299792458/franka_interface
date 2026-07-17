#include <franka_interface/joint_impedance_controller.h>

#include <algorithm>
#include <franka/robot_state.h>
#include <pluginlib/class_list_macros.h>
#include <ros/console.h>

namespace franka_interface {

bool JointImpedanceController::init(
    hardware_interface::RobotHW* robot_hw,
    ros::NodeHandle& node_handle) {
  std::string arm_id;
  if (!node_handle.getParam("arm_id", arm_id)) {
    ROS_ERROR("JointImpedanceController: missing parameter arm_id");
    return false;
  }

  std::vector<std::string> joint_names;
  if (!node_handle.getParam("joint_names", joint_names) || joint_names.size() != 7) {
    ROS_ERROR("JointImpedanceController: joint_names must contain exactly 7 names");
    return false;
  }

  if (!readArrayParam(node_handle, "k_gains", &k_gains_, true) ||
      !readArrayParam(node_handle, "d_gains", &d_gains_, true)) {
    return false;
  }
  if (!validateNonNegative(k_gains_, "k_gains") ||
      !validateNonNegative(d_gains_, "d_gains")) {
    return false;
  }

  node_handle.param("coriolis_factor", coriolis_factor_, coriolis_factor_);
  node_handle.param("max_delta_tau", max_delta_tau_, max_delta_tau_);
  node_handle.param("velocity_filter_alpha", velocity_filter_alpha_, velocity_filter_alpha_);
  node_handle.param("publish_rate", publish_rate_, publish_rate_);
  velocity_filter_alpha_ = std::min(1.0, std::max(0.0, velocity_filter_alpha_));
  publish_rate_ = std::max(0.0, publish_rate_);

  auto* model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
  auto* state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
  auto* effort_interface = robot_hw->get<hardware_interface::EffortJointInterface>();
  if (model_interface == nullptr || state_interface == nullptr || effort_interface == nullptr) {
    ROS_ERROR("JointImpedanceController: required hardware interface is unavailable");
    return false;
  }

  try {
    model_handle_.reset(new franka_hw::FrankaModelHandle(model_interface->getHandle(arm_id + "_model")));
    state_handle_.reset(new franka_hw::FrankaStateHandle(state_interface->getHandle(arm_id + "_robot")));
    for (const auto& joint_name : joint_names) {
      joint_handles_.push_back(effort_interface->getHandle(joint_name));
    }
  } catch (const hardware_interface::HardwareInterfaceException& ex) {
    ROS_ERROR_STREAM("JointImpedanceController: hardware handle error: " << ex.what());
    return false;
  }

  Command initial_command;
  command_buffer_.initRT(initial_command);

  std::array<double, 7> initial_q_d{};
  has_initial_target_ = readArrayParam(node_handle, "q_d", &initial_q_d, false);
  if (has_initial_target_) {
    Command command;
    command.q_d = initial_q_d;
    command_buffer_.writeFromNonRT(command);
    command_valid_.store(true);
  }

  command_subscriber_ = node_handle.subscribe<std_msgs::Float64MultiArray>(
      "command", 1, &JointImpedanceController::commandCallback, this);
  debug_publisher_.init(node_handle, "debug_tau", 1);

  std::fill(dq_filtered_.begin(), dq_filtered_.end(), 0.0);
  return true;
}

void JointImpedanceController::starting(const ros::Time& time) {
  const franka::RobotState robot_state = state_handle_->getRobotState();
  std::copy(robot_state.dq.begin(), robot_state.dq.end(), dq_filtered_.begin());
  std::copy(robot_state.q.begin(), robot_state.q.end(), hold_q_d_.begin());
  last_debug_publish_time_ = time;

  const bool motion_allowed =
      robot_state.robot_mode == franka::RobotMode::kMove &&
      !static_cast<bool>(robot_state.current_errors);
  motion_allowed_.store(motion_allowed);

  if (!has_initial_target_) {
    Command command;
    command.q_d = hold_q_d_;
    command.dq_d.fill(0.0);
    command_buffer_.writeFromNonRT(command);
  }
  command_valid_.store(motion_allowed);

  if (!motion_allowed) {
    Command command;
    command.q_d = robot_state.q;
    command.dq_d.fill(0.0);
    command_buffer_.writeFromNonRT(command);
    command_valid_.store(false);
  }
}

void JointImpedanceController::update(const ros::Time& time, const ros::Duration& /*period*/) {
  const franka::RobotState robot_state = state_handle_->getRobotState();
  const std::array<double, 7> coriolis = model_handle_->getCoriolis();
  Command command = *command_buffer_.readFromRT();

  const bool motion_allowed =
      robot_state.robot_mode == franka::RobotMode::kMove &&
      !static_cast<bool>(robot_state.current_errors);
  motion_allowed_.store(motion_allowed);
  if (!motion_allowed) {
    command.q_d = robot_state.q;
    command.dq_d.fill(0.0);
  } else if (!command_valid_.load()) {
    command.q_d = hold_q_d_;
    command.dq_d.fill(0.0);
  }

  for (size_t i = 0; i < 7; ++i) {
    dq_filtered_[i] =
        (1.0 - velocity_filter_alpha_) * dq_filtered_[i] + velocity_filter_alpha_ * robot_state.dq[i];
  }

  std::array<double, 7> tau_d_calculated{};
  for (size_t i = 0; i < 7; ++i) {
    tau_d_calculated[i] =
        k_gains_[i] * (command.q_d[i] - robot_state.q[i]) +
        d_gains_[i] * (command.dq_d[i] - dq_filtered_[i]) +
        coriolis_factor_ * coriolis[i];
  }

  const std::array<double, 7> tau_d_saturated =
      saturateTorqueRate(tau_d_calculated, robot_state.tau_J_d, max_delta_tau_);

  for (size_t i = 0; i < 7; ++i) {
    joint_handles_[i].setCommand(tau_d_saturated[i]);
  }

  publishDebug(
      time,
      tau_d_saturated,
      robot_state.tau_J,
      robot_state.tau_J_d,
      coriolis,
      robot_state.q,
      command.q_d,
      dq_filtered_);
}

bool JointImpedanceController::readArrayParam(
    const ros::NodeHandle& node_handle,
    const std::string& name,
    std::array<double, 7>* values,
    bool required) {
  std::vector<double> vector;
  if (!node_handle.getParam(name, vector)) {
    if (required) {
      ROS_ERROR_STREAM("JointImpedanceController: missing parameter " << name);
    }
    return false;
  }
  if (vector.size() != 7) {
    ROS_ERROR_STREAM("JointImpedanceController: parameter " << name << " must have 7 elements");
    return false;
  }
  std::copy(vector.begin(), vector.end(), values->begin());
  return true;
}

bool JointImpedanceController::validateNonNegative(
    const std::array<double, 7>& values,
    const std::string& name) {
  for (size_t i = 0; i < values.size(); ++i) {
    if (values[i] < 0.0) {
      ROS_ERROR_STREAM(
          "JointImpedanceController: parameter " << name
          << " contains a negative value at index " << i);
      return false;
    }
  }
  return true;
}

std::array<double, 7> JointImpedanceController::saturateTorqueRate(
    const std::array<double, 7>& tau_d_calculated,
    const std::array<double, 7>& tau_j_d,
    double max_delta_tau) {
  std::array<double, 7> tau_d_saturated{};
  for (size_t i = 0; i < 7; ++i) {
    const double difference = tau_d_calculated[i] - tau_j_d[i];
    tau_d_saturated[i] =
        tau_j_d[i] + std::max(std::min(difference, max_delta_tau), -max_delta_tau);
  }
  return tau_d_saturated;
}

void JointImpedanceController::commandCallback(
    const std_msgs::Float64MultiArrayConstPtr& msg) {
  if (msg->data.size() != 7 && msg->data.size() != 14) {
    ROS_ERROR("JointImpedanceController: command must contain 7 q_d values or 14 q_d+dq_d values");
    return;
  }

  if (!motion_allowed_.load()) {
    ROS_WARN_THROTTLE(
        1.0,
        "JointImpedanceController: ignoring command while robot is not in MOVE mode");
    return;
  }

  Command command = *command_buffer_.readFromNonRT();
  std::copy(msg->data.begin(), msg->data.begin() + 7, command.q_d.begin());
  if (msg->data.size() == 14) {
    std::copy(msg->data.begin() + 7, msg->data.end(), command.dq_d.begin());
  } else {
    std::fill(command.dq_d.begin(), command.dq_d.end(), 0.0);
  }
  command_buffer_.writeFromNonRT(command);
  command_valid_.store(true);
}

void JointImpedanceController::publishDebug(
    const ros::Time& time,
    const std::array<double, 7>& tau_commanded,
    const std::array<double, 7>& tau_measured,
    const std::array<double, 7>& tau_j_d,
    const std::array<double, 7>& coriolis,
    const std::array<double, 7>& q,
    const std::array<double, 7>& q_d,
    const std::array<double, 7>& dq) {
  if (publish_rate_ <= 0.0) {
    return;
  }
  if ((time - last_debug_publish_time_).toSec() < 1.0 / publish_rate_) {
    return;
  }
  if (!debug_publisher_.trylock()) {
    return;
  }

  auto& data = debug_publisher_.msg_.data;
  data.resize(49);
  const std::array<const std::array<double, 7>*, 7> blocks = {
      &tau_commanded, &tau_measured, &tau_j_d, &coriolis, &q, &q_d, &dq};
  for (size_t block = 0; block < blocks.size(); ++block) {
    for (size_t i = 0; i < 7; ++i) {
      data[block * 7 + i] = (*blocks[block])[i];
    }
  }

  last_debug_publish_time_ = time;
  debug_publisher_.unlockAndPublish();
}

}  // namespace franka_interface

PLUGINLIB_EXPORT_CLASS(
    franka_interface::JointImpedanceController,
    controller_interface::ControllerBase)
