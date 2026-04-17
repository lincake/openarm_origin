// Copyright 2025 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "openarm_hardware/v10_simple_hardware.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"

namespace openarm_hardware
{

OpenArm_v10HW::OpenArm_v10HW() = default;

bool OpenArm_v10HW::parse_config(const hardware_interface::HardwareInfo & info)
{
  // Parse CAN interface (default: can0)
  auto it = info.hardware_parameters.find("can_interface");
  can_interface_ = (it != info.hardware_parameters.end()) ? it->second : "can0";

  // Parse arm prefix (default: empty for single arm, "left_" or "right_" for bimanual)
  it = info.hardware_parameters.find("arm_prefix");
  arm_prefix_ = (it != info.hardware_parameters.end()) ? it->second : "";

  // Parse gripper enable (default: true for V10)
  it = info.hardware_parameters.find("hand");
  if (it == info.hardware_parameters.end()) {
    hand_ = true;  // Default to true for V10
  } else {
    std::string value = it->second;
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    hand_ = (value == "true");
  }

  // Parse CAN-FD enable (default: false for classic CAN2.0)
  it = info.hardware_parameters.find("can_fd");
  if (it == info.hardware_parameters.end()) {
    can_fd_ = false;
  } else {
    std::string value = it->second;
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    can_fd_ = (value == "true");
  }

  // ========= 只新增这部分：joint sign =========
  if (arm_prefix_ == "right_") {
    joint_signs_ = {{-1.0, -1.0, -1.0, -1.0, +1.0, +1.0, +1.0}};
  } else if (arm_prefix_ == "left_") {
    joint_signs_ = {{-1.0, -1.0, -1.0, -1.0, +1.0, +1.0, +1.0}};
  } else {
    RCLCPP_WARN(
      rclcpp::get_logger("OpenArm_v10HW"),
      "arm_prefix='%s' is unusual, using all +1 signs",
      arm_prefix_.c_str());
    joint_signs_ = {{+1.0, +1.0, +1.0, +1.0, +1.0, +1.0, +1.0}};
  }

  // ========= 只新增这部分：joint limits =========
  if (arm_prefix_ == "right_") {
    joint_lower_limits_ = {{-1.3,  0.0, -1.5, 0.0, -1.5, -0.7, -1.5}};
    joint_upper_limits_ = {{ 3.4,  1.7,  1.5, 2.4,  1.5,  0.7,  1.5}};
  } else if (arm_prefix_ == "left_") {
    joint_lower_limits_ = {{-3.4, -1.7, -1.5, 0.0, -1.5, -0.7, -1.5}};
    joint_upper_limits_ = {{ 1.3,  0.0,  1.5, 2.4,  1.5,  0.7,  1.5}};
  } else {
    joint_lower_limits_ = {{-1.3,  0.0, -1.5, 0.0, -1.5, -0.7, -1.5}};
    joint_upper_limits_ = {{ 3.4,  1.7,  1.5, 2.4,  1.5,  0.7,  1.5}};
  }

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
              "Configuration: CAN=%s, arm_prefix=%s, hand=%s, can_fd=%s",
              can_interface_.c_str(), arm_prefix_.c_str(),
              hand_ ? "enabled" : "disabled", can_fd_ ? "enabled" : "disabled");

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
              "[%s] joint_signs=[%.1f %.1f %.1f %.1f %.1f %.1f %.1f]",
              arm_prefix_.c_str(),
              joint_signs_[0], joint_signs_[1], joint_signs_[2], joint_signs_[3],
              joint_signs_[4], joint_signs_[5], joint_signs_[6]);

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
              "[%s] joint_limits lower=[%.2f %.2f %.2f %.2f %.2f %.2f %.2f], "
              "upper=[%.2f %.2f %.2f %.2f %.2f %.2f %.2f]",
              arm_prefix_.c_str(),
              joint_lower_limits_[0], joint_lower_limits_[1], joint_lower_limits_[2],
              joint_lower_limits_[3], joint_lower_limits_[4], joint_lower_limits_[5],
              joint_lower_limits_[6],
              joint_upper_limits_[0], joint_upper_limits_[1], joint_upper_limits_[2],
              joint_upper_limits_[3], joint_upper_limits_[4], joint_upper_limits_[5],
              joint_upper_limits_[6]);

  return true;
}

void OpenArm_v10HW::generate_joint_names()
{
  joint_names_.clear();
  for (size_t i = 1; i <= ARM_DOF; ++i) {
    std::string joint_name =
      "openarm_" + arm_prefix_ + "joint" + std::to_string(i);
    joint_names_.push_back(joint_name);
  }

  if (hand_) {
    std::string gripper_joint_name = "openarm_" + arm_prefix_ + "finger_joint1";
    joint_names_.push_back(gripper_joint_name);
    RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"), "Added gripper joint: %s",
                gripper_joint_name.c_str());
  } else {
    RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
                "Gripper joint NOT added because hand_=false");
  }

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
              "Generated %zu joint names for arm prefix '%s'",
              joint_names_.size(), arm_prefix_.c_str());
}

hardware_interface::CallbackReturn OpenArm_v10HW::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  if (!parse_config(info)) {
    return CallbackReturn::ERROR;
  }

  generate_joint_names();

  size_t expected_joints = ARM_DOF + (hand_ ? 1 : 0);
  if (joint_names_.size() != expected_joints) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArm_v10HW"),
                 "Generated %zu joint names, expected %zu",
                 joint_names_.size(), expected_joints);
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
              "Initializing OpenArm on %s with CAN-FD %s...",
              can_interface_.c_str(), can_fd_ ? "enabled" : "disabled");
  openarm_ =
    std::make_unique<openarm::can::socket::OpenArm>(can_interface_, can_fd_);

  openarm_->init_arm_motors(DEFAULT_MOTOR_TYPES, DEFAULT_SEND_CAN_IDS, DEFAULT_RECV_CAN_IDS);

  if (hand_) {
    RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"), "Initializing gripper...");
    openarm_->init_gripper_motor(
      DEFAULT_GRIPPER_MOTOR_TYPE,
      DEFAULT_GRIPPER_SEND_CAN_ID,
      DEFAULT_GRIPPER_RECV_CAN_ID);
  }

  const size_t total_joints = joint_names_.size();
  pos_commands_.resize(total_joints, 0.0);
  vel_commands_.resize(total_joints, 0.0);
  tau_commands_.resize(total_joints, 0.0);
  pos_states_.resize(total_joints, 0.0);
  vel_states_.resize(total_joints, 0.0);
  tau_states_.resize(total_joints, 0.0);

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
              "OpenArm V10 Simple HW initialized successfully");

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArm_v10HW::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  openarm_->refresh_all();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  openarm_->recv_all();

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
OpenArm_v10HW::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        joint_names_[i], hardware_interface::HW_IF_POSITION, &pos_states_[i]));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        joint_names_[i], hardware_interface::HW_IF_VELOCITY, &vel_states_[i]));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        joint_names_[i], hardware_interface::HW_IF_EFFORT, &tau_states_[i]));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
OpenArm_v10HW::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    command_interfaces.emplace_back(
      hardware_interface::CommandInterface(
        joint_names_[i], hardware_interface::HW_IF_POSITION, &pos_commands_[i]));
    command_interfaces.emplace_back(
      hardware_interface::CommandInterface(
        joint_names_[i], hardware_interface::HW_IF_VELOCITY, &vel_commands_[i]));
    command_interfaces.emplace_back(
      hardware_interface::CommandInterface(
        joint_names_[i], hardware_interface::HW_IF_EFFORT, &tau_commands_[i]));
  }

  return command_interfaces;
}

hardware_interface::CallbackReturn OpenArm_v10HW::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"), "Activating OpenArm V10...");
  openarm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
  openarm_->enable_all();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  openarm_->recv_all();

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"), "OpenArm V10 activated");
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArm_v10HW::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
              "Deactivating OpenArm V10...");

  openarm_->disable_all();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  openarm_->recv_all();

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"), "OpenArm V10 deactivated");
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type OpenArm_v10HW::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  openarm_->refresh_all();
  openarm_->recv_all(1000);

  const auto & arm_motors = openarm_->get_arm().get_motors();
  for (size_t i = 0; i < ARM_DOF && i < arm_motors.size(); ++i) {
    // 关键：电机空间 -> ROS joint 空间
    pos_states_[i] = joint_signs_[i] * arm_motors[i].get_position();
    vel_states_[i] = joint_signs_[i] * arm_motors[i].get_velocity();
    tau_states_[i] = joint_signs_[i] * arm_motors[i].get_torque();
  }

  static auto last_log = std::chrono::steady_clock::now();
  const auto now = std::chrono::steady_clock::now();
  if (now - last_log >= std::chrono::seconds(1)) {
    last_log = now;
    if (!arm_motors.empty()) {
      RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
                  "[can=%s prefix=%s] read joint0(state_pos=%f, motor_pos=%f, sign=%f)",
                  can_interface_.c_str(), arm_prefix_.c_str(),
                  pos_states_[0], arm_motors[0].get_position(), joint_signs_[0]);
    }
  }

  // gripper 原样保留
  if (hand_ && joint_names_.size() > ARM_DOF) {
    const auto & gripper_motors = openarm_->get_gripper().get_motors();
    if (!gripper_motors.empty()) {
      double motor_pos = gripper_motors[0].get_position();
      pos_states_[ARM_DOF] = motor_radians_to_joint(motor_pos);
      vel_states_[ARM_DOF] = 0;
      tau_states_[ARM_DOF] = 0;
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type OpenArm_v10HW::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  std::vector<openarm::damiao_motor::MITParam> arm_params;
  arm_params.reserve(ARM_DOF);

  for (size_t i = 0; i < ARM_DOF; ++i) {
    // 先在 ROS joint 空间限幅
    const double clamped_pos =
      std::clamp(pos_commands_[i], joint_lower_limits_[i], joint_upper_limits_[i]);

    // 再映射到电机空间
    const double motor_pos_cmd = joint_signs_[i] * clamped_pos;
    const double motor_vel_cmd = joint_signs_[i] * vel_commands_[i];
    const double motor_tau_cmd = joint_signs_[i] * tau_commands_[i];

    arm_params.push_back({
      DEFAULT_KP[i],
      DEFAULT_KD[i],
      motor_pos_cmd,
      motor_vel_cmd,
      motor_tau_cmd
    });
  }

  openarm_->get_arm().mit_control_all(arm_params);

  // gripper 原样保留
  if (hand_ && joint_names_.size() > ARM_DOF) {
    double motor_command = joint_to_motor_radians(pos_commands_[ARM_DOF]);
    openarm_->get_gripper().mit_control_all(
      {{GRIPPER_DEFAULT_KP, GRIPPER_DEFAULT_KD, motor_command, 0, 0}});
  }

  openarm_->recv_all(1000);
  return hardware_interface::return_type::OK;
}

// Gripper mapping helper functions
double OpenArm_v10HW::joint_to_motor_radians(double joint_value)
{
  return (joint_value / GRIPPER_JOINT_0_POSITION) * GRIPPER_MOTOR_1_RADIANS;
}

double OpenArm_v10HW::motor_radians_to_joint(double motor_radians)
{
  return GRIPPER_JOINT_0_POSITION * (motor_radians / GRIPPER_MOTOR_1_RADIANS);
}

}  // namespace openarm_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(openarm_hardware::OpenArm_v10HW,
                       hardware_interface::SystemInterface)