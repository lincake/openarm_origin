// include/openarm_hardware/v10_simple_hardware.hpp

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

#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "openarm_hardware/visibility_control.h"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/bool.hpp"

namespace openarm_hardware {

class OpenArm_v10HW : public hardware_interface::SystemInterface {
 public:
  OpenArm_v10HW();

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareInfo& info) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces()
      override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces()
      override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type read(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type write(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

 private:
  static constexpr size_t ARM_DOF = 7;
  static constexpr bool ENABLE_GRIPPER = true;

  // Default motor configuration for V10
  const std::vector<openarm::damiao_motor::MotorType> DEFAULT_MOTOR_TYPES = {
      openarm::damiao_motor::MotorType::DM8009,  // Joint 1
      openarm::damiao_motor::MotorType::DM8009,  // Joint 2
      openarm::damiao_motor::MotorType::DM4340,  // Joint 3
      openarm::damiao_motor::MotorType::DM4340,  // Joint 4
      openarm::damiao_motor::MotorType::DM4310,  // Joint 5
      openarm::damiao_motor::MotorType::DM4310,  // Joint 6
      openarm::damiao_motor::MotorType::DM4310   // Joint 7
  };

  const std::vector<uint32_t> DEFAULT_SEND_CAN_IDS = {
      0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
  const std::vector<uint32_t> DEFAULT_RECV_CAN_IDS = {
      0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17};

  const openarm::damiao_motor::MotorType DEFAULT_GRIPPER_MOTOR_TYPE =
      openarm::damiao_motor::MotorType::DM4310;
  const uint32_t DEFAULT_GRIPPER_SEND_CAN_ID = 0x08;
  const uint32_t DEFAULT_GRIPPER_RECV_CAN_ID = 0x18;

//   Normal gains
//   const std::array<double, ARM_DOF> DEFAULT_KP = {
//       {20.0, 20.0, 20.0, 20.0, 10.0, 5.0, 5.0}};
//   const std::array<double, ARM_DOF> DEFAULT_KD = {
//       {0.5, 0.5, 0.5, 0.5, 0.2, 0.2, 0.2}};

  const std::array<double, ARM_DOF> DEFAULT_KP = {
      {130.0, 130.0, 240.0, 240.0, 24.0, 31.0, 25.0}};
  const std::array<double, ARM_DOF> DEFAULT_KD = {
      {0.8, 0.8, 3.0, 3.0, 0.2, 0.2, 0.2}};

  // Teach gains for arm
  const std::array<double, ARM_DOF> TEACH_KP = {
      {1.0, 1.0, 1.0, 1.0, 0.1, 0.1, 0.1}};
  const std::array<double, ARM_DOF> TEACH_KD = {
      {0.1, 0.1, 0.1, 0.1, 0.05, 0.05, 0.05}};

  // Gripper mapping constants
  const double GRIPPER_JOINT_0_POSITION = 0.044;
  const double GRIPPER_JOINT_1_POSITION = 0.0;
  const double GRIPPER_MOTOR_0_RADIANS = 0.0;
  const double GRIPPER_MOTOR_1_RADIANS = -1.0472;

  // Gripper normal gains
  const double GRIPPER_DEFAULT_KP = 16.0;
  const double GRIPPER_DEFAULT_KD = 0.2;

  // Teach mode gripper behavior:
  // true  -> release holding (kp=0, kd=0)
  // false -> soft hold (use GRIPPER_TEACH_KP/KD)
  const bool GRIPPER_TEACH_RELEASE = true;
  const double GRIPPER_TEACH_KP = 0.8;
  const double GRIPPER_TEACH_KD = 0.02;

  // arm joints direction: motor <-> ros joint mapping
  std::array<double, ARM_DOF> joint_signs_{
      {+1.0, +1.0, +1.0, +1.0, +1.0, +1.0, +1.0}};

  // arm joint safety limits (rad) in ROS joint space
  std::array<double, ARM_DOF> joint_lower_limits_{
      {-1.3, 0.0, -1.5, 0.0, -1.5, -0.7, -1.5}};
  std::array<double, ARM_DOF> joint_upper_limits_{
      {3.4, 1.7, 1.5, 2.4, 1.5, 0.7, 1.5}};

  // Configuration
  std::string can_interface_;
  std::string arm_prefix_;
  bool hand_{ENABLE_GRIPPER};
  bool can_fd_{false};

  // Teach mode
  bool teach_mode_{false};
  bool first_read_done_{false};
  std::string teach_mode_topic_;

  rclcpp::Node::SharedPtr teach_mode_node_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr teach_mode_sub_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor>
      teach_mode_executor_;

  // OpenArm instance
  std::unique_ptr<openarm::can::socket::OpenArm> openarm_;

  // Generated joint names for this arm instance
  std::vector<std::string> joint_names_;

  // ROS2 control state and command vectors
  std::vector<double> pos_commands_;
  std::vector<double> vel_commands_;
  std::vector<double> tau_commands_;
  std::vector<double> pos_states_;
  std::vector<double> vel_states_;
  std::vector<double> tau_states_;

  bool parse_config(const hardware_interface::HardwareInfo& info);
  void generate_joint_names();
  void copy_states_to_commands();

  // Gripper mapping functions
  double joint_to_motor_radians(double joint_value);
  double motor_radians_to_joint(double motor_radians);
};

}  // namespace openarm_hardware