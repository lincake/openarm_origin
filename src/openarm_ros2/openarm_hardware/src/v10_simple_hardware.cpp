// src/v10_simple_hardware.cpp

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
#include <sstream>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace openarm_hardware
{

OpenArm_v10HW::OpenArm_v10HW() = default;

bool OpenArm_v10HW::parse_config(const hardware_interface::HardwareInfo & info)
{
  auto it = info.hardware_parameters.find("can_interface");
  can_interface_ = (it != info.hardware_parameters.end()) ? it->second : "can0";

  it = info.hardware_parameters.find("arm_prefix");
  arm_prefix_ = (it != info.hardware_parameters.end()) ? it->second : "";

  it = info.hardware_parameters.find("hand");
  if (it == info.hardware_parameters.end()) {
    hand_ = true;
  } else {
    std::string value = it->second;
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    hand_ = (value == "true" || value == "1" || value == "yes");
  }

  it = info.hardware_parameters.find("can_fd");
  if (it == info.hardware_parameters.end()) {
    can_fd_ = false;
  } else {
    std::string value = it->second;
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    can_fd_ = (value == "true" || value == "1" || value == "yes");
  }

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

  if (arm_prefix_ == "right_") {
    teach_mode_topic_ = "/openarm/right_teach_mode";
  } else if (arm_prefix_ == "left_") {
    teach_mode_topic_ = "/openarm/left_teach_mode";
  } else {
    teach_mode_topic_ = "/openarm/teach_mode";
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

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
              "[%s] teach_mode topic=%s default=%s",
              arm_prefix_.c_str(),
              teach_mode_topic_.c_str(),
              teach_mode_ ? "true" : "false");

  return true;
}

void OpenArm_v10HW::generate_joint_names()
{
  joint_names_.clear();

  for (size_t i = 1; i <= ARM_DOF; ++i) {
    joint_names_.push_back(
      "openarm_" + arm_prefix_ + "joint" + std::to_string(i));
  }

  if (hand_) {
    const std::string gripper_joint_name =
      "openarm_" + arm_prefix_ + "finger_joint1";
    joint_names_.push_back(gripper_joint_name);
    RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
                "Added gripper joint: %s",
                gripper_joint_name.c_str());
  } else {
    RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
                "Gripper joint NOT added because hand_=false");
  }

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
              "Generated %zu joint names for arm prefix '%s'",
              joint_names_.size(), arm_prefix_.c_str());
}

void OpenArm_v10HW::copy_states_to_commands()
{
  const size_t total_joints = joint_names_.size();
  for (size_t i = 0; i < total_joints; ++i) {
    pos_commands_[i] = pos_states_[i];
    vel_commands_[i] = 0.0;
    tau_commands_[i] = 0.0;
  }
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

  const size_t expected_joints = ARM_DOF + (hand_ ? 1 : 0);
  if (joint_names_.size() != expected_joints) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArm_v10HW"),
                 "Generated %zu joint names, expected %zu",
                 joint_names_.size(), expected_joints);
    return CallbackReturn::ERROR;
  }

  try {
    const std::string node_name =
      "openarm_" +
      (arm_prefix_.empty() ? std::string("unknown") : arm_prefix_) +
      "teach_mode_node";

    teach_mode_node_ = std::make_shared<rclcpp::Node>(node_name);

    teach_mode_sub_ = teach_mode_node_->create_subscription<std_msgs::msg::Bool>(
      teach_mode_topic_,
      rclcpp::QoS(10),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        const bool old = teach_mode_;
        teach_mode_ = msg->data;
        if (old != teach_mode_) {
          RCLCPP_WARN(
            rclcpp::get_logger("OpenArm_v10HW"),
            "[%s] teach_mode changed: %s -> %s",
            arm_prefix_.c_str(),
            old ? "true" : "false",
            teach_mode_ ? "true" : "false");
        }
      });

    teach_mode_executor_ =
      std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    teach_mode_executor_->add_node(teach_mode_node_);

    RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
                "[%s] teach mode subscriber ready: %s",
                arm_prefix_.c_str(),
                teach_mode_topic_.c_str());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArm_v10HW"),
                 "Failed to create teach_mode subscriber: %s",
                 e.what());
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
              "Initializing OpenArm on %s with CAN-FD %s...",
              can_interface_.c_str(), can_fd_ ? "enabled" : "disabled");

  try {
    openarm_ =
      std::make_unique<openarm::can::socket::OpenArm>(can_interface_, can_fd_);

    openarm_->init_arm_motors(
      DEFAULT_MOTOR_TYPES, DEFAULT_SEND_CAN_IDS, DEFAULT_RECV_CAN_IDS);

    if (hand_) {
      RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"), "Initializing gripper...");
      openarm_->init_gripper_motor(
        DEFAULT_GRIPPER_MOTOR_TYPE,
        DEFAULT_GRIPPER_SEND_CAN_ID,
        DEFAULT_GRIPPER_RECV_CAN_ID);
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArm_v10HW"),
                 "OpenArm initialization failed: %s", e.what());
    return CallbackReturn::ERROR;
  }

  const size_t total_joints = joint_names_.size();
  pos_commands_.assign(total_joints, 0.0);
  vel_commands_.assign(total_joints, 0.0);
  tau_commands_.assign(total_joints, 0.0);
  pos_states_.assign(total_joints, 0.0);
  vel_states_.assign(total_joints, 0.0);
  tau_states_.assign(total_joints, 0.0);

  first_read_done_ = false;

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
  state_interfaces.reserve(joint_names_.size() * 3);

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
  command_interfaces.reserve(joint_names_.size() * 3);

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
  try {
    RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
                "Activating OpenArm V10 on %s...",
                can_interface_.c_str());

    openarm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::IGNORE);

    openarm_->enable_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    openarm_->recv_all(2000);

    openarm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    openarm_->refresh_all();
    openarm_->recv_all(2000);

    const auto & arm_motors = openarm_->get_arm().get_motors();
    for (size_t i = 0; i < ARM_DOF && i < arm_motors.size(); ++i) {
      pos_states_[i] = joint_signs_[i] * arm_motors[i].get_position();
      vel_states_[i] = joint_signs_[i] * arm_motors[i].get_velocity();
      tau_states_[i] = joint_signs_[i] * arm_motors[i].get_torque();
    }

    if (hand_ && joint_names_.size() > ARM_DOF) {
      const auto & gripper_motors = openarm_->get_gripper().get_motors();
      if (!gripper_motors.empty()) {
        const double motor_pos = gripper_motors[0].get_position();
        pos_states_[ARM_DOF] = motor_radians_to_joint(motor_pos);
        vel_states_[ARM_DOF] = 0.0;
        tau_states_[ARM_DOF] = 0.0;
      }
    }

    copy_states_to_commands();
    first_read_done_ = true;

    RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
                "OpenArm V10 activated. Commands synchronized from measured state.");

  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArm_v10HW"),
                 "on_activate failed: %s", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArm_v10HW::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  try {
    RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
                "Deactivating OpenArm V10...");

    openarm_->disable_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    openarm_->recv_all(1000);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArm_v10HW"),
                 "on_deactivate failed: %s", e.what());
    return CallbackReturn::ERROR;
  }

  first_read_done_ = false;

  RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"),
              "OpenArm V10 deactivated");
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type OpenArm_v10HW::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  try {
    if (teach_mode_executor_) {
      teach_mode_executor_->spin_some();
    }

    openarm_->refresh_all();
    openarm_->recv_all(1000);

    const auto & arm_motors = openarm_->get_arm().get_motors();
    for (size_t i = 0; i < ARM_DOF && i < arm_motors.size(); ++i) {
      pos_states_[i] = joint_signs_[i] * arm_motors[i].get_position();
      vel_states_[i] = joint_signs_[i] * arm_motors[i].get_velocity();
      tau_states_[i] = joint_signs_[i] * arm_motors[i].get_torque();
    }

    if (hand_ && joint_names_.size() > ARM_DOF) {
      const auto & gripper_motors = openarm_->get_gripper().get_motors();
      if (!gripper_motors.empty()) {
        const double motor_pos = gripper_motors[0].get_position();
        pos_states_[ARM_DOF] = motor_radians_to_joint(motor_pos);
        vel_states_[ARM_DOF] = 0.0;
        tau_states_[ARM_DOF] = 0.0;
      }
    }

    static auto last_log = std::chrono::steady_clock::now();
    const auto now = std::chrono::steady_clock::now();
    if (now - last_log >= std::chrono::seconds(1)) {
      last_log = now;

      std::stringstream ss;
      ss << "[READ can=" << can_interface_
         << " prefix=" << arm_prefix_
         << " mode=" << (teach_mode_ ? "TEACH" : "NORMAL") << "] ";

      for (size_t i = 0; i < ARM_DOF; ++i) {
        ss << "J" << (i + 1) << "=" << pos_states_[i];
        if (i + 1 < ARM_DOF) {
          ss << " | ";
        }
      }

      if (hand_ && joint_names_.size() > ARM_DOF) {
        ss << " | Grip=" << pos_states_[ARM_DOF];
      }

      RCLCPP_INFO(rclcpp::get_logger("OpenArm_v10HW"), "%s", ss.str().c_str());
    }

  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArm_v10HW"),
                 "read() failed: %s", e.what());
    return hardware_interface::return_type::ERROR;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type OpenArm_v10HW::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  try {
    if (!first_read_done_) {
      return hardware_interface::return_type::OK;
    }

    std::vector<openarm::damiao_motor::MITParam> arm_params;
    arm_params.reserve(ARM_DOF);

    static auto last_limit_log = std::chrono::steady_clock::now();

    for (size_t i = 0; i < ARM_DOF; ++i) {
      double kp = 0.0;
      double kd = 0.0;
      double q_cmd_ros = 0.0;
      double dq_cmd_ros = 0.0;
      double tau_cmd_ros = 0.0;

      if (teach_mode_) {
        q_cmd_ros = std::clamp(
          pos_states_[i], joint_lower_limits_[i], joint_upper_limits_[i]);
        dq_cmd_ros = 0.0;
        tau_cmd_ros = 0.0;
        kp = TEACH_KP[i];
        kd = TEACH_KD[i];
      } else {
        const double raw_cmd = pos_commands_[i];
        const double clamped_cmd = std::clamp(
          raw_cmd, joint_lower_limits_[i], joint_upper_limits_[i]);

        if (raw_cmd != clamped_cmd) {
          const auto now2 = std::chrono::steady_clock::now();
          if (now2 - last_limit_log >= std::chrono::milliseconds(500)) {
            last_limit_log = now2;
            RCLCPP_WARN(
              rclcpp::get_logger("OpenArm_v10HW"),
              "[LIMIT can=%s prefix=%s] J%zu cmd %.6f -> %.6f (range [%.6f, %.6f])",
              can_interface_.c_str(), arm_prefix_.c_str(),
              i + 1, raw_cmd, clamped_cmd,
              joint_lower_limits_[i], joint_upper_limits_[i]);
          }
        }

        q_cmd_ros = clamped_cmd;
        dq_cmd_ros = vel_commands_[i];
        tau_cmd_ros = tau_commands_[i];
        kp = DEFAULT_KP[i];
        kd = DEFAULT_KD[i];
      }

      const double motor_pos_cmd = joint_signs_[i] * q_cmd_ros;
      const double motor_vel_cmd = joint_signs_[i] * dq_cmd_ros;
      const double motor_tau_cmd = joint_signs_[i] * tau_cmd_ros;

      arm_params.push_back(openarm::damiao_motor::MITParam{
        kp,
        kd,
        motor_pos_cmd,
        motor_vel_cmd,
        motor_tau_cmd
      });
    }

    openarm_->get_arm().mit_control_all(arm_params);

    if (hand_ && joint_names_.size() > ARM_DOF) {
      if (teach_mode_) {
        // Teach mode gripper:
        // default = release holding (kp=0, kd=0)
        // if you want soft hold instead, set GRIPPER_TEACH_RELEASE=false
        const double gripper_joint_now = pos_states_[ARM_DOF];
        const double motor_now = joint_to_motor_radians(gripper_joint_now);

        const double kp = GRIPPER_TEACH_RELEASE ? 0.0 : GRIPPER_TEACH_KP;
        const double kd = GRIPPER_TEACH_RELEASE ? 0.0 : GRIPPER_TEACH_KD;

        openarm_->get_gripper().mit_control_all(
          {{kp, kd, motor_now, 0.0, 0.0}});
      } else {
        const double motor_command =
          joint_to_motor_radians(pos_commands_[ARM_DOF]);
        openarm_->get_gripper().mit_control_all(
          {{GRIPPER_DEFAULT_KP, GRIPPER_DEFAULT_KD, motor_command, 0.0, 0.0}});
      }
    }

    static auto last_cmd_log = std::chrono::steady_clock::now();
    const auto now = std::chrono::steady_clock::now();
    if (now - last_cmd_log >= std::chrono::seconds(1)) {
      last_cmd_log = now;

      const char * grip_mode =
        !hand_ ? "OFF" :
        (teach_mode_ ? (GRIPPER_TEACH_RELEASE ? "FREE" : "SOFT") : "NORMAL");

      RCLCPP_INFO(
        rclcpp::get_logger("OpenArm_v10HW"),
        "[WRITE can=%s prefix=%s arm_mode=%s grip_mode=%s] "
        "J1=%.6f J2=%.6f J3=%.6f J4=%.6f J5=%.6f J6=%.6f J7=%.6f Grip=%.6f",
        can_interface_.c_str(),
        arm_prefix_.c_str(),
        teach_mode_ ? "TEACH" : "NORMAL",
        grip_mode,
        teach_mode_
          ? std::clamp(pos_states_[0], joint_lower_limits_[0], joint_upper_limits_[0])
          : std::clamp(pos_commands_[0], joint_lower_limits_[0], joint_upper_limits_[0]),
        teach_mode_
          ? std::clamp(pos_states_[1], joint_lower_limits_[1], joint_upper_limits_[1])
          : std::clamp(pos_commands_[1], joint_lower_limits_[1], joint_upper_limits_[1]),
        teach_mode_
          ? std::clamp(pos_states_[2], joint_lower_limits_[2], joint_upper_limits_[2])
          : std::clamp(pos_commands_[2], joint_lower_limits_[2], joint_upper_limits_[2]),
        teach_mode_
          ? std::clamp(pos_states_[3], joint_lower_limits_[3], joint_upper_limits_[3])
          : std::clamp(pos_commands_[3], joint_lower_limits_[3], joint_upper_limits_[3]),
        teach_mode_
          ? std::clamp(pos_states_[4], joint_lower_limits_[4], joint_upper_limits_[4])
          : std::clamp(pos_commands_[4], joint_lower_limits_[4], joint_upper_limits_[4]),
        teach_mode_
          ? std::clamp(pos_states_[5], joint_lower_limits_[5], joint_upper_limits_[5])
          : std::clamp(pos_commands_[5], joint_lower_limits_[5], joint_upper_limits_[5]),
        teach_mode_
          ? std::clamp(pos_states_[6], joint_lower_limits_[6], joint_upper_limits_[6])
          : std::clamp(pos_commands_[6], joint_lower_limits_[6], joint_upper_limits_[6]),
        (hand_ && joint_names_.size() > ARM_DOF)
          ? (teach_mode_ ? pos_states_[ARM_DOF] : pos_commands_[ARM_DOF])
          : 0.0);
    }

    openarm_->recv_all(1000);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArm_v10HW"),
                 "write() failed: %s", e.what());
    return hardware_interface::return_type::ERROR;
  }

  return hardware_interface::return_type::OK;
}

double OpenArm_v10HW::joint_to_motor_radians(double joint_value)
{
  return (joint_value / GRIPPER_JOINT_0_POSITION) * GRIPPER_MOTOR_1_RADIANS;
}

double OpenArm_v10HW::motor_radians_to_joint(double motor_radians)
{
  return GRIPPER_JOINT_0_POSITION * (motor_radians / GRIPPER_MOTOR_1_RADIANS);
}

}  // namespace openarm_hardware

PLUGINLIB_EXPORT_CLASS(openarm_hardware::OpenArm_v10HW,
                       hardware_interface::SystemInterface)