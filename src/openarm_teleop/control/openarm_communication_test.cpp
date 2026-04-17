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

#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iostream>
#include <map>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>

namespace
{

using OpenArm = openarm::can::socket::OpenArm;
using ArmComponent = openarm::can::socket::ArmComponent;
using MITParam = openarm::damiao_motor::MITParam;
using MotorType = openarm::damiao_motor::MotorType;
using CallbackMode = openarm::damiao_motor::CallbackMode;

constexpr double kDeg2Rad = M_PI / 180.0;
constexpr int kArmJointCount = 7;

enum JointID
{
    J1 = 0,
    J2 = 1,
    J3 = 2,
    J4 = 3,
    J5 = 4,
    J6 = 5,
    J7 = 6
};

// 右臂机械限位（沿用你原来文件里的定义）
const std::map<int, std::pair<double, double>> kMechLim = {
    {0, {-80.0 * kDeg2Rad, 200.0 * kDeg2Rad}},  // J1
    {1, {-100.0 * kDeg2Rad, 100.0 * kDeg2Rad}}, // J2
    {2, {-90.0 * kDeg2Rad, 90.0 * kDeg2Rad}},   // J3
    {3, {0.0, 140.0 * kDeg2Rad}},               // J4
    {4, {-90.0 * kDeg2Rad, 90.0 * kDeg2Rad}},   // J5
    {5, {-45.0 * kDeg2Rad, 45.0 * kDeg2Rad}},   // J6
    {6, {-90.0 * kDeg2Rad, 90.0 * kDeg2Rad}}    // J7
};

void recv_and_sleep(OpenArm &oa_sys, int sleep_ms)
{
    oa_sys.recv_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
}

void print_joint_state(ArmComponent &arm, int joint_id, const std::string &tag = "")
{
    auto motors = arm.get_motors();
    if (joint_id < 0 || joint_id >= static_cast<int>(motors.size()))
    {
        std::cout << "[WARN] print_joint_state: invalid joint_id = " << joint_id << std::endl;
        return;
    }

    const auto &m = motors[joint_id];
    std::cout << "[STATE] " << tag
              << " J" << (joint_id + 1)
              << " q=" << m.get_position()
              << " dq=" << m.get_velocity()
              << " tau=" << m.get_torque()
              << std::endl;
}

std::pair<double, double> get_hit_thresholds(int joint_id)
{
    // 沿用你原先逻辑：J1 更严格，其余标准
    if (joint_id == 0)
    {
        return {0.0125, 5.0};
    }
    return {0.1, 2.0};
}

void interpolate_arm(OpenArm &oa_sys,
                     ArmComponent &arm,
                     int joint_id,
                     double delta_rad,
                     double kp = 52.0,
                     double kd = 1.5,
                     double torque_assist = 0.0,
                     double interp_time = 2.0,
                     int n_steps = 500)
{
    if (joint_id < 0 || joint_id >= kArmJointCount)
    {
        throw std::runtime_error("interpolate_arm: invalid joint id");
    }

    auto motors = arm.get_motors();
    if (joint_id >= static_cast<int>(motors.size()))
    {
        throw std::runtime_error("interpolate_arm: motor vector size mismatch");
    }

    const double q0 = motors[joint_id].get_position();
    const double q1 = q0 + delta_rad;
    const double dt = interp_time / static_cast<double>(n_steps);
    const double tau = (delta_rad >= 0.0 ? 1.0 : -1.0) * std::abs(torque_assist);

    std::cout << "[INFO] interpolate_arm: J" << (joint_id + 1)
              << " from " << q0 << " to " << q1
              << " rad, kp=" << kp << ", kd=" << kd
              << ", tau_assist=" << tau
              << ", time=" << interp_time << " s"
              << std::endl;

    for (int i = 0; i <= n_steps; ++i)
    {
        const double alpha = static_cast<double>(i) / static_cast<double>(n_steps);
        const double q = q0 + (q1 - q0) * alpha;

        arm.mit_control_one(joint_id, MITParam{kp, kd, q, 0.0, tau});
        oa_sys.recv_all();
        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(dt * 1000.0)));
    }

    recv_and_sleep(oa_sys, 50);
    print_joint_state(arm, joint_id, "after interpolate");
}

double bump_arm_to_limit(OpenArm &oa_sys,
                         ArmComponent &arm,
                         int joint_id,
                         double step_deg = 0.2,
                         double kp = 45.0,
                         double kd = 1.2,
                         double torque_bias = 0.0,
                         int max_iters = 4000)
{
    if (joint_id < 0 || joint_id >= kArmJointCount)
    {
        throw std::runtime_error("bump_arm_to_limit: invalid joint id");
    }

    auto motors = arm.get_motors();
    if (joint_id >= static_cast<int>(motors.size()))
    {
        throw std::runtime_error("bump_arm_to_limit: motor vector size mismatch");
    }

    const double step_rad = step_deg * kDeg2Rad;
    const double tau_cmd = (step_deg >= 0.0 ? 1.0 : -1.0) * std::abs(torque_bias);

    recv_and_sleep(oa_sys, 20);
    motors = arm.get_motors();

    const double q_start = motors[joint_id].get_position();
    double q_target = q_start;

    const auto [dq_th, tau_th] = get_hit_thresholds(joint_id);

    std::cout << "[INFO] bump_arm_to_limit: J" << (joint_id + 1)
              << " start_q=" << q_start
              << " step_deg=" << step_deg
              << " kp=" << kp
              << " kd=" << kd
              << " torque_bias=" << torque_bias
              << std::endl;

    for (int iter = 0; iter < max_iters; ++iter)
    {
        q_target += step_rad;
        arm.mit_control_one(joint_id, MITParam{kp, kd, q_target, 0.0, tau_cmd});
        oa_sys.recv_all();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

        motors = arm.get_motors();
        const auto &m = motors[joint_id];

        if (iter % 20 == 0)
        {
            std::cout << "[TRACE] J" << (joint_id + 1)
                      << " iter=" << iter
                      << " q=" << m.get_position()
                      << " dq=" << m.get_velocity()
                      << " tau=" << m.get_torque()
                      << " q_target=" << q_target
                      << std::endl;
        }

        if (std::abs(m.get_velocity()) < dq_th && std::abs(m.get_torque()) > tau_th)
        {
            const double delta_rad = m.get_position() - q_start;
            const double delta_deg = delta_rad / kDeg2Rad;
            std::cout << "[INFO] mechanical stop: J" << (joint_id + 1)
                      << " delta=" << delta_rad << " rad / "
                      << delta_deg << " deg"
                      << ", q=" << m.get_position()
                      << ", dq=" << m.get_velocity()
                      << ", tau=" << m.get_torque()
                      << std::endl;
            return delta_rad;
        }
    }

    throw std::runtime_error("bump_arm_to_limit: max iterations reached before hit detection");
}

void run_right_arm_sequence(OpenArm &oa_sys)
{
    auto &arm = oa_sys.get_arm();

    std::cout << "\n=== Starting Right Arm Zero Calibration (ARM ONLY) ===" << std::endl;

    // J4 先碰限位
    [[maybe_unused]] double d_j4 = bump_arm_to_limit(oa_sys, arm, J4, -0.2);
    recv_and_sleep(oa_sys, 500);

    // 给 J2 微抬，便于 J3 动作
    interpolate_arm(oa_sys, arm, J2, 5.0 * kDeg2Rad, 52.0, 1.5, 0.0, 0.4);
    recv_and_sleep(oa_sys, 500);

    // J3 碰限位
    [[maybe_unused]] double d_j3 = bump_arm_to_limit(oa_sys, arm, J3);
    recv_and_sleep(oa_sys, 500);

    // J3 回摆
    interpolate_arm(oa_sys, arm, J3, -kMechLim.at(J3).second, 52.0, 1.5, 0.0, 1.0);
    recv_and_sleep(oa_sys, 500);

    // J2 恢复
    interpolate_arm(oa_sys, arm, J2, -5.0 * kDeg2Rad, 52.0, 1.5, 0.0, 0.4);
    recv_and_sleep(oa_sys, 500);

    // J4 抬到 90 deg
    interpolate_arm(oa_sys, arm, J4, M_PI / 2.0);
    recv_and_sleep(oa_sys, 500);

    // J5 碰限位并回摆
    [[maybe_unused]] double d_j5 = bump_arm_to_limit(oa_sys, arm, J5);
    recv_and_sleep(oa_sys, 500);
    interpolate_arm(oa_sys, arm, J5, -kMechLim.at(J5).second);
    recv_and_sleep(oa_sys, 500);

    // J6 碰限位并回摆
    [[maybe_unused]] double d_j6 = bump_arm_to_limit(oa_sys, arm, J6);
    recv_and_sleep(oa_sys, 500);
    interpolate_arm(oa_sys, arm, J6, -kMechLim.at(J6).second);
    recv_and_sleep(oa_sys, 500);

    // J7 碰限位并回摆
    [[maybe_unused]] double d_j7 = bump_arm_to_limit(oa_sys, arm, J7);
    recv_and_sleep(oa_sys, 500);
    interpolate_arm(oa_sys, arm, J7, -kMechLim.at(J7).second);
    recv_and_sleep(oa_sys, 500);

    // J2 反向碰限位，再抬一点
    [[maybe_unused]] double d_j2 = bump_arm_to_limit(oa_sys, arm, J2, -0.2);
    recv_and_sleep(oa_sys, 500);
    interpolate_arm(oa_sys, arm, J2, 10.0 * kDeg2Rad, 180.0, 2.0, 0.0, 0.9);
    recv_and_sleep(oa_sys, 500);

    // J1 反向碰限位，再抬到 80 deg
    [[maybe_unused]] double d_j1 = bump_arm_to_limit(oa_sys, arm, J1, -0.2, 180.0, 2.1);
    recv_and_sleep(oa_sys, 500);
    interpolate_arm(oa_sys, arm, J1, 80.0 * kDeg2Rad);
    recv_and_sleep(oa_sys, 500);

    // J4 放回
    interpolate_arm(oa_sys, arm, J4, -M_PI / 2.0);
    recv_and_sleep(oa_sys, 2500);

    std::cout << "[INFO] Right arm calibration sequence complete." << std::endl;
}

} // namespace

int main(int argc, char **argv)
{
    try
    {
        std::cout << "=== OpenArm Zero Position Calibration (Right Arm, ARM ONLY) ===" << std::endl;

        std::string can_interface = "can0";
        if (argc > 1)
        {
            can_interface = argv[1];
        }

        std::cout << "[INFO] Using CAN interface: " << can_interface << std::endl;
        std::cout << "[INFO] Initializing OpenArm CAN..." << std::endl;

        OpenArm openarm(can_interface, false);

        const std::vector<MotorType> motor_types = {
            MotorType::DM8009, MotorType::DM8009,
            MotorType::DM4340, MotorType::DM4340,
            MotorType::DM4310, MotorType::DM4310,
            MotorType::DM4310};

        const std::vector<uint32_t> send_can_ids = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
        const std::vector<uint32_t> recv_can_ids = {0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17};

        std::cout << "[INFO] Initializing arm motors..." << std::endl;
        openarm.init_arm_motors(motor_types, send_can_ids, recv_can_ids);

        // 只做 arm，不初始化 gripper
        openarm.set_callback_mode_all(CallbackMode::STATE);

        std::cout << "[INFO] Enabling all arm motors..." << std::endl;
        openarm.enable_all();
        recv_and_sleep(openarm, 100);
        recv_and_sleep(openarm, 100);

        auto &arm = openarm.get_arm();
        for (int i = 0; i < kArmJointCount; ++i)
        {
            print_joint_state(arm, i, "initial");
        }

        try
        {
            run_right_arm_sequence(openarm);

            std::cout << "[INFO] Disabling motors..." << std::endl;
            openarm.disable_all();
            recv_and_sleep(openarm, 100);

            std::cout << "[INFO] Writing zero position to all arm motors..." << std::endl;
            openarm.set_zero_all();
            recv_and_sleep(openarm, 100);

            std::cout << "[INFO] Zero position written successfully." << std::endl;
        }
        catch (const std::exception &e)
        {
            std::cerr << "[ERROR] During calibration: " << e.what() << std::endl;
            openarm.disable_all();
            recv_and_sleep(openarm, 50);
            throw;
        }
    }
    catch (const std::exception &e)
    {
        std::cerr << "[ERROR] " << e.what() << std::endl;
        return -1;
    }

    std::cout << "[INFO] Calibration completed successfully." << std::endl;
    return 0;
}