#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <thread>

int main() {
    try {
        std::cout << "=== OpenArm CAN Fixed Demo ===" << std::endl;
        std::cout << "This example demonstrates the OpenArm API functionality with fixes" << std::endl;

        // Initialize OpenArm with CAN interface and enable CAN-FD
        std::cout << "Initializing OpenArm CAN..." << std::endl;
        openarm::can::socket::OpenArm openarm("can0", true);  // Use CAN-FD on can0 interface

        // Initialize arm motors
        std::vector<openarm::damiao_motor::MotorType> motor_types = {
            openarm::damiao_motor::MotorType::DM8009,
            openarm::damiao_motor::MotorType::DM8009,
            openarm::damiao_motor::MotorType::DM4340,
            openarm::damiao_motor::MotorType::DM4340,
            openarm::damiao_motor::MotorType::DM4310,
            openarm::damiao_motor::MotorType::DM4310,
            openarm::damiao_motor::MotorType::DM4310
        };
        std::vector<uint32_t> send_can_ids = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
        std::vector<uint32_t> recv_can_ids = {0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17};
        
        std::cout << "Initializing arm motors..." << std::endl;
        openarm.init_arm_motors(motor_types, send_can_ids, recv_can_ids);

        // Initialize gripper
        std::cout << "Initializing gripper..." << std::endl;
        openarm.init_gripper_motor(openarm::damiao_motor::MotorType::DM4310, 0x08, 0x18);

        // Verify motor initialization
        std::cout << "\n=== Verifying Motor Initialization ===" << std::endl;
        const auto& arm_motors = openarm.get_arm().get_motors();
        const auto& gripper_motors = openarm.get_gripper().get_motors();
        
        std::cout << "Arm motors count: " << arm_motors.size() << std::endl;
        std::cout << "Gripper motors count: " << gripper_motors.size() << std::endl;
        
        for (size_t i = 0; i < arm_motors.size(); i++) {
            const auto& motor = arm_motors[i];
            std::cout << "Arm Motor " << (i+1) << ": Send=0x" << std::hex << motor.get_send_can_id() 
                      << " Recv=0x" << motor.get_recv_can_id() << std::dec << std::endl;
        }
        
        for (size_t i = 0; i < gripper_motors.size(); i++) {
            const auto& motor = gripper_motors[i];
            std::cout << "Gripper Motor " << (i+1) << ": Send=0x" << std::hex << motor.get_send_can_id() 
                      << " Recv=0x" << motor.get_recv_can_id() << std::dec << std::endl;
        }

        // Set callback mode to ignore and enable all motors
        std::cout << "\n=== Enabling Motors ===" << std::endl;
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::IGNORE);
        openarm.enable_all();
        
        // Allow time for the motors to respond for slow operations like enabling
        std::cout << "Waiting for motor enable responses..." << std::endl;
        openarm.recv_all(2000);

        // Set device mode to param and query motor id
        std::cout << "\n=== Querying Motor Recv IDs ===" << std::endl;
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::PARAM);
        
        // Query MST_ID parameter from all motors multiple times
        for (int attempt = 1; attempt <= 3; attempt++) {
            std::cout << "Query attempt " << attempt << "..." << std::endl;
            openarm.query_param_all(static_cast<int>(openarm::damiao_motor::RID::MST_ID));
            
            // Allow time for the motors to respond
            std::cout << "Waiting for responses..." << std::endl;
            openarm.recv_all(2000);
            
            // Check motor parameters
            std::cout << "Motor parameters after attempt " << attempt << ":" << std::endl;
            for (const auto& motor : openarm.get_arm().get_motors()) {
                std::cout << "  Arm Motor: " << motor.get_send_can_id() 
                          << " ID: " << motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID))
                          << std::endl;
            }
            for (const auto& motor : openarm.get_gripper().get_motors()) {
                std::cout << "  Gripper Motor: " << motor.get_send_can_id() 
                          << " ID: " << motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID))
                          << std::endl;
            }
            std::cout << std::endl;
        }

        // Set device mode to state and control motor
        std::cout << "\n=== Controlling Motors ===" << std::endl;
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);

        // Control arm motors with position control
        openarm.get_arm().mit_control_all({openarm::damiao_motor::MITParam{2, 1, 0, 0, 0},
                                           openarm::damiao_motor::MITParam{2, 1, 0, 0, 0}});
        openarm.recv_all(500);

        // Control arm motors with torque control
        openarm.get_arm().mit_control_all({openarm::damiao_motor::MITParam{0, 0, 0, 0, 0.1},
                                           openarm::damiao_motor::MITParam{0, 0, 0, 0, 0.1}});
        openarm.recv_all(500);

        // Control gripper
        std::cout << "Closing gripper..." << std::endl;
        openarm.get_gripper().close();
        openarm.recv_all(1000);

        std::cout << "\n=== Monitoring Motor States ===" << std::endl;
        for (int i = 0; i < 5; i++) {
            std::cout << "\n--- Iteration " << (i + 1) << " ---" << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(200));

            openarm.refresh_all();
            openarm.recv_all(500);

            // Display arm motor states
            for (const auto& motor : openarm.get_arm().get_motors()) {
                std::cout << "Arm Motor: " << motor.get_send_can_id()
                          << " position: " << motor.get_position()
                          << " velocity: " << motor.get_velocity()
                          << " torque: " << motor.get_torque()
                          << " enabled: " << (motor.is_enabled() ? "Yes" : "No")
                          << std::endl;
            }
            // Display gripper state
            for (const auto& motor : openarm.get_gripper().get_motors()) {
                std::cout << "Gripper Motor: " << motor.get_send_can_id()
                          << " position: " << motor.get_position()
                          << " enabled: " << (motor.is_enabled() ? "Yes" : "No")
                          << std::endl;
            }
        }

        std::cout << "\n=== Disabling Motors ===" << std::endl;
        openarm.disable_all();
        openarm.recv_all(1000);
        std::cout << "All motors disabled" << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}
