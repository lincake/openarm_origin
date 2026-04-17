#include <iostream>
#include <chrono>
#include <thread>
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>

int main() {
    try {
        std::cout << "=== OpenArm CAN Debug Example ===" << std::endl;
        
        // Initialize OpenArm with CAN interface and enable CAN-FD
        std::cout << "Initializing OpenArm CAN..." << std::endl;
        openarm::can::socket::OpenArm openarm("can0", true);
        std::cout << "OpenArm initialized successfully" << std::endl;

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
        std::cout << "Arm motors initialized successfully" << std::endl;

        // Initialize gripper
        std::cout << "Initializing gripper..." << std::endl;
        openarm.init_gripper_motor(openarm::damiao_motor::MotorType::DM4310, 0x08, 0x18);
        std::cout << "Gripper initialized successfully" << std::endl;

        // Set callback mode to ignore and enable all motors
        std::cout << "\n=== Enabling Motors ===" << std::endl;
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::IGNORE);
        openarm.enable_all();
        openarm.recv_all(2000);
        std::cout << "Motors enabled" << std::endl;

        // Set device mode to param and query motor id
        std::cout << "\n=== Querying Motor Recv IDs ===" << std::endl;
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::PARAM);
        
        // Query MST_ID parameter from all motors
        std::cout << "Querying MST_ID parameter..." << std::endl;
        openarm.query_param_all(static_cast<int>(openarm::damiao_motor::RID::MST_ID));
        
        // Wait for responses
        std::cout << "Waiting for responses..." << std::endl;
        openarm.recv_all(2000);
        
        // Check each motor's parameters
        std::cout << "\n=== Motor Parameter Status ===" << std::endl;
        for (size_t i = 0; i < openarm.get_arm().get_motors().size(); i++) {
            const auto& motor = openarm.get_arm().get_motors()[i];
            std::cout << "Arm Motor " << (i+1) << ":" << std::endl;
            std::cout << "  Send CAN ID: 0x" << std::hex << motor.get_send_can_id() << std::dec << std::endl;
            std::cout << "  Recv CAN ID: 0x" << std::hex << motor.get_recv_can_id() << std::dec << std::endl;
            std::cout << "  MST_ID param: " << motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID)) << std::endl;
            std::cout << "  Enabled: " << (motor.is_enabled() ? "Yes" : "No") << std::endl;
            std::cout << "  Position: " << motor.get_position() << std::endl;
            std::cout << "  Velocity: " << motor.get_velocity() << std::endl;
            std::cout << "  Torque: " << motor.get_torque() << std::endl;
            std::cout << std::endl;
        }
        
        for (size_t i = 0; i < openarm.get_gripper().get_motors().size(); i++) {
            const auto& motor = openarm.get_gripper().get_motors()[i];
            std::cout << "Gripper Motor " << (i+1) << ":" << std::endl;
            std::cout << "  Send CAN ID: 0x" << std::hex << motor.get_send_can_id() << std::dec << std::endl;
            std::cout << "  Recv CAN ID: 0x" << std::hex << motor.get_recv_can_id() << std::dec << std::endl;
            std::cout << "  MST_ID param: " << motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID)) << std::endl;
            std::cout << "  Enabled: " << (motor.is_enabled() ? "Yes" : "No") << std::endl;
            std::cout << "  Position: " << motor.get_position() << std::endl;
            std::cout << std::endl;
        }

        std::cout << "\n=== Test Complete ===" << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}
