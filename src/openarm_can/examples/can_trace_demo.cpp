#include <iostream>
#include <chrono>
#include <thread>
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>

int main() {
    try {
        std::cout << "=== OpenArm CAN Trace Demo ===" << std::endl;
        std::cout << "This example traces CAN message flow for debugging" << std::endl;

        // Initialize OpenArm with CAN interface and enable CAN-FD
        std::cout << "Initializing OpenArm CAN..." << std::endl;
        openarm::can::socket::OpenArm openarm("can0", true);

        // Initialize just one motor for simplicity
        std::vector<openarm::damiao_motor::MotorType> motor_types = {
            openarm::damiao_motor::MotorType::DM8009
        };
        std::vector<uint32_t> send_can_ids = {0x01};
        std::vector<uint32_t> recv_can_ids = {0x11};
        
        std::cout << "Initializing single motor..." << std::endl;
        openarm.init_arm_motors(motor_types, send_can_ids, recv_can_ids);

        // Verify motor initialization
        const auto& arm_motors = openarm.get_arm().get_motors();
        std::cout << "Motor initialized: Send=0x" << std::hex << arm_motors[0].get_send_can_id() 
                  << " Recv=0x" << arm_motors[0].get_recv_can_id() << std::dec << std::endl;

        // Set callback mode to param
        std::cout << "\n=== Setting Callback Mode to PARAM ===" << std::endl;
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::PARAM);
        
        // Query MST_ID parameter
        std::cout << "Querying MST_ID parameter..." << std::endl;
        openarm.query_param_all(static_cast<int>(openarm::damiao_motor::RID::MST_ID));
        
        // Wait for responses with detailed logging
        std::cout << "Waiting for responses..." << std::endl;
        for (int i = 0; i < 10; i++) {
            std::cout << "Receive attempt " << (i+1) << "..." << std::endl;
            openarm.recv_all(500);
            
            // Check motor parameter
            const auto& motor = arm_motors[0];
            double param_value = motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID));
            std::cout << "  Motor parameter value: " << param_value << std::endl;
            
            if (param_value != -1) {
                std::cout << "  SUCCESS: Parameter received!" << std::endl;
                break;
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        // Try to enable the motor
        std::cout << "\n=== Enabling Motor ===" << std::endl;
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::IGNORE);
        openarm.enable_all();
        
        std::cout << "Waiting for enable responses..." << std::endl;
        openarm.recv_all(2000);
        
        // Check motor status
        const auto& motor = arm_motors[0];
        std::cout << "Motor enabled: " << (motor.is_enabled() ? "Yes" : "No") << std::endl;
        std::cout << "Motor position: " << motor.get_position() << std::endl;

        std::cout << "\n=== Test Complete ===" << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}
