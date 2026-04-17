#include <iostream>
#include <chrono>
#include <thread>
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>

// Debug version of OpenArm class
class DebugOpenArm : public openarm::can::socket::OpenArm {
public:
    DebugOpenArm(const std::string& can_interface, bool enable_fd) 
        : openarm::can::socket::OpenArm(can_interface, enable_fd) {}
    
    // Override recv_all to add debugging
    void debug_recv_all(int timeout_us) {
        std::cout << "Debug: Starting recv_all with timeout " << timeout_us << " us" << std::endl;
        
        // Call parent method
        this->recv_all(timeout_us);
        
        std::cout << "Debug: recv_all completed" << std::endl;
    }
    
    // Override query_param_all to add debugging
    void debug_query_param_all(int RID) {
        std::cout << "Debug: Querying parameter RID=" << RID << " from all motors" << std::endl;
        
        // Call parent method
        this->query_param_all(RID);
        
        std::cout << "Debug: Parameter query completed" << std::endl;
    }
};

int main() {
    try {
        std::cout << "=== OpenArm Debug Test ===" << std::endl;
        
        // Initialize debug OpenArm
        std::cout << "Initializing Debug OpenArm..." << std::endl;
        DebugOpenArm openarm("can0", true);

        // Initialize single motor
        std::vector<openarm::damiao_motor::MotorType> motor_types = {
            openarm::damiao_motor::MotorType::DM8009
        };
        std::vector<uint32_t> send_can_ids = {0x01};
        std::vector<uint32_t> recv_can_ids = {0x11};
        
        std::cout << "Initializing motor..." << std::endl;
        openarm.init_arm_motors(motor_types, send_can_ids, recv_can_ids);
        
        // Verify motor
        const auto& motors = openarm.get_arm().get_motors();
        std::cout << "Motor count: " << motors.size() << std::endl;
        if (!motors.empty()) {
            const auto& motor = motors[0];
            std::cout << "Motor: Send=0x" << std::hex << motor.get_send_can_id() 
                      << " Recv=0x" << motor.get_recv_can_id() << std::dec << std::endl;
        }

        // Set callback mode and query parameter
        std::cout << "\n=== Testing Parameter Query ===" << std::endl;
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::PARAM);
        
        // Query with debug logging
        openarm.debug_query_param_all(static_cast<int>(openarm::damiao_motor::RID::MST_ID));
        
        // Receive with debug logging
        std::cout << "Receiving responses..." << std::endl;
        for (int i = 0; i < 5; i++) {
            std::cout << "Receive attempt " << (i+1) << "..." << std::endl;
            openarm.debug_recv_all(1000);
            
            if (!motors.empty()) {
                const auto& motor = motors[0];
                double param = motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID));
                std::cout << "  Parameter value: " << param << std::endl;
                
                if (param != -1) {
                    std::cout << "  SUCCESS!" << std::endl;
                    break;
                }
            }
        }

        std::cout << "\n=== Test Complete ===" << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}
