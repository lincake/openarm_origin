#include <iostream>
#include <chrono>
#include <thread>
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>

// Extended debug version of OpenArm class
class DeepDebugOpenArm : public openarm::can::socket::OpenArm {
public:
    DeepDebugOpenArm(const std::string& can_interface, bool enable_fd) 
        : openarm::can::socket::OpenArm(can_interface, enable_fd) {}
    
    // Override recv_all to add detailed debugging
    void deep_debug_recv_all(int timeout_us) {
        std::cout << "=== Deep Debug: recv_all ===" << std::endl;
        std::cout << "Timeout: " << timeout_us << " us" << std::endl;
        
        // Call parent method
        this->recv_all(timeout_us);
        
        std::cout << "recv_all completed" << std::endl;
    }
    
    // Override query_param_all to add detailed debugging
    void deep_debug_query_param_all(int RID) {
        std::cout << "=== Deep Debug: query_param_all ===" << std::endl;
        std::cout << "RID: " << RID << std::endl;
        
        // Call parent method
        this->query_param_all(RID);
        
        std::cout << "Parameter query completed" << std::endl;
    }
    
    // Add method to inspect internal state
    void inspect_internal_state() {
        std::cout << "=== Internal State Inspection ===" << std::endl;
        
        // Get arm component
        const auto& arm = this->get_arm();
        const auto& motors = arm.get_motors();
        
        std::cout << "Arm motors count: " << motors.size() << std::endl;
        
        for (size_t i = 0; i < motors.size(); i++) {
            const auto& motor = motors[i];
            std::cout << "Motor " << (i+1) << ":" << std::endl;
            std::cout << "  Send CAN ID: 0x" << std::hex << motor.get_send_can_id() << std::dec << std::endl;
            std::cout << "  Recv CAN ID: 0x" << std::hex << motor.get_recv_can_id() << std::dec << std::endl;
            std::cout << "  Motor Type: " << static_cast<int>(motor.get_motor_type()) << std::endl;
            std::cout << "  Enabled: " << (motor.is_enabled() ? "Yes" : "No") << std::endl;
            std::cout << "  Position: " << motor.get_position() << std::endl;
            std::cout << "  Velocity: " << motor.get_velocity() << std::endl;
            std::cout << "  Torque: " << motor.get_torque() << std::endl;
        }
        
        // Get gripper component
        const auto& gripper = this->get_gripper();
        const auto& gripper_motors = gripper.get_motors();
        
        std::cout << "Gripper motors count: " << gripper_motors.size() << std::endl;
        
        for (size_t i = 0; i < gripper_motors.size(); i++) {
            const auto& motor = gripper_motors[i];
            std::cout << "Gripper Motor " << (i+1) << ":" << std::endl;
            std::cout << "  Send CAN ID: 0x" << std::hex << motor.get_send_can_id() << std::dec << std::endl;
            std::cout << "  Recv CAN ID: 0x" << std::hex << motor.get_recv_can_id() << std::dec << std::endl;
            std::cout << "  Motor Type: " << static_cast<int>(motor.get_motor_type()) << std::endl;
            std::cout << "  Enabled: " << (motor.is_enabled() ? "Yes" : "No") << std::endl;
            std::cout << "  Position: " << motor.get_position() << std::endl;
        }
    }
    
    // Add method to test individual motor operations
    void test_individual_motor_operations() {
        std::cout << "=== Testing Individual Motor Operations ===" << std::endl;
        
        const auto& arm = this->get_arm();
        const auto& motors = arm.get_motors();
        
        if (motors.empty()) {
            std::cout << "No motors available for testing" << std::endl;
            return;
        }
        
        // Test first motor
        const auto& motor = motors[0];
        std::cout << "Testing first motor (Send: 0x" << std::hex << motor.get_send_can_id() 
                  << ", Recv: 0x" << motor.get_recv_can_id() << std::dec << ")" << std::endl;
        
        // Set callback mode to PARAM for this test
        this->set_callback_mode_all(openarm::damiao_motor::CallbackMode::PARAM);
        
        // Query parameter from first motor only
        std::cout << "Querying MST_ID from first motor..." << std::endl;
        arm.query_param_one(0, static_cast<int>(openarm::damiao_motor::RID::MST_ID));
        
        // Wait for response
        std::cout << "Waiting for response..." << std::endl;
        for (int i = 0; i < 10; i++) {
            std::cout << "  Attempt " << (i+1) << "..." << std::endl;
            this->recv_all(500);
            
            double param = motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID));
            std::cout << "    Parameter value: " << param << std::endl;
            
            if (param != -1) {
                std::cout << "    SUCCESS: Parameter received!" << std::endl;
                break;
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
};

int main() {
    try {
        std::cout << "=== Deep Debug OpenArm Test ===" << std::endl;
        
        // Initialize deep debug OpenArm
        std::cout << "Initializing Deep Debug OpenArm..." << std::endl;
        DeepDebugOpenArm openarm("can0", true);

        // Initialize motors
        std::vector<openarm::damiao_motor::MotorType> motor_types = {
            openarm::damiao_motor::MotorType::DM8009,
            openarm::damiao_motor::MotorType::DM8009
        };
        std::vector<uint32_t> send_can_ids = {0x01, 0x02};
        std::vector<uint32_t> recv_can_ids = {0x11, 0x12};
        
        std::cout << "Initializing motors..." << std::endl;
        openarm.init_arm_motors(motor_types, send_can_ids, recv_can_ids);

        // Initialize gripper
        std::cout << "Initializing gripper..." << std::endl;
        openarm.init_gripper_motor(openarm::damiao_motor::MotorType::DM4310, 0x08, 0x18);
        
        // Inspect internal state
        openarm.inspect_internal_state();
        
        // Test individual motor operations
        openarm.test_individual_motor_operations();
        
        // Test parameter query for all motors
        std::cout << "\n=== Testing Parameter Query for All Motors ===" << std::endl;
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::PARAM);
        
        for (int attempt = 1; attempt <= 3; attempt++) {
            std::cout << "Query attempt " << attempt << " for all motors..." << std::endl;
            openarm.deep_debug_query_param_all(static_cast<int>(openarm::damiao_motor::RID::MST_ID));
            
            std::cout << "Waiting for responses..." << std::endl;
            openarm.deep_debug_recv_all(2000);
            
            // Check parameters
            std::cout << "Parameters after attempt " << attempt << ":" << std::endl;
            const auto& arm_motors = openarm.get_arm().get_motors();
            for (const auto& motor : arm_motors) {
                std::cout << "  Arm Motor 0x" << std::hex << motor.get_send_can_id() << std::dec
                          << " MST_ID: " << motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID))
                          << std::endl;
            }
            
            const auto& gripper_motors = openarm.get_gripper().get_motors();
            for (const auto& motor : gripper_motors) {
                std::cout << "  Gripper Motor 0x" << std::hex << motor.get_send_can_id() << std::dec
                          << " MST_ID: " << motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID))
                          << std::endl;
            }
            std::cout << std::endl;
        }
        
        // Test motor enable
        std::cout << "=== Testing Motor Enable ===" << std::endl;
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::IGNORE);
        openarm.enable_all();
        
        std::cout << "Waiting for enable responses..." << std::endl;
        openarm.deep_debug_recv_all(2000);
        
        // Check final state
        openarm.inspect_internal_state();

        std::cout << "\n=== Deep Debug Test Complete ===" << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}
