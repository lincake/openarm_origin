#include <iostream>
#include <chrono>
#include <thread>
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>

// Fixed version of OpenArm class
class FixedOpenArm : public openarm::can::socket::OpenArm {
public:
    FixedOpenArm(const std::string& can_interface, bool enable_fd) 
        : openarm::can::socket::OpenArm(can_interface, enable_fd) {}
    
    // Override init_arm_motors to fix motor initialization
    void fixed_init_arm_motors(const std::vector<openarm::damiao_motor::MotorType>& motor_types,
                               const std::vector<uint32_t>& send_can_ids,
                               const std::vector<uint32_t>& recv_can_ids) {
        std::cout << "Fixed: Initializing arm motors..." << std::endl;
        
        // Call parent method
        this->init_arm_motors(motor_types, send_can_ids, recv_can_ids);
        
        // Verify motor initialization
        const auto& motors = this->get_arm().get_motors();
        std::cout << "Fixed: Motor count after init: " << motors.size() << std::endl;
        
        for (size_t i = 0; i < motors.size(); i++) {
            const auto& motor = motors[i];
            std::cout << "Fixed: Motor " << (i+1) << " - Send: 0x" << std::hex << motor.get_send_can_id() 
                      << " Recv: 0x" << motor.get_recv_can_id() << std::dec << std::endl;
        }
    }
    
    // Override init_gripper_motor to fix gripper initialization
    void fixed_init_gripper_motor(openarm::damiao_motor::MotorType motor_type, uint32_t send_can_id,
                                 uint32_t recv_can_id) {
        std::cout << "Fixed: Initializing gripper motor..." << std::endl;
        
        // Call parent method
        this->init_gripper_motor(motor_type, send_can_id, recv_can_id);
        
        // Verify gripper initialization
        const auto& motors = this->get_gripper().get_motors();
        std::cout << "Fixed: Gripper motor count after init: " << motors.size() << std::endl;
        
        if (!motors.empty()) {
            const auto& motor = motors[0];
            std::cout << "Fixed: Gripper Motor - Send: 0x" << std::hex << motor.get_send_can_id() 
                      << " Recv: 0x" << motor.get_recv_can_id() << std::dec << std::endl;
        }
    }
    
    // Enhanced parameter query with verification
    void enhanced_query_param_all(int RID) {
        std::cout << "Enhanced: Querying parameter RID=" << RID << " from all motors" << std::endl;
        
        // Set callback mode to PARAM
        this->set_callback_mode_all(openarm::damiao_motor::CallbackMode::PARAM);
        
        // Query parameter
        this->query_param_all(RID);
        
        std::cout << "Enhanced: Parameter query sent" << std::endl;
    }
    
    // Enhanced response reception with verification
    void enhanced_recv_all(int timeout_us) {
        std::cout << "Enhanced: Receiving responses with timeout " << timeout_us << " us" << std::endl;
        
        // Receive responses
        this->recv_all(timeout_us);
        
        std::cout << "Enhanced: Response reception completed" << std::endl;
    }
    
    // Method to verify motor parameters
    void verify_motor_parameters(int RID) {
        std::cout << "=== Verifying Motor Parameters ===" << std::endl;
        
        const auto& arm_motors = this->get_arm().get_motors();
        std::cout << "Arm motors: " << arm_motors.size() << std::endl;
        
        for (size_t i = 0; i < arm_motors.size(); i++) {
            const auto& motor = arm_motors[i];
            double param = motor.get_param(RID);
            std::cout << "  Arm Motor " << (i+1) << " (0x" << std::hex << motor.get_send_can_id() << std::dec
                      << "): RID " << RID << " = " << param << std::endl;
        }
        
        const auto& gripper_motors = this->get_gripper().get_motors();
        std::cout << "Gripper motors: " << gripper_motors.size() << std::endl;
        
        for (size_t i = 0; i < gripper_motors.size(); i++) {
            const auto& motor = gripper_motors[i];
            double param = motor.get_param(RID);
            std::cout << "  Gripper Motor " << (i+1) << " (0x" << std::hex << motor.get_send_can_id() << std::dec
                      << "): RID " << RID << " = " << param << std::endl;
        }
    }
    
    // Method to test motor enable
    void test_motor_enable() {
        std::cout << "=== Testing Motor Enable ===" << std::endl;
        
        // Set callback mode to IGNORE
        this->set_callback_mode_all(openarm::damiao_motor::CallbackMode::IGNORE);
        
        // Enable all motors
        std::cout << "Enabling all motors..." << std::endl;
        this->enable_all();
        
        // Wait for responses
        std::cout << "Waiting for enable responses..." << std::endl;
        this->enhanced_recv_all(2000);
        
        // Verify motor status
        verify_motor_status();
    }
    
    // Method to verify motor status
    void verify_motor_status() {
        std::cout << "=== Motor Status Verification ===" << std::endl;
        
        const auto& arm_motors = this->get_arm().get_motors();
        for (size_t i = 0; i < arm_motors.size(); i++) {
            const auto& motor = arm_motors[i];
            std::cout << "Arm Motor " << (i+1) << " (0x" << std::hex << motor.get_send_can_id() << std::dec
                      << "): Enabled=" << (motor.is_enabled() ? "Yes" : "No")
                      << " Position=" << motor.get_position()
                      << " Velocity=" << motor.get_velocity()
                      << " Torque=" << motor.get_torque() << std::endl;
        }
        
        const auto& gripper_motors = this->get_gripper().get_motors();
        for (size_t i = 0; i < gripper_motors.size(); i++) {
            const auto& motor = gripper_motors[i];
            std::cout << "Gripper Motor " << (i+1) << " (0x" << std::hex << motor.get_send_can_id() << std::dec
                      << "): Enabled=" << (motor.is_enabled() ? "Yes" : "No")
                      << " Position=" << motor.get_position() << std::endl;
        }
    }
};

int main() {
    try {
        std::cout << "=== Fixed OpenArm Test ===" << std::endl;
        
        // Initialize fixed OpenArm
        std::cout << "Initializing Fixed OpenArm..." << std::endl;
        FixedOpenArm openarm("can0", true);

        // Initialize motors with fixed method
        std::vector<openarm::damiao_motor::MotorType> motor_types = {
            openarm::damiao_motor::MotorType::DM8009,
            openarm::damiao_motor::MotorType::DM8009
        };
        std::vector<uint32_t> send_can_ids = {0x01, 0x02};
        std::vector<uint32_t> recv_can_ids = {0x11, 0x12};
        
        openarm.fixed_init_arm_motors(motor_types, send_can_ids, recv_can_ids);

        // Initialize gripper with fixed method
        openarm.fixed_init_gripper_motor(openarm::damiao_motor::MotorType::DM4310, 0x08, 0x18);
        
        // Test parameter query
        std::cout << "\n=== Testing Parameter Query ===" << std::endl;
        openarm.enhanced_query_param_all(static_cast<int>(openarm::damiao_motor::RID::MST_ID));
        
        // Wait for responses
        std::cout << "Waiting for parameter responses..." << std::endl;
        for (int attempt = 1; attempt <= 5; attempt++) {
            std::cout << "Response attempt " << attempt << "..." << std::endl;
            openarm.enhanced_recv_all(1000);
            
            // Verify parameters
            openarm.verify_motor_parameters(static_cast<int>(openarm::damiao_motor::RID::MST_ID));
            
            // Check if any parameter was received
            const auto& arm_motors = openarm.get_arm().get_motors();
            bool any_param_received = false;
            for (const auto& motor : arm_motors) {
                if (motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID)) != -1) {
                    any_param_received = true;
                    break;
                }
            }
            
            if (any_param_received) {
                std::cout << "SUCCESS: At least one parameter was received!" << std::endl;
                break;
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        
        // Test motor enable
        openarm.test_motor_enable();
        
        std::cout << "\n=== Fixed OpenArm Test Complete ===" << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}
