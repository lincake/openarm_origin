#include <iostream>
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>

int main() {
    try {
        std::cout << "=== Minimal OpenArm Test ===" << std::endl;
        
        // Initialize OpenArm
        openarm::can::socket::OpenArm openarm("can0", true);
        std::cout << "OpenArm initialized" << std::endl;

        // Initialize just one motor
        std::vector<openarm::damiao_motor::MotorType> motor_types = {
            openarm::damiao_motor::MotorType::DM8009
        };
        std::vector<uint32_t> send_can_ids = {0x01};
        std::vector<uint32_t> recv_can_ids = {0x11};
        
        std::cout << "Initializing single motor..." << std::endl;
        openarm.init_arm_motors(motor_types, send_can_ids, recv_can_ids);
        
        // Check motor details
        const auto& motors = openarm.get_arm().get_motors();
        std::cout << "Number of motors: " << motors.size() << std::endl;
        
        if (!motors.empty()) {
            const auto& motor = motors[0];
            std::cout << "Motor 1 details:" << std::endl;
            std::cout << "  Send CAN ID: 0x" << std::hex << motor.get_send_can_id() << std::dec << std::endl;
            std::cout << "  Recv CAN ID: 0x" << std::hex << motor.get_recv_can_id() << std::dec << std::endl;
            std::cout << "  Motor Type: " << static_cast<int>(motor.get_motor_type()) << std::endl;
        }
        
        // Check device collection through public interface
        std::cout << "Checking motor details through public interface..." << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}
