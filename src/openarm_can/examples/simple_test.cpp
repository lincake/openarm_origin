#include <iostream>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <unistd.h>
#include <cstring>

int main() {
    std::cout << "=== Simple CAN Test ===" << std::endl;
    
    // Create socket
    int s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (s < 0) {
        std::cerr << "Error creating socket: " << strerror(errno) << std::endl;
        return -1;
    }
    
    // Get interface index
    struct ifreq ifr;
    strcpy(ifr.ifr_name, "can0");
    if (ioctl(s, SIOCGIFINDEX, &ifr) < 0) {
        std::cerr << "Error getting interface index: " << strerror(errno) << std::endl;
        close(s);
        return -1;
    }
    
    // Bind socket
    struct sockaddr_can addr;
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        std::cerr << "Error binding socket: " << strerror(errno) << std::endl;
        close(s);
        return -1;
    }
    
    std::cout << "CAN socket created and bound successfully" << std::endl;
    
    // Send test message
    struct can_frame frame;
    frame.can_id = 0x7FF;
    frame.can_dlc = 8;
    frame.data[0] = 0x01;  // Motor ID 1
    frame.data[1] = 0x00;
    frame.data[2] = 0x33;  // Query parameter
    frame.data[3] = 0x01;  // MST_ID
    frame.data[4] = 0x00;
    frame.data[5] = 0x00;
    frame.data[6] = 0x00;
    frame.data[7] = 0x00;
    
    std::cout << "Sending query message..." << std::endl;
    if (write(s, &frame, sizeof(frame)) != sizeof(frame)) {
        std::cerr << "Error writing frame: " << strerror(errno) << std::endl;
    } else {
        std::cout << "Frame sent successfully" << std::endl;
    }
    
    // Try to receive response
    std::cout << "Waiting for response..." << std::endl;
    struct can_frame rframe;
    int nbytes = read(s, &rframe, sizeof(rframe));
    if (nbytes < 0) {
        std::cerr << "Error reading frame: " << strerror(errno) << std::endl;
    } else if (nbytes == sizeof(rframe)) {
        std::cout << "Received frame: ID=0x" << std::hex << rframe.can_id 
                  << " DLC=" << std::dec << rframe.can_dlc << std::endl;
        std::cout << "Data: ";
        for (int i = 0; i < rframe.can_dlc; i++) {
            std::cout << std::hex << (int)rframe.data[i] << " ";
        }
        std::cout << std::dec << std::endl;
    } else {
        std::cout << "No response received" << std::endl;
    }
    
    close(s);
    return 0;
}
