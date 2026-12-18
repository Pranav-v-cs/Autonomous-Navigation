#pragma once

#include <cstdint>
#include <string>

#include "../common/udp_packet.hpp"

namespace pi {

class UdpSender {
public:
    UdpSender() = default;
    ~UdpSender();

    bool open(const std::string &host, std::uint16_t port);
    void close();
    bool send(const slam::UdpPacket &packet) const;
    bool isOpen() const;

private:
    int fd_ = -1;
    bool ready_ = false;
};

}
