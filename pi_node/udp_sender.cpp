#include "udp_sender.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace pi {

UdpSender::~UdpSender() {
    close();
}

bool UdpSender::open(const std::string &host, std::uint16_t port) {
    close();

    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
        return false;
    }

    sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (::inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    if (::connect(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    ready_ = true;
    return true;
}

void UdpSender::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    ready_ = false;
}

bool UdpSender::send(const slam::UdpPacket &packet) const {
    if (fd_ < 0 || !ready_) {
        return false;
    }

    const ssize_t sent = ::send(fd_, &packet, sizeof(packet), 0);
    return sent == static_cast<ssize_t>(sizeof(packet));
}

bool UdpSender::isOpen() const {
    return ready_ && fd_ >= 0;
}

}
