#include "udp_receiver.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

namespace mac {

UdpReceiver::~UdpReceiver() {
    stop();
}

bool UdpReceiver::start(std::uint16_t port) {
    stop();
    running_ = true;
    thread_ = std::thread(&UdpReceiver::run, this, port);
    return true;
}

void UdpReceiver::stop() {
    running_ = false;
    if (fd_ >= 0) {
        ::shutdown(fd_, SHUT_RDWR);
        ::close(fd_);
        fd_ = -1;
    }
    if (thread_.joinable()) {
        thread_.join();
    }
}

std::vector<slam::UdpPacket> UdpReceiver::drain() {
    std::lock_guard<std::mutex> lock(mtx_);
    std::vector<slam::UdpPacket> out(queue_.begin(), queue_.end());
    queue_.clear();
    return out;
}

void UdpReceiver::run(std::uint16_t port) {
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
        running_ = false;
        return;
    }

    int reuse = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);

    if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
        ::close(fd_);
        fd_ = -1;
        running_ = false;
        return;
    }

    while (running_) {
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(fd_, &readfds);

        timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 100000;
        const int rv = ::select(fd_ + 1, &readfds, nullptr, nullptr, &tv);
        if (rv <= 0 || !running_) {
            continue;
        }

        slam::UdpPacket packet;
        sockaddr_in src;
        socklen_t srclen = sizeof(src);
        const ssize_t n = ::recvfrom(fd_, &packet, sizeof(packet), 0,
                                     reinterpret_cast<sockaddr *>(&src), &srclen);
        if (n != static_cast<ssize_t>(sizeof(packet))) {
            continue;
        }
        if (!slam::validPacket(packet)) {
            continue;
        }

        std::lock_guard<std::mutex> lock(mtx_);
        queue_.push_back(packet);
        if (queue_.size() > 20000) {
            queue_.pop_front();
        }
    }

    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

}
