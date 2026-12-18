#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

#include "../common/udp_packet.hpp"

namespace mac {

class UdpReceiver {
public:
    UdpReceiver() = default;
    ~UdpReceiver();

    bool start(std::uint16_t port);
    void stop();
    std::vector<slam::UdpPacket> drain();

private:
    void run(std::uint16_t port);

    std::atomic<bool> running_{false};
    std::thread thread_;
    std::mutex mtx_;
    std::deque<slam::UdpPacket> queue_;
    int fd_ = -1;
};

}
