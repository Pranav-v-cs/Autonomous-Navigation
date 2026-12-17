#include <atomic>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

#include "../common/csv_log.hpp"
#include "../common/types.hpp"

using namespace sl;
namespace fs = std::filesystem;

namespace {

std::atomic<bool> keep_running{true};

void sigint_handler(int) {
    keep_running = false;
}

std::string findPort(ILidarDriver *drv, sl_u32 baudrate = slam::DEFAULT_BAUDRATE) {
    std::vector<std::string> candidates;

    for (const auto &entry : fs::directory_iterator("/dev")) {
        std::string path = entry.path().string();
        if (path.find("ttyUSB") != std::string::npos ||
            path.find("cu.usbserial") != std::string::npos ||
            path.find("cu.SLAB_USBtoUART") != std::string::npos) {
            candidates.push_back(path);
        }
    }

    for (const auto &port : candidates) {
        auto channel = createSerialPortChannel(port.c_str(), baudrate);
        if (!channel)
            continue;

        if (SL_IS_OK(drv->connect(*channel))) {
            sl_lidar_response_device_info_t devInfo;
            if (SL_IS_OK(drv->getDeviceInfo(devInfo))) {
                drv->disconnect();
                delete *channel;
                return port;
            }
            drv->disconnect();
        }
        delete *channel;
    }

    return "";
}

bool connectLidar(ILidarDriver *drv, IChannel *&channel, sl_u32 baudrate, std::string &connected_port) {
    std::string port = findPort(drv, baudrate);
    if (port.empty())
        return false;

    auto ch_res = createSerialPortChannel(port.c_str(), baudrate);
    if (!ch_res)
        return false;

    channel = *ch_res;
    if (SL_IS_FAIL(drv->connect(channel))) {
        delete channel;
        channel = nullptr;
        return false;
    }

    drv->setMotorSpeed();
    if (SL_IS_FAIL(drv->startScan(0, 1))) {
        drv->setMotorSpeed(0);
        drv->disconnect();
        delete channel;
        channel = nullptr;
        return false;
    }

    connected_port = port;
    return true;
}

} // namespace

int main() {
    sl_u32 baudrate = slam::DEFAULT_BAUDRATE;

    fs::create_directories("./data");
    slam::CsvLog log;
    if (!log.open("./data/log.csv")) {
        std::cerr << "Failed to open ./data/log.csv for writing.\n";
        return 1;
    }
    log.writeHeaderIfNeeded();

    signal(SIGINT, sigint_handler);

    ILidarDriver *drv = *createLidarDriver();
    if (!drv) {
        std::cerr << "Failed to allocate LiDAR driver\n";
        log.close();
        return -1;
    }

    std::cout << "Starting Pi LiDAR logger... Press Ctrl+C to stop.\n";

    IChannel *channel = nullptr;
    std::string port;
    size_t scan_id = 0;
    int consecutive_failures = 0;
    auto start_time = std::chrono::steady_clock::now();

    while (keep_running) {
        if (!channel) {
            std::cerr << "Searching for LiDAR...\n";
            if (connectLidar(drv, channel, baudrate, port)) {
                consecutive_failures = 0;
                std::cout << "Connected (" << port << ")\n";
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                continue;
            }
        }

        sl_lidar_response_measurement_node_hq_t nodes[8192];
        size_t count = sizeof(nodes) / sizeof(nodes[0]);
        sl_result output = drv->grabScanDataHq(nodes, count);

        if (SL_IS_OK(output)) {
            consecutive_failures = 0;
            drv->ascendScanData(nodes, count);

            auto now = std::chrono::steady_clock::now();
            long long timestamp_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time).count();

            size_t logged_points = 0;
            for (size_t i = 0; i < count; i++) {
                float angle_deg = nodes[i].angle_z_q14 * 90.0f / 16384.0f;
                float dist_mm = nodes[i].dist_mm_q2 / 4.0f;
                int quality = nodes[i].quality >> SL_LIDAR_RESP_MEASUREMENT_QUALITY_SHIFT;
                float dist_m = dist_mm / 1000.0f;

                if (quality > 0 && slam::passRangeAndSector(dist_m, angle_deg)) {
                    float angle_rad = slam::degToRad(angle_deg);
                    slam::LidarPoint pt(scan_id, timestamp_ms, angle_rad, dist_m, quality);
                    log.writeLidar(pt);
                    logged_points++;
                }
            }

            if (scan_id % 20 == 0) {
                std::cout << "scan " << scan_id << " points=" << logged_points << "\n";
            }
            scan_id++;
        } else {
            consecutive_failures++;
            if (consecutive_failures >= 3) {
                drv->disconnect();
                delete channel;
                channel = nullptr;
            }
        }
    }

    if (channel) {
        drv->stop();
        drv->setMotorSpeed(0);
        drv->disconnect();
        delete channel;
        channel = nullptr;
    }

    log.close();
    delete drv;
    return 0;
}
