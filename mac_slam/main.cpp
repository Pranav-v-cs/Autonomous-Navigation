#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

#include "../common/csv_log.hpp"
#include "../common/types.hpp"

using namespace sl;
namespace fs = std::filesystem;

namespace {

std::atomic<bool> keep_running{true};
std::atomic<bool> write_csv{false};

constexpr int WIN_HEIGHT = 1000;
constexpr int WIN_WIDTH = 1000;
constexpr int LIDAR_RADIUS = 400;
constexpr float PIXELS_PER_METER = static_cast<float>(LIDAR_RADIUS) / slam::MAX_DIST_M;

struct SharedState {
    std::mutex mtx;
    std::vector<slam::LidarPoint> latest_scan;
    size_t total_scans = 0;
    bool has_new_data = false;
    bool is_connected = false;
    std::string status_msg = "Searching for LiDAR...";
};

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

struct CellKey {
    int gx;
    int gy;
    bool operator==(const CellKey &other) const {
        return gx == other.gx && gy == other.gy;
    }
};

struct CellHash {
    std::size_t operator()(const CellKey &k) const noexcept {
        return (static_cast<std::size_t>(static_cast<std::uint32_t>(k.gx)) << 32) |
               static_cast<std::uint32_t>(k.gy);
    }
};

struct VoxelAcc {
    float sum_x = 0.0f;
    float sum_y = 0.0f;
    int count = 0;
    const slam::LidarPoint *rep = nullptr;
};

void voxelDownSample(std::vector<slam::LidarPoint> &scan) {
    if (scan.empty()) return;

    std::unordered_map<CellKey, VoxelAcc, CellHash> downsample_map;
    downsample_map.reserve(scan.size());

    for (const slam::LidarPoint &pt : scan) {
        CellKey key{
            static_cast<int>(std::floor(pt.x / slam::VOXEL_CELL_SIZE)),
            static_cast<int>(std::floor(pt.y / slam::VOXEL_CELL_SIZE))};
        auto &acc = downsample_map[key];
        if (acc.count == 0) acc.rep = &pt;
        acc.sum_x += pt.x;
        acc.sum_y += pt.y;
        acc.count += 1;
    }

    std::vector<slam::LidarPoint> out;
    out.reserve(downsample_map.size());

    for (const auto &entry : downsample_map) {
        const auto &acc = entry.second;
        slam::LidarPoint p = *acc.rep;
        p.x = acc.sum_x / static_cast<float>(acc.count);
        p.y = acc.sum_y / static_cast<float>(acc.count);
        out.push_back(p);
    }

    scan = std::move(out);
}

void lidarWorker(ILidarDriver *drv, sl_u32 baudrate, SharedState &shared, slam::CsvLog &log) {
    IChannel *channel = nullptr;
    std::string port;
    size_t scan_id = 0;
    int consecutive_failures = 0;
    auto start_time = std::chrono::steady_clock::now();

    while (keep_running) {
        if (!channel) {
            {
                std::lock_guard<std::mutex> lock(shared.mtx);
                shared.is_connected = false;
                shared.status_msg = "DISCONNECTED - Searching /dev...";
            }

            if (connectLidar(drv, channel, baudrate, port)) {
                consecutive_failures = 0;
                std::lock_guard<std::mutex> lock(shared.mtx);
                shared.is_connected = true;
                shared.status_msg = "Connected (" + port + ")";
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

            std::vector<slam::LidarPoint> local_scan;
            local_scan.reserve(count);

            for (size_t i = 0; i < count; i++) {
                float angle_deg = nodes[i].angle_z_q14 * 90.0f / 16384.0f;
                float dist_mm = nodes[i].dist_mm_q2 / 4.0f;
                int quality = nodes[i].quality >> SL_LIDAR_RESP_MEASUREMENT_QUALITY_SHIFT;
                float dist_m = dist_mm / 1000.0f;

                if (quality > 0 && slam::passRangeAndSector(dist_m, angle_deg)) {
                    float angle_rad = slam::degToRad(angle_deg);
                    slam::LidarPoint pt(scan_id, timestamp_ms, angle_rad, dist_m, quality);
                    local_scan.push_back(pt);

                    if (write_csv.load()) {
                        log.writeLidar(pt);
                    }
                }
            }

            voxelDownSample(local_scan);
            scan_id++;

            {
                std::lock_guard<std::mutex> lock(shared.mtx);
                shared.latest_scan = std::move(local_scan);
                shared.total_scans = scan_id;
                shared.has_new_data = true;
            }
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
}

void renderScan(cv::Mat &canvas, const std::vector<slam::LidarPoint> &scan, size_t scan_idx, size_t total_scans, bool is_live) {
    canvas.setTo(cv::Scalar(30, 30, 30));

    const int cx = WIN_WIDTH / 2;
    const int cy = WIN_HEIGHT / 2;

    for (int m = 1; m <= static_cast<int>(slam::MAX_DIST_M); ++m) {
        int r = static_cast<int>(static_cast<float>(m) * PIXELS_PER_METER);
        cv::circle(canvas, cv::Point(cx, cy), r, cv::Scalar(55, 55, 55), 1);
    }
    cv::circle(canvas, cv::Point(cx, cy), 5, cv::Scalar(0, 0, 255), -1);

    for (const auto &pt : scan) {
        if (pt.dist_m <= 0.0f)
            continue;

        int px = cx + static_cast<int>(pt.y * PIXELS_PER_METER);
        int py = cy - static_cast<int>(pt.x * PIXELS_PER_METER);

        if (px >= 0 && px < WIN_WIDTH && py >= 0 && py < WIN_HEIGHT) {
            cv::circle(canvas, cv::Point(px, py), 2, cv::Scalar(0, 255, 0), -1);
        }
    }

    std::string mode = is_live ? " [LIVE]" : " [PAUSED]";
    std::string hud = "Scan: " + std::to_string(scan_idx + 1) + " / " + std::to_string(total_scans) +
                      "  (ID: " + (scan.empty() ? "N/A" : std::to_string(scan[0].scan_id)) + ")" +
                      "  | Points: " + std::to_string(scan.size()) + " | Mode: " + mode;
    cv::putText(canvas, hud, cv::Point(20, 35), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(220, 220, 220), 2);
    cv::putText(canvas, "[D/Space] Next   [A] Prev   [Q/Esc] Quit  [O] Rec", cv::Point(20, WIN_HEIGHT - 20),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(160, 160, 160), 1);
}

} // namespace

int main() {
    sl_u32 baudrate = slam::DEFAULT_BAUDRATE;

    fs::create_directories("./data");
    slam::CsvLog log;
    if (!log.open("./data/log.csv")) {
        std::cerr << "Failed to open file for writing.\n";
        return 1;
    }

    signal(SIGINT, sigint_handler);

    ILidarDriver *drv = *createLidarDriver();
    if (!drv) {
        std::cerr << "Failed to allocate LiDAR driver\n";
        log.close();
        return -1;
    }

    std::cout << "Starting visualiser... Press Q/Esc (or Ctrl+C) to stop, O to toggle CSV recording.\n";

    SharedState shared;
    std::thread worker(lidarWorker, drv, baudrate, std::ref(shared), std::ref(log));

    std::vector<std::vector<slam::LidarPoint>> scan_history;
    cv::Mat canvas(WIN_HEIGHT, WIN_WIDTH, CV_8UC3);
    size_t current_idx = 0;
    bool follow_live = true;

    while (keep_running) {
        std::string status_text;
        bool connected = false;

        {
            std::lock_guard<std::mutex> lock(shared.mtx);
            if (shared.has_new_data) {
                scan_history.push_back(std::move(shared.latest_scan));
                shared.has_new_data = false;
            }
            status_text = shared.status_msg;
            connected = shared.is_connected;
        }

        if (!scan_history.empty()) {
            if (follow_live) {
                current_idx = scan_history.size() - 1;
            }
            renderScan(canvas, scan_history[current_idx], current_idx, scan_history.size(), follow_live);
        } else {
            canvas.setTo(cv::Scalar(30, 30, 30));
        }

        cv::Scalar status_color = connected ? cv::Scalar(0, 255, 180) : cv::Scalar(0, 80, 255);
        std::string rec_badge = write_csv.load() ? "  [REC: ON]" : "  [REC: OFF]";
        cv::putText(canvas, status_text + rec_badge, cv::Point(20, 70),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, status_color, 2);

        cv::imshow("LiDAR Visualisation", canvas);

        int key = cv::waitKey(15);
        if (key == 'q' || key == 'Q' || key == 27) {
            keep_running = false;
            break;
        } else if (key == 'l' || key == 'L') {
            follow_live = true;
        } else if (key == 'a' || key == 'A') {
            follow_live = false;
            if (current_idx > 0)
                current_idx--;
        } else if (key == 'd' || key == 'D' || key == ' ') {
            follow_live = false;
            if (current_idx + 1 < scan_history.size())
                current_idx++;
        } else if (key == 'o' || key == 'O') {
            bool next_state = !write_csv.load();
            if (next_state) {
                log.writeHeaderIfNeeded();
            }
            write_csv.store(next_state);
        }
    }

    if (worker.joinable()) {
        worker.join();
    }

    delete drv;
    log.close();

    return 0;
}
