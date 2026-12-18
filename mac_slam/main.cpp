#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

#include "../common/types.hpp"
#include "../common/udp_packet.hpp"
#include "occupancy_grid.hpp"
#include "slam_engine.hpp"
#include "udp_receiver.hpp"

namespace {

constexpr int WIN_SIZE = 1000;
constexpr float VIEW_RADIUS_M = 8.0f;
constexpr float PIXELS_PER_METER = (static_cast<float>(WIN_SIZE) * 0.42f) / VIEW_RADIUS_M;

cv::Point worldToPixel(float x, float y, float robot_x, float robot_y) {
    const int cx = WIN_SIZE / 2;
    const int cy = WIN_SIZE / 2;
    const int px = cx + static_cast<int>((y - robot_y) * PIXELS_PER_METER);
    const int py = cy - static_cast<int>((x - robot_x) * PIXELS_PER_METER);
    return cv::Point(px, py);
}

void drawPoints(cv::Mat &canvas, const std::vector<slam::LidarPoint> &points,
                float robot_x, float robot_y, const cv::Scalar &color, int radius) {
    for (const auto &pt : points) {
        const cv::Point p = worldToPixel(pt.x, pt.y, robot_x, robot_y);
        if (p.x >= 0 && p.x < WIN_SIZE && p.y >= 0 && p.y < WIN_SIZE) {
            cv::circle(canvas, p, radius, color, -1);
        }
    }
}

void drawTrajectory(cv::Mat &canvas, const std::vector<mac::Pose2D> &trajectory,
                    float robot_x, float robot_y) {
    if (trajectory.size() < 2) return;
    for (std::size_t i = 1; i < trajectory.size(); i++) {
        cv::line(canvas,
                 worldToPixel(trajectory[i - 1].x, trajectory[i - 1].y, robot_x, robot_y),
                 worldToPixel(trajectory[i].x, trajectory[i].y, robot_x, robot_y),
                 cv::Scalar(0, 200, 255), 2);
    }
}

void drawRobot(cv::Mat &canvas, const mac::Pose2D &pose, float robot_x, float robot_y) {
    const cv::Point center = worldToPixel(pose.x, pose.y, robot_x, robot_y);
    cv::circle(canvas, center, 6, cv::Scalar(0, 0, 255), -1);

    const float heading_x = pose.x + 0.4f * std::cos(pose.theta);
    const float heading_y = pose.y + 0.4f * std::sin(pose.theta);
    cv::arrowedLine(canvas, center, worldToPixel(heading_x, heading_y, robot_x, robot_y),
                    cv::Scalar(0, 0, 255), 2, cv::LINE_AA, 0, 0.25);
}

void drawOccupancy(cv::Mat &canvas, const mac::OccupancyGrid &grid, float robot_x, float robot_y) {
    const int half = WIN_SIZE / 2;
    for (int py = 0; py < WIN_SIZE; py += 2) {
        for (int px = 0; px < WIN_SIZE; px += 2) {
            const float wx = robot_x + static_cast<float>(half - py) / PIXELS_PER_METER;
            const float wy = robot_y + static_cast<float>(px - half) / PIXELS_PER_METER;
            mac::GridCell cell;
            if (!grid.worldToCell(wx, wy, cell)) {
                continue;
            }
            const float l = grid.logOdds(cell.x, cell.y);
            cv::Vec3b color(90, 90, 90);
            if (l > 0.2f) {
                color = cv::Vec3b(230, 230, 230);
            } else if (l < -0.2f) {
                color = cv::Vec3b(35, 35, 35);
            }
            cv::rectangle(canvas, cv::Rect(px, py, 2, 2), cv::Scalar(color[0], color[1], color[2]), cv::FILLED);
        }
    }
}

void render(cv::Mat &canvas, const mac::SlamEngine &engine, const mac::OccupancyGrid &grid,
            std::size_t imu_count, std::size_t lidar_points, bool paused) {
    canvas.setTo(cv::Scalar(20, 20, 20));
    const auto &st = engine.state();

    drawOccupancy(canvas, grid, st.pose.x, st.pose.y);
    drawPoints(canvas, st.current_scan_world, st.pose.x, st.pose.y, cv::Scalar(0, 255, 0), 1);
    drawTrajectory(canvas, st.trajectory, st.pose.x, st.pose.y);
    drawRobot(canvas, st.pose, st.pose.x, st.pose.y);

    const std::string mode = mac::SlamEngine::modeName(engine.config().mode);
    const std::string status = paused ? "PAUSED" : "LIVE UDP";
    const std::string line1 = "SLAM [" + status + "]  mode=" + mode +
                              "  scans=" + std::to_string(st.processed_scans);
    const std::string line2 = "pose x=" + std::to_string(st.pose.x) +
                              " y=" + std::to_string(st.pose.y) +
                              " th=" + std::to_string(st.pose.theta);
    const std::string line3 = "icp rmse=" + std::to_string(st.last_icp.rmse) +
                              " corr=" + std::to_string(st.last_icp.correspondences) +
                              " iters=" + std::to_string(st.last_icp.iterations) +
                              " imu=" + std::to_string(imu_count) +
                              " pts=" + std::to_string(lidar_points);

    cv::putText(canvas, line1, cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(230, 230, 230), 2);
    cv::putText(canvas, line2, cv::Point(20, 58), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(220, 220, 220), 1);
    cv::putText(canvas, line3, cv::Point(20, 82), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(220, 220, 220), 1);
    cv::putText(canvas, "[Space] Pause  [R] Reset  [M] Mode  [Q/Esc] Quit",
                cv::Point(20, WIN_SIZE - 20), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(170, 170, 170), 1);
}

} // namespace

int main() {
    const std::uint16_t port = slam::UDP_DEFAULT_PORT;

    mac::UdpReceiver receiver;
    receiver.start(port);
    std::cout << "Listening for UDP sensor packets on 0.0.0.0:" << port << "\n";

    mac::SlamEngine engine;
    mac::OccupancyGrid grid;
    cv::Mat canvas(WIN_SIZE, WIN_SIZE, CV_8UC3);

    bool paused = false;
    std::size_t imu_count = 0;
    std::size_t lidar_points = 0;

    bool has_scan = false;
    std::uint32_t current_scan_id = 0;
    slam::ScanRecord current_scan;
    auto last_lidar_packet = std::chrono::steady_clock::now();

    while (true) {
        std::vector<slam::UdpPacket> packets = receiver.drain();
        if (!paused) {
            for (const auto &p : packets) {
                if (p.sensor_type == slam::UDP_SENSOR_IMU) {
                    slam::ImuSample s;
                    s.timestamp_ms = static_cast<long long>(p.timestamp_ms);
                    s.ax_g = p.ax_g;
                    s.ay_g = p.ay_g;
                    s.az_g = p.az_g;
                    s.gx_dps = p.gx_dps;
                    s.gy_dps = p.gy_dps;
                    s.gz_dps = p.gz_dps;
                    s.temp_c = p.temp_c;
                    engine.processImu(s);
                    imu_count++;
                } else if (p.sensor_type == slam::UDP_SENSOR_LIDAR) {
                    slam::LidarPoint pt(static_cast<std::size_t>(p.scan_id),
                                        static_cast<long long>(p.timestamp_ms),
                                        p.angle_rad, p.dist_m, static_cast<int>(p.quality));
                    if (!has_scan) {
                        has_scan = true;
                        current_scan_id = p.scan_id;
                        current_scan = slam::ScanRecord{};
                        current_scan.scan_id = p.scan_id;
                        current_scan.timestamp_ms = static_cast<long long>(p.timestamp_ms);
                    }

                    if (p.scan_id != current_scan_id && !current_scan.points.empty()) {
                        engine.processScan(current_scan);
                        grid.update(engine.state().pose, engine.state().current_scan_world);
                        current_scan = slam::ScanRecord{};
                        current_scan.scan_id = p.scan_id;
                        current_scan.timestamp_ms = static_cast<long long>(p.timestamp_ms);
                        current_scan_id = p.scan_id;
                    }

                    if (p.timestamp_ms < static_cast<std::uint64_t>(current_scan.timestamp_ms)) {
                        current_scan.timestamp_ms = static_cast<long long>(p.timestamp_ms);
                    }
                    current_scan.points.push_back(pt);
                    lidar_points++;
                    last_lidar_packet = std::chrono::steady_clock::now();
                }
            }
        }

        if (!paused && has_scan && !current_scan.points.empty()) {
            const auto now = std::chrono::steady_clock::now();
            const auto idle_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_lidar_packet).count();
            if (idle_ms > 250) {
                engine.processScan(current_scan);
                grid.update(engine.state().pose, engine.state().current_scan_world);
                current_scan = slam::ScanRecord{};
                has_scan = false;
            }
        }

        render(canvas, engine, grid, imu_count, lidar_points, paused);
        cv::imshow("2D LiDAR SLAM", canvas);

        const int key = cv::waitKey(15);
        if (key == 'q' || key == 'Q' || key == 27) {
            break;
        } else if (key == ' ') {
            paused = !paused;
        } else if (key == 'r' || key == 'R') {
            engine.reset();
            grid.reset();
            imu_count = 0;
            lidar_points = 0;
            has_scan = false;
            current_scan = slam::ScanRecord{};
        } else if (key == 'm' || key == 'M') {
            if (engine.config().mode == mac::IcpMode::ScanToSubmap) {
                engine.setMode(mac::IcpMode::ScanToScan);
            } else {
                engine.setMode(mac::IcpMode::ScanToSubmap);
            }
        }
    }

    receiver.stop();
    return 0;
}
