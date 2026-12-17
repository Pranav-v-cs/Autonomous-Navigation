#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include "../common/types.hpp"
#include "csv_replay.hpp"
#include "slam_engine.hpp"

namespace fs = std::filesystem;

namespace {

constexpr int WIN_SIZE = 1000;
constexpr float VIEW_RADIUS_M = 8.0f;
constexpr float PIXELS_PER_METER = (static_cast<float>(WIN_SIZE) * 0.42f) / VIEW_RADIUS_M;
constexpr int FPS = 20;

cv::Point worldToPixel(float x, float y, float robot_x, float robot_y) {
    const int cx = WIN_SIZE / 2;
    const int cy = WIN_SIZE / 2;
    const int px = cx + static_cast<int>((y - robot_y) * PIXELS_PER_METER);
    const int py = cy - static_cast<int>((x - robot_x) * PIXELS_PER_METER);
    return cv::Point(px, py);
}

void drawGrid(cv::Mat &canvas, float robot_x, float robot_y) {
    const int min_m = static_cast<int>(std::floor(std::min(robot_x, robot_y) - VIEW_RADIUS_M - 1.0f));
    const int max_m = static_cast<int>(std::ceil(std::max(robot_x, robot_y) + VIEW_RADIUS_M + 1.0f));

    for (int m = min_m; m <= max_m; m++) {
        cv::Point a = worldToPixel(static_cast<float>(m), robot_y - VIEW_RADIUS_M - 1.0f, robot_x, robot_y);
        cv::Point b = worldToPixel(static_cast<float>(m), robot_y + VIEW_RADIUS_M + 1.0f, robot_x, robot_y);
        cv::line(canvas, cv::Point(a.x, 0), cv::Point(b.x, WIN_SIZE), cv::Scalar(45, 45, 45), 1);

        cv::Point c = worldToPixel(robot_x - VIEW_RADIUS_M - 1.0f, static_cast<float>(m), robot_x, robot_y);
        cv::Point d = worldToPixel(robot_x + VIEW_RADIUS_M + 1.0f, static_cast<float>(m), robot_x, robot_y);
        cv::line(canvas, cv::Point(0, c.y), cv::Point(WIN_SIZE, d.y), cv::Scalar(45, 45, 45), 1);
    }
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

void render(cv::Mat &canvas, const mac::ReplayData &data, std::size_t frame_idx,
            const mac::SlamEngine &engine, bool paused) {
    canvas.setTo(cv::Scalar(20, 20, 20));
    const auto &st = engine.state();

    drawGrid(canvas, st.pose.x, st.pose.y);
    drawPoints(canvas, st.submap, st.pose.x, st.pose.y, cv::Scalar(90, 90, 90), 1);
    drawPoints(canvas, st.current_scan_world, st.pose.x, st.pose.y, cv::Scalar(0, 255, 0), 2);
    drawTrajectory(canvas, st.trajectory, st.pose.x, st.pose.y);
    drawRobot(canvas, st.pose, st.pose.x, st.pose.y);

    const std::string mode = mac::SlamEngine::modeName(engine.config().mode);
    const std::string status = paused ? "PAUSED" : "PLAYING";
    const std::string line1 = "SLAM Replay [" + status + "]  mode=" + mode +
                              "  frame=" + std::to_string(frame_idx + 1) + "/" + std::to_string(data.frames.size());
    const std::string line2 = "pose x=" + std::to_string(st.pose.x) +
                              " y=" + std::to_string(st.pose.y) +
                              " th=" + std::to_string(st.pose.theta);
    const std::string line3 = "icp rmse=" + std::to_string(st.last_icp.rmse) +
                              " corr=" + std::to_string(st.last_icp.correspondences) +
                              " iters=" + std::to_string(st.last_icp.iterations) +
                              " imu=" + std::to_string(data.imu_count);

    cv::putText(canvas, line1, cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(230, 230, 230), 2);
    cv::putText(canvas, line2, cv::Point(20, 58), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(220, 220, 220), 1);
    cv::putText(canvas, line3, cv::Point(20, 82), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(220, 220, 220), 1);
    cv::putText(canvas, "[Space] Pause  [N] Step  [R] Reset  [M] Mode  [Q/Esc] Quit",
                cv::Point(20, WIN_SIZE - 20), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(170, 170, 170), 1);
}

void rebuildToFrame(const mac::ReplayData &data, std::size_t frame_idx, mac::SlamEngine &engine) {
    engine.reset();
    for (std::size_t i = 0; i <= frame_idx && i < data.frames.size(); i++) {
        engine.processScan(data.frames[i].scan);
    }
}

} // namespace

int main() {
    const std::string csv_path = "./data/log.csv";
    if (!fs::exists(csv_path)) {
        std::cerr << "Replay CSV not found: " << csv_path << "\n";
        return 1;
    }

    mac::ReplayData data;
    try {
        data = mac::loadReplayCsv(csv_path);
    } catch (const std::exception &e) {
        std::cerr << e.what() << "\n";
        return 1;
    }

    if (data.frames.empty()) {
        std::cerr << "No LiDAR scans found in " << csv_path << "\n";
        return 1;
    }

    std::cout << "Loaded " << data.frames.size() << " scans, " << data.imu_count << " IMU samples from " << csv_path << "\n";

    mac::SlamEngine engine;
    cv::Mat canvas(WIN_SIZE, WIN_SIZE, CV_8UC3);

    std::size_t frame_idx = 0;
    bool paused = false;
    bool need_rebuild = true;

    while (true) {
        if (need_rebuild) {
            rebuildToFrame(data, frame_idx, engine);
            need_rebuild = false;
        }

        render(canvas, data, frame_idx, engine, paused);
        cv::imshow("2D LiDAR SLAM", canvas);

        const int delay = paused ? 30 : std::max(1, 1000 / FPS);
        const int key = cv::waitKey(delay);

        if (key == 'q' || key == 'Q' || key == 27) {
            break;
        } else if (key == ' ') {
            paused = !paused;
        } else if (key == 'n' || key == 'N') {
            paused = true;
            if (frame_idx + 1 < data.frames.size()) {
                frame_idx++;
                need_rebuild = true;
            }
        } else if (key == 'r' || key == 'R') {
            frame_idx = 0;
            need_rebuild = true;
        } else if (key == 'm' || key == 'M') {
            if (engine.config().mode == mac::IcpMode::ScanToSubmap) {
                engine.setMode(mac::IcpMode::ScanToScan);
            } else {
                engine.setMode(mac::IcpMode::ScanToSubmap);
            }
            need_rebuild = true;
        } else if (!paused) {
            if (frame_idx + 1 < data.frames.size()) {
                frame_idx++;
                need_rebuild = true;
            } else {
                paused = true;
            }
        }
    }

    return 0;
}
