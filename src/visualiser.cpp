#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>


constexpr int WIN_HEIGHT = 1000; 
constexpr int WIN_WIDTH = 1000;
constexpr int LIDAR_RADIUS = 400;
constexpr float MAX_RANGE_M = 6.0f; 
constexpr float PIXELS_PER_METER = static_cast<float>(LIDAR_RADIUS) / MAX_RANGE_M;

class DataPoint {
public:
    size_t scan_id;
    long long timestamp_ms;
    float angle_rad;
    float dist_m;
    float x;
    float y;

    DataPoint(std::string_view entry) {
        std::string_view parts[4];
        size_t start = 0;

        for (int idx = 0; idx < 4; ++idx) {
            size_t comma = entry.find(',', start);
            if (comma == std::string_view::npos) {
                parts[idx] = entry.substr(start);
                break;
            }
            parts[idx] = entry.substr(start, comma - start);
            start = comma + 1;
        }

        scan_id = std::stoull(std::string(parts[0]));
        timestamp_ms = std::stoll(std::string(parts[1]));
        angle_rad = std::stof(std::string(parts[2]));
        dist_m = std::stof(std::string(parts[3]));

        x = std::cos(angle_rad) * dist_m;
        y = std::sin(angle_rad) * dist_m;
    }
};

void renderScan(cv::Mat& canvas, const std::vector<DataPoint>& scan, size_t scan_idx, size_t total_scans) {
    canvas.setTo(cv::Scalar(30, 30, 30));

    const int cx = WIN_WIDTH / 2;
    const int cy = WIN_HEIGHT / 2;

    for (int m = 1; m <= static_cast<int>(MAX_RANGE_M); ++m) {
        int r = static_cast<int>(m * PIXELS_PER_METER);
        cv::circle(canvas, cv::Point(cx, cy), r, cv::Scalar(55, 55, 55), 1);
    }
    cv::circle(canvas, cv::Point(cx, cy), 5, cv::Scalar(0, 0, 255), -1);

    for (const auto& pt : scan) {
        if (pt.dist_m <= 0.0f) continue;

        int px = cx + static_cast<int>(pt.x * PIXELS_PER_METER);
        int py = cy - static_cast<int>(pt.y * PIXELS_PER_METER);

        if (px >= 0 && px < WIN_WIDTH && py >= 0 && py < WIN_HEIGHT) {
            cv::circle(canvas, cv::Point(px, py), 2, cv::Scalar(0, 255, 0), -1);
        }
    }

    std::string hud = "Scan: " + std::to_string(scan_idx + 1) + " / " + std::to_string(total_scans) +
                      "  (ID: " + (scan.empty() ? "N/A" : std::to_string(scan[0].scan_id)) + ")" +
                      "  | Points: " + std::to_string(scan.size());
    cv::putText(canvas, hud, cv::Point(20, 35), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(220, 220, 220), 2);
    cv::putText(canvas, "[D/Space] Next   [A] Prev   [Q/Esc] Quit", cv::Point(20, WIN_HEIGHT - 20),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(160, 160, 160), 1);
}

int main() {
    std::ifstream in("data/output.csv");
    if (!in) {
        std::cerr << "Could not open data/output.csv\n";
        return 1;
    }

    std::vector<std::vector<DataPoint>> scans;
    std::string line;

    while (std::getline(in, line)) {
        if (line.empty()) continue;
        DataPoint pt(line);

        if (scans.empty() || scans.back().back().scan_id != pt.scan_id) {
            scans.emplace_back();
        }
        scans.back().push_back(pt);
    }

    if (scans.empty()) {
        std::cerr << "No scans found in CSV\n";
        return 1;
    }

    cv::Mat canvas(WIN_HEIGHT, WIN_WIDTH, CV_8UC3);
    size_t current_idx = 0;

    while (true) {
        renderScan(canvas, scans[current_idx], current_idx, scans.size());
        cv::imshow("LiDAR Visualisation", canvas);

        int key = cv::waitKey(0);

        if (key == 'q' || key == 'Q' || key == 27) { 
            break;
        } else if (key == 'd' || key == 'D' || key == ' ') { 
            if (current_idx + 1 < scans.size()) current_idx++;
        } else if (key == 'a' || key == 'A') { 
            if (current_idx > 0) current_idx--;
        }
    }

    return 0;
}
