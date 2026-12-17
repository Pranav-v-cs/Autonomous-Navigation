#include "csv_replay.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace mac {

namespace {

std::string trim(const std::string &s) {
    const std::size_t start = s.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) return "";
    const std::size_t end = s.find_last_not_of(" \t\r\n");
    return s.substr(start, end - start + 1);
}

std::vector<std::string> splitCsv(const std::string &line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) {
        out.push_back(trim(cell));
    }
    if (!line.empty() && line.back() == ',') out.push_back("");
    return out;
}

bool parseLong(const std::string &s, long long &v) {
    if (s.empty()) return false;
    try {
        std::size_t idx = 0;
        v = std::stoll(s, &idx);
        return idx == s.size();
    } catch (...) {
        return false;
    }
}

bool parseSize(const std::string &s, std::size_t &v) {
    if (s.empty()) return false;
    try {
        std::size_t idx = 0;
        unsigned long long tmp = std::stoull(s, &idx);
        if (idx != s.size()) return false;
        v = static_cast<std::size_t>(tmp);
        return true;
    } catch (...) {
        return false;
    }
}

bool parseFloat(const std::string &s, float &v) {
    if (s.empty()) return false;
    try {
        std::size_t idx = 0;
        v = std::stof(s, &idx);
        return idx == s.size();
    } catch (...) {
        return false;
    }
}

bool parseInt(const std::string &s, int &v) {
    if (s.empty()) return false;
    try {
        std::size_t idx = 0;
        v = std::stoi(s, &idx);
        return idx == s.size();
    } catch (...) {
        return false;
    }
}

float normalizeAngle(float a) {
    while (a > slam::PI_F) a -= 2.0f * slam::PI_F;
    while (a < -slam::PI_F) a += 2.0f * slam::PI_F;
    return a;
}

} // namespace

ReplayData loadReplayCsv(const std::string &path) {
    std::ifstream in(path);
    if (!in.is_open()) {
        throw std::runtime_error("Failed to open replay CSV: " + path);
    }

    std::string line;
    if (!std::getline(in, line)) {
        throw std::runtime_error("Replay CSV is empty: " + path);
    }

    std::map<std::size_t, slam::ScanRecord> scans;
    std::vector<slam::ImuSample> imus;

    while (std::getline(in, line)) {
        if (trim(line).empty()) continue;
        const std::vector<std::string> cols = splitCsv(line);
        if (cols.size() < 13) continue;

        const std::string sensor = cols[1];
        if (sensor == "lidar") {
            long long timestamp_ms = 0;
            std::size_t scan_id = 0;
            float angle_rad = 0.0f;
            float dist_m = 0.0f;
            int quality = 0;

            if (!parseLong(cols[0], timestamp_ms) ||
                !parseSize(cols[2], scan_id) ||
                !parseFloat(cols[3], angle_rad) ||
                !parseFloat(cols[4], dist_m)) {
                continue;
            }
            parseInt(cols[5], quality);

            slam::LidarPoint pt(scan_id, timestamp_ms, angle_rad, dist_m, quality);
            if (pt.dist_m <= 0.0f) continue;

            auto &scan = scans[scan_id];
            scan.scan_id = scan_id;
            if (scan.points.empty() || timestamp_ms < scan.timestamp_ms) {
                scan.timestamp_ms = timestamp_ms;
            }
            scan.points.push_back(pt);
        } else if (sensor == "imu") {
            slam::ImuSample s;
            if (!parseLong(cols[0], s.timestamp_ms) ||
                !parseFloat(cols[6], s.ax_g) ||
                !parseFloat(cols[7], s.ay_g) ||
                !parseFloat(cols[8], s.az_g) ||
                !parseFloat(cols[9], s.gx_dps) ||
                !parseFloat(cols[10], s.gy_dps) ||
                !parseFloat(cols[11], s.gz_dps) ||
                !parseFloat(cols[12], s.temp_c)) {
                continue;
            }
            imus.push_back(s);
        }
    }

    std::sort(imus.begin(), imus.end(), [](const slam::ImuSample &a, const slam::ImuSample &b) {
        return a.timestamp_ms < b.timestamp_ms;
    });

    ReplayData data;
    data.imu_count = imus.size();
    data.frames.reserve(scans.size());

    float yaw_rad = 0.0f;
    bool has_yaw = false;
    long long last_imu_ts = 0;
    std::size_t imu_idx = 0;

    for (const auto &entry : scans) {
        ReplayFrame frame;
        frame.scan = entry.second;
        if (frame.scan.points.empty()) continue;

        while (imu_idx < imus.size() && imus[imu_idx].timestamp_ms <= frame.scan.timestamp_ms) {
            const auto &s = imus[imu_idx];
            if (has_yaw) {
                const float dt = static_cast<float>(s.timestamp_ms - last_imu_ts) / 1000.0f;
                if (dt > 0.0f && dt < 1.0f) {
                    yaw_rad = normalizeAngle(yaw_rad + (s.gz_dps * slam::PI_F / 180.0f) * dt);
                }
            }
            last_imu_ts = s.timestamp_ms;
            has_yaw = true;
            imu_idx++;
        }

        frame.yaw_rad = yaw_rad;
        frame.has_yaw = has_yaw;
        frame.imu_yaw_timestamp_ms = last_imu_ts;
        data.frames.push_back(std::move(frame));
    }

    return data;
}

}
