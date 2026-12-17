#pragma once

#include <cstddef>
#include <fstream>
#include <mutex>
#include <string>

#include "types.hpp"

namespace slam {

class CsvLog {
public:
    CsvLog() = default;

    bool open(const std::string &path) {
        std::lock_guard<std::mutex> lock(mtx_);
        out_.close();
        out_.open(path);
        header_written_ = false;
        return out_.is_open();
    }

    void close() {
        std::lock_guard<std::mutex> lock(mtx_);
        if (out_.is_open()) {
            out_.flush();
            out_.close();
        }
        header_written_ = false;
    }

    bool isOpen() {
        std::lock_guard<std::mutex> lock(mtx_);
        return out_.is_open();
    }

    void writeHeaderIfNeeded() {
        std::lock_guard<std::mutex> lock(mtx_);
        writeHeaderIfNeededLocked();
    }

    void writeLidar(const LidarPoint &p) {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!out_.is_open()) return;
        writeHeaderIfNeededLocked();
        out_ << p.timestamp_ms << ",lidar," << p.scan_id << ","
             << p.angle_rad << "," << p.dist_m << "," << p.quality
             << ",,,,,,,\n";
    }

    void writeImu(const ImuSample &s) {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!out_.is_open()) return;
        writeHeaderIfNeededLocked();
        out_ << s.timestamp_ms << ",imu,,"
             << ",,," // angle_rad,dist_m,quality
             << s.ax_g << "," << s.ay_g << "," << s.az_g << ","
             << s.gx_dps << "," << s.gy_dps << "," << s.gz_dps << ","
             << s.temp_c << "\n";
    }

    void flush() {
        std::lock_guard<std::mutex> lock(mtx_);
        if (out_.is_open()) out_.flush();
    }

private:
    void writeHeaderIfNeededLocked() {
        if (!out_.is_open() || header_written_) return;
        out_ << "timestamp_ms,sensor,scan_id,angle_rad,dist_m,quality,"
                "ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_c\n";
        header_written_ = true;
    }

    std::ofstream out_;
    std::mutex mtx_;
    bool header_written_ = false;
};

} // namespace slam
