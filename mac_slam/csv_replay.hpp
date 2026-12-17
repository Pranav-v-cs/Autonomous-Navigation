#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "../common/types.hpp"

namespace mac {

struct ReplayFrame {
    slam::ScanRecord scan;
    long long imu_yaw_timestamp_ms = 0;
    float yaw_rad = 0.0f;
    bool has_yaw = false;
};

struct ReplayData {
    std::vector<ReplayFrame> frames;
    std::size_t imu_count = 0;
};

ReplayData loadReplayCsv(const std::string &path);

}
