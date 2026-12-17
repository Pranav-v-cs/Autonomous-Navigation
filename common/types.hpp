#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace slam {

constexpr float PI_F = 3.14159265358979323846f;
constexpr float MIN_DIST_M = 0.15f;
constexpr float MAX_DIST_M = 6.0f;
constexpr float FILTER_START_DEG = 135.0f;
constexpr float FILTER_END_DEG = 225.0f;
constexpr float VOXEL_CELL_SIZE = 0.05f;
constexpr std::uint32_t DEFAULT_BAUDRATE = 115200;

struct LidarPoint {
    std::size_t scan_id = 0;
    long long timestamp_ms = 0;
    float angle_rad = 0.0f;
    float dist_m = 0.0f;
    float x = 0.0f;
    float y = 0.0f;
    int quality = 0;

    LidarPoint() = default;

    LidarPoint(std::size_t scan_id_, long long timestamp_ms_, float angle_rad_, float dist_m_, int quality_ = 0)
        : scan_id(scan_id_), timestamp_ms(timestamp_ms_), angle_rad(angle_rad_), dist_m(dist_m_), quality(quality_) {
        x = std::cos(angle_rad) * dist_m;
        y = std::sin(angle_rad) * dist_m;
    }
};

struct ImuSample {
    long long timestamp_ms = 0;
    float ax_g = 0.0f;
    float ay_g = 0.0f;
    float az_g = 0.0f;
    float gx_dps = 0.0f;
    float gy_dps = 0.0f;
    float gz_dps = 0.0f;
    float temp_c = 0.0f;
};

struct ScanRecord {
    std::size_t scan_id = 0;
    long long timestamp_ms = 0;
    std::vector<LidarPoint> points;
};

inline bool passRangeAndSector(float dist_m, float angle_deg) {
    return dist_m > MIN_DIST_M && dist_m < MAX_DIST_M &&
           (angle_deg < FILTER_START_DEG || angle_deg > FILTER_END_DEG);
}

inline float degToRad(float deg) {
    return deg * PI_F / 180.0f;
}

} // namespace slam
