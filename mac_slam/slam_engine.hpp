#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "../common/types.hpp"
#include "icp2d.hpp"

namespace mac {

enum class IcpMode {
    ScanToScan,
    ScanToSubmap
};

struct SlamConfig {
    IcpMode mode = IcpMode::ScanToSubmap;
    std::size_t submap_scan_count = 20;
    IcpConfig icp;
};

struct SlamState {
    Pose2D pose;
    std::vector<Pose2D> trajectory;
    std::vector<slam::LidarPoint> current_scan_world;
    std::vector<slam::LidarPoint> submap;
    std::size_t processed_scans = 0;
    float yaw_rad = 0.0f;
    bool has_yaw = false;
    long long last_imu_timestamp_ms = 0;
    IcpResult last_icp;
};

class SlamEngine {
public:
    explicit SlamEngine(const SlamConfig &config = SlamConfig());

    void reset();
    void processImu(const slam::ImuSample &sample);
    void processScan(const slam::ScanRecord &scan);

    const SlamState &state() const;
    const SlamConfig &config() const;
    void setMode(IcpMode mode);

    static const char *modeName(IcpMode mode);

private:
    void appendToSubmap(const std::vector<slam::LidarPoint> &world_scan);
    void rebuildSubmap();

    SlamConfig config_;
    SlamState state_;
    std::vector<slam::LidarPoint> last_scan_world_;
    std::vector<std::vector<slam::LidarPoint>> recent_world_scans_;
    float reference_yaw_rad_ = 0.0f;
    bool has_reference_yaw_ = false;
    float last_scan_yaw_rad_ = 0.0f;
};

}
