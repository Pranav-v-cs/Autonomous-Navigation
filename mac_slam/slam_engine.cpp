#include "slam_engine.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace mac {

namespace {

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

std::vector<slam::LidarPoint> voxelDownsample(const std::vector<slam::LidarPoint> &scan) {
    if (scan.empty()) return {};

    std::unordered_map<CellKey, VoxelAcc, CellHash> cells;
    cells.reserve(scan.size());

    for (const auto &pt : scan) {
        CellKey key{
            static_cast<int>(std::floor(pt.x / slam::VOXEL_CELL_SIZE)),
            static_cast<int>(std::floor(pt.y / slam::VOXEL_CELL_SIZE))};
        auto &acc = cells[key];
        if (acc.count == 0) acc.rep = &pt;
        acc.sum_x += pt.x;
        acc.sum_y += pt.y;
        acc.count += 1;
    }

    std::vector<slam::LidarPoint> out;
    out.reserve(cells.size());
    for (const auto &entry : cells) {
        const auto &acc = entry.second;
        slam::LidarPoint p = *acc.rep;
        p.x = acc.sum_x / static_cast<float>(acc.count);
        p.y = acc.sum_y / static_cast<float>(acc.count);
        out.push_back(p);
    }
    return out;
}

} // namespace

SlamEngine::SlamEngine(const SlamConfig &config) : config_(config) {
    reset();
}

void SlamEngine::reset() {
    state_ = SlamState();
    last_scan_world_.clear();
    recent_world_scans_.clear();
    reference_yaw_rad_ = 0.0f;
    has_reference_yaw_ = false;
    last_scan_yaw_rad_ = 0.0f;
}

void SlamEngine::processImu(const slam::ImuSample &sample) {
    if (state_.has_yaw) {
        const float dt = static_cast<float>(sample.timestamp_ms - state_.last_imu_timestamp_ms) / 1000.0f;
        if (dt > 0.0f && dt < 1.0f) {
            state_.yaw_rad = normalizeAngle(state_.yaw_rad + (sample.gz_dps * slam::PI_F / 180.0f) * dt);
        }
    }
    state_.last_imu_timestamp_ms = sample.timestamp_ms;
    state_.has_yaw = true;
}

void SlamEngine::processScan(const slam::ScanRecord &scan) {
    if (scan.points.empty()) return;

    std::vector<slam::LidarPoint> current_scan = voxelDownsample(scan.points);
    if (current_scan.empty()) return;

    if (!state_.has_yaw) {
        state_.has_yaw = true;
        state_.yaw_rad = 0.0f;
        state_.last_imu_timestamp_ms = scan.timestamp_ms;
    }

    if (!has_reference_yaw_) {
        reference_yaw_rad_ = state_.yaw_rad;
        last_scan_yaw_rad_ = state_.yaw_rad;
        has_reference_yaw_ = true;
    }

    if (state_.processed_scans == 0) {
        state_.pose = Pose2D{0.0f, 0.0f, 0.0f};
        state_.current_scan_world = transformScan(current_scan, state_.pose);
        state_.trajectory.push_back(state_.pose);
        last_scan_world_ = state_.current_scan_world;
        recent_world_scans_.clear();
        recent_world_scans_.push_back(state_.current_scan_world);
        rebuildSubmap();
        state_.last_icp = IcpResult{};
        state_.processed_scans = 1;
        last_scan_yaw_rad_ = state_.yaw_rad;
        return;
    }

    Pose2D initial = state_.pose;
    if (config_.mode == IcpMode::ScanToScan) {
        initial.theta = normalizeAngle(state_.pose.theta + (state_.yaw_rad - last_scan_yaw_rad_));
    } else {
        initial.theta = normalizeAngle(state_.yaw_rad - reference_yaw_rad_);
    }

    IcpResult result;
    if (config_.mode == IcpMode::ScanToScan) {
        result = alignScanToScan(current_scan, last_scan_world_, initial, config_.icp);
    } else {
        result = alignScanToSubmap(current_scan, state_.submap, initial, config_.icp);
    }

    state_.pose = result.pose;
    state_.current_scan_world = transformScan(current_scan, state_.pose);
    state_.trajectory.push_back(state_.pose);
    state_.last_icp = result;
    state_.processed_scans += 1;
    last_scan_world_ = state_.current_scan_world;
    last_scan_yaw_rad_ = state_.yaw_rad;

    recent_world_scans_.push_back(state_.current_scan_world);
    if (recent_world_scans_.size() > config_.submap_scan_count) {
        recent_world_scans_.erase(recent_world_scans_.begin());
    }
    rebuildSubmap();
}

const SlamState &SlamEngine::state() const {
    return state_;
}

const SlamConfig &SlamEngine::config() const {
    return config_;
}

void SlamEngine::setMode(IcpMode mode) {
    config_.mode = mode;
}

const char *SlamEngine::modeName(IcpMode mode) {
    return mode == IcpMode::ScanToScan ? "scan-to-scan" : "scan-to-submap";
}

void SlamEngine::rebuildSubmap() {
    std::vector<slam::LidarPoint> merged;
    std::size_t total = 0;
    for (const auto &s : recent_world_scans_) total += s.size();
    merged.reserve(total);
    for (const auto &s : recent_world_scans_) {
        merged.insert(merged.end(), s.begin(), s.end());
    }
    state_.submap = voxelDownsample(merged);
}

}
