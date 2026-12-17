#pragma once

#include <cstddef>
#include <utility>
#include <vector>

#include "../common/types.hpp"

namespace mac {

struct Pose2D {
    float x = 0.0f;
    float y = 0.0f;
    float theta = 0.0f;
};

struct IcpResult {
    Pose2D pose;
    float rmse = 0.0f;
    std::size_t iterations = 0;
    std::size_t correspondences = 0;
    bool converged = false;
};

struct IcpConfig {
    std::size_t max_iterations = 30;
    float max_correspondence_dist = 0.5f;
    float min_delta = 1e-4f;
};

float normalizeAngle(float a);
Pose2D composePose(const Pose2D &a, const Pose2D &b);
slam::LidarPoint transformPoint(const slam::LidarPoint &p, const Pose2D &pose);
std::vector<slam::LidarPoint> transformScan(const std::vector<slam::LidarPoint> &scan, const Pose2D &pose);

IcpResult alignScanToScan(const std::vector<slam::LidarPoint> &source,
                          const std::vector<slam::LidarPoint> &target,
                          const Pose2D &initial_guess,
                          const IcpConfig &config);

IcpResult alignScanToSubmap(const std::vector<slam::LidarPoint> &source,
                            const std::vector<slam::LidarPoint> &submap,
                            const Pose2D &initial_guess,
                            const IcpConfig &config);

}
