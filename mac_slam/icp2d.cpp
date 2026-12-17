#include "icp2d.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <limits>

namespace mac {

namespace {

struct Correspondence {
    Eigen::Vector2f src;
    Eigen::Vector2f tgt;
};

float sqr(float v) {
    return v * v;
}

Correspondence makePair(const slam::LidarPoint &s, const slam::LidarPoint &t) {
    Correspondence c;
    c.src = Eigen::Vector2f(s.x, s.y);
    c.tgt = Eigen::Vector2f(t.x, t.y);
    return c;
}

std::vector<Correspondence> findCorrespondences(const std::vector<slam::LidarPoint> &source,
                                                const std::vector<slam::LidarPoint> &target,
                                                float max_dist) {
    std::vector<Correspondence> out;
    out.reserve(source.size());
    const float max_dist_sq = max_dist * max_dist;

    for (const auto &s : source) {
        float best = std::numeric_limits<float>::max();
        std::size_t best_idx = 0;
        bool found = false;

        for (std::size_t i = 0; i < target.size(); i++) {
            const float d = sqr(s.x - target[i].x) + sqr(s.y - target[i].y);
            if (d < best) {
                best = d;
                best_idx = i;
                found = true;
            }
        }

        if (found && best <= max_dist_sq) {
            out.push_back(makePair(s, target[best_idx]));
        }
    }

    return out;
}

IcpResult solveIcp(const std::vector<slam::LidarPoint> &source,
                   const std::vector<slam::LidarPoint> &target,
                   const Pose2D &initial_guess,
                   const IcpConfig &config) {
    IcpResult result;
    result.pose = initial_guess;

    if (source.empty() || target.empty()) {
        return result;
    }

    Pose2D pose = initial_guess;
    for (std::size_t iter = 0; iter < config.max_iterations; iter++) {
        std::vector<slam::LidarPoint> transformed = transformScan(source, pose);
        std::vector<Correspondence> corr = findCorrespondences(transformed, target, config.max_correspondence_dist);
        result.iterations = iter + 1;
        result.correspondences = corr.size();

        if (corr.size() < 3) {
            break;
        }

        Eigen::Vector2f src_mean = Eigen::Vector2f::Zero();
        Eigen::Vector2f tgt_mean = Eigen::Vector2f::Zero();
        for (const auto &c : corr) {
            src_mean += c.src;
            tgt_mean += c.tgt;
        }
        src_mean /= static_cast<float>(corr.size());
        tgt_mean /= static_cast<float>(corr.size());

        Eigen::Matrix2f W = Eigen::Matrix2f::Zero();
        double mse = 0.0;
        for (const auto &c : corr) {
            const Eigen::Vector2f ps = c.src - src_mean;
            const Eigen::Vector2f pt = c.tgt - tgt_mean;
            W += pt * ps.transpose();
            mse += static_cast<double>((c.src - c.tgt).squaredNorm());
        }
        result.rmse = static_cast<float>(std::sqrt(mse / static_cast<double>(corr.size())));

        Eigen::JacobiSVD<Eigen::Matrix2f> svd(W, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix2f R = svd.matrixU() * svd.matrixV().transpose();
        if (R.determinant() < 0.0f) {
            Eigen::Matrix2f U = svd.matrixU();
            U.col(1) *= -1.0f;
            R = U * svd.matrixV().transpose();
        }

        const Eigen::Vector2f t = tgt_mean - R * src_mean;
        const float dtheta = std::atan2(R(1, 0), R(0, 0));
        const float dx = t.x();
        const float dy = t.y();

        pose.theta = normalizeAngle(pose.theta + dtheta);
        pose.x += dx;
        pose.y += dy;

        if (std::abs(dx) < config.min_delta && std::abs(dy) < config.min_delta && std::abs(dtheta) < config.min_delta) {
            result.converged = true;
            break;
        }
    }

    result.pose = pose;
    if (result.correspondences == 0) {
        std::vector<slam::LidarPoint> transformed = transformScan(source, pose);
        std::vector<Correspondence> corr = findCorrespondences(transformed, target, config.max_correspondence_dist);
        result.correspondences = corr.size();
        if (!corr.empty()) {
            double mse = 0.0;
            for (const auto &c : corr) mse += static_cast<double>((c.src - c.tgt).squaredNorm());
            result.rmse = static_cast<float>(std::sqrt(mse / static_cast<double>(corr.size())));
        }
    }
    return result;
}

} // namespace

float normalizeAngle(float a) {
    while (a > slam::PI_F) a -= 2.0f * slam::PI_F;
    while (a < -slam::PI_F) a += 2.0f * slam::PI_F;
    return a;
}

Pose2D composePose(const Pose2D &a, const Pose2D &b) {
    Pose2D out;
    const float c = std::cos(a.theta);
    const float s = std::sin(a.theta);
    out.x = a.x + c * b.x - s * b.y;
    out.y = a.y + s * b.x + c * b.y;
    out.theta = normalizeAngle(a.theta + b.theta);
    return out;
}

slam::LidarPoint transformPoint(const slam::LidarPoint &p, const Pose2D &pose) {
    slam::LidarPoint out = p;
    const float c = std::cos(pose.theta);
    const float s = std::sin(pose.theta);
    out.x = pose.x + c * p.x - s * p.y;
    out.y = pose.y + s * p.x + c * p.y;
    return out;
}

std::vector<slam::LidarPoint> transformScan(const std::vector<slam::LidarPoint> &scan, const Pose2D &pose) {
    std::vector<slam::LidarPoint> out;
    out.reserve(scan.size());
    for (const auto &p : scan) out.push_back(transformPoint(p, pose));
    return out;
}

IcpResult alignScanToScan(const std::vector<slam::LidarPoint> &source,
                          const std::vector<slam::LidarPoint> &target,
                          const Pose2D &initial_guess,
                          const IcpConfig &config) {
    return solveIcp(source, target, initial_guess, config);
}

IcpResult alignScanToSubmap(const std::vector<slam::LidarPoint> &source,
                            const std::vector<slam::LidarPoint> &submap,
                            const Pose2D &initial_guess,
                            const IcpConfig &config) {
    return solveIcp(source, submap, initial_guess, config);
}

}
