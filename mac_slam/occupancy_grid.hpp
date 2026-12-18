#pragma once

#include <cstdint>
#include <vector>

#include "../common/types.hpp"
#include "icp2d.hpp"

namespace mac {

struct GridCell {
    int x = 0;
    int y = 0;
};

class OccupancyGrid {
public:
    OccupancyGrid(float width_m = 20.0f, float height_m = 20.0f, float resolution_m = 0.05f,
                  float origin_x_m = -10.0f, float origin_y_m = -10.0f);

    void reset();
    void update(const Pose2D &robot_pose, const std::vector<slam::LidarPoint> &world_scan);

    bool worldToCell(float x, float y, GridCell &cell) const;
    int width() const;
    int height() const;
    float resolution() const;
    float originX() const;
    float originY() const;
    float logOdds(int x, int y) const;

private:
    bool inside(int x, int y) const;
    void updateCell(int x, int y, float delta);
    void traceRay(int x0, int y0, int x1, int y1);

    int width_ = 0;
    int height_ = 0;
    float resolution_m_ = 0.05f;
    float origin_x_m_ = 0.0f;
    float origin_y_m_ = 0.0f;
    float l_occ_ = 0.85f;
    float l_free_ = -0.4f;
    float l_min_ = -4.0f;
    float l_max_ = 4.0f;
    std::vector<float> log_odds_;
};

} // namespace mac
