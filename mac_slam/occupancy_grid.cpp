#include "occupancy_grid.hpp"

#include <algorithm>
#include <cmath>

namespace mac {

OccupancyGrid::OccupancyGrid(float width_m, float height_m, float resolution_m,
                             float origin_x_m, float origin_y_m)
    : width_(static_cast<int>(width_m / resolution_m)),
      height_(static_cast<int>(height_m / resolution_m)),
      resolution_m_(resolution_m),
      origin_x_m_(origin_x_m),
      origin_y_m_(origin_y_m),
      log_odds_(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_), 0.0f) {
}

void OccupancyGrid::reset() {
    std::fill(log_odds_.begin(), log_odds_.end(), 0.0f);
}

bool OccupancyGrid::worldToCell(float x, float y, GridCell &cell) const {
    cell.x = static_cast<int>(std::floor((x - origin_x_m_) / resolution_m_));
    cell.y = static_cast<int>(std::floor((y - origin_y_m_) / resolution_m_));
    return inside(cell.x, cell.y);
}

int OccupancyGrid::width() const { return width_; }
int OccupancyGrid::height() const { return height_; }
float OccupancyGrid::resolution() const { return resolution_m_; }
float OccupancyGrid::originX() const { return origin_x_m_; }
float OccupancyGrid::originY() const { return origin_y_m_; }

float OccupancyGrid::logOdds(int x, int y) const {
    if (!inside(x, y)) return 0.0f;
    return log_odds_[static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(x)];
}

bool OccupancyGrid::inside(int x, int y) const {
    return x >= 0 && x < width_ && y >= 0 && y < height_;
}

void OccupancyGrid::updateCell(int x, int y, float delta) {
    if (!inside(x, y)) return;
    float &v = log_odds_[static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(x)];
    v = std::clamp(v + delta, l_min_, l_max_);
}

void OccupancyGrid::traceRay(int x0, int y0, int x1, int y1) {
    int dx = std::abs(x1 - x0);
    int sx = x0 < x1 ? 1 : -1;
    int dy = -std::abs(y1 - y0);
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    int x = x0;
    int y = y0;

    while (true) {
        if (x == x1 && y == y1) {
            break;
        }
        updateCell(x, y, l_free_);
        const int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y += sy;
        }
    }
}

void OccupancyGrid::update(const Pose2D &robot_pose, const std::vector<slam::LidarPoint> &world_scan) {
    GridCell robot;
    if (!worldToCell(robot_pose.x, robot_pose.y, robot)) {
        return;
    }

    for (const auto &pt : world_scan) {
        GridCell hit;
        if (!worldToCell(pt.x, pt.y, hit)) {
            continue;
        }
        traceRay(robot.x, robot.y, hit.x, hit.y);
        updateCell(hit.x, hit.y, l_occ_);
    }
}

} // namespace mac
