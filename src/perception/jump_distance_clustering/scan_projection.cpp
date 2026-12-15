#include "moving_robot/perception/jump_distance_clustering/scan_projection.hpp"

#include <cmath>
#include <cstddef>

namespace moving_robot::perception {

std::vector<std::optional<Point2D>> project_scan(
    std::span<const float> ranges, double angle_min_rad, double angle_increment_rad,
    double range_min_m, double range_max_m
) {
    std::vector<std::optional<Point2D>> beams(ranges.size());
    for (std::size_t i = 0; i < ranges.size(); ++i) {
        const double range_m = ranges[i];
        if (!std::isfinite(range_m) || range_m < range_min_m || range_m > range_max_m) {
            continue;
        }
        const double angle_rad = angle_min_rad + static_cast<double>(i) * angle_increment_rad;
        beams[i] = Point2D{range_m * std::cos(angle_rad), range_m * std::sin(angle_rad)};
    }
    return beams;
}

}  // namespace moving_robot::perception
