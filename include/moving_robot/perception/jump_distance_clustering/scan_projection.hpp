#pragma once

#include <optional>
#include <span>
#include <vector>

#include "moving_robot/perception/jump_distance_clustering/jump_distance_clustering.hpp"

namespace moving_robot::perception {

// Angle and range metadata must be finite. Range bounds are inclusive.
std::vector<std::optional<Point2D>> project_scan(
    std::span<const float> ranges, double angle_min_rad, double angle_increment_rad,
    double range_min_m, double range_max_m
);

}  // namespace moving_robot::perception
