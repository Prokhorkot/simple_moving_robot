#pragma once

#include <cmath>
#include <limits>

#include "moving_robot/perception/neighbours_algorithms/neighbour_search.hpp"

namespace moving_robot::perception::detail {

inline long double point_distance(const Point2D& point, const Point2D& query) {
    const long double dx = static_cast<long double>(point.x) - query.x;
    const long double dy = static_cast<long double>(point.y) - query.y;
    return std::hypot(dx, dy);
}

inline NearestNeighbour make_nearest_neighbour(std::size_t point_index, long double distance) {
    const double distance_m = distance > std::numeric_limits<double>::max()
        ? std::numeric_limits<double>::infinity()
        : static_cast<double>(distance);
    return NearestNeighbour{point_index, distance_m};
}

}  // namespace moving_robot::perception::detail
