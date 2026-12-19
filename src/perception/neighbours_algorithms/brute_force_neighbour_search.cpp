#include "moving_robot/perception/neighbours_algorithms/brute_force_neighbour_search.hpp"

#include <cmath>

namespace moving_robot::perception {

void BruteForceNeighbourSearch::prepare(std::span<const Point2D> points) {
    points_ = points;
}

std::vector<std::size_t> BruteForceNeighbourSearch::find_neighbours(
    std::size_t query_index, SearchCriteria criteria
) const {
    const Radius* radius = std::get_if<Radius>(&criteria);
    if (!radius) {
        return {};
    }

    const Point2D& query = points_[query_index];
    std::vector<std::size_t> neighbours;
    for (std::size_t index = 0; index < points_.size(); ++index) {
        const Point2D& point = points_[index];
        if (std::hypot(point.x - query.x, point.y - query.y) <= radius->value) {
            neighbours.push_back(index);
        }
    }
    return neighbours;
}

}  // namespace moving_robot::perception
