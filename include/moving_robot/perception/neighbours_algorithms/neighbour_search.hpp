#pragma once

#include <cstddef>
#include <span>
#include <variant>
#include <vector>

#include "moving_robot/perception/point_2d.hpp"

namespace moving_robot::perception {

struct Radius {
    double value;
};

struct KNearest {
    std::size_t value;
};

using SearchCriteria = std::variant<Radius, KNearest>;

class NeighbourSearch {
    public:
        virtual ~NeighbourSearch() = default;

        // Replace the current cloud and any derived search state.
        // Keep the finite points alive and unchanged through the last query.
        virtual void prepare(std::span<const Point2D> points) = 0;

        // Query and result indices refer to the current cloud in its original order.
        // Call prepare() before querying and use an index in that cloud.
        virtual std::vector<std::size_t> find_neighbours(std::size_t query_index, SearchCriteria criteria) const = 0;
};

}  // namespace moving_robot::perception
