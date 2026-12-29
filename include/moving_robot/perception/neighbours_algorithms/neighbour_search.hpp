#pragma once

#include <cstddef>
#include <optional>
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

struct NearestNeighbour {
    std::size_t point_index;
    double distance_m;
};

class NeighbourSearch {
    public:
        virtual ~NeighbourSearch() = default;

        // Replace the current cloud and any derived search state.
        // Keep the finite points alive and unchanged through the last query.
        virtual void prepare(std::span<const Point2D> points) = 0;

        // Query and result indices refer to the current cloud in its original order.
        // Call prepare() before querying and use an index in that cloud.
        virtual std::vector<std::size_t> find_neighbours(std::size_t query_index, SearchCriteria criteria) const = 0;

        // Call prepare() before querying. The finite query may be anywhere, including on a target point.
        // An empty target returns std::nullopt. Ties use the lowest index in the original target order.
        // The result gives the Euclidean distance in metres, or positive infinity beyond double range.
        virtual std::optional<NearestNeighbour> find_nearest_neighbour(const Point2D& query) const = 0;
};

}  // namespace moving_robot::perception
