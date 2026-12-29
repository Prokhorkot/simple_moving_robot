#pragma once

#include <optional>
#include <span>

#include "moving_robot/perception/neighbours_algorithms/neighbour_search.hpp"
#include "moving_robot/perception/point_2d.hpp"

namespace moving_robot::perception {

class BruteForceNeighbourSearch final : public NeighbourSearch {
    public:
        void prepare(std::span<const Point2D> points) override;

        // Return indices in input order. Radius includes the boundary and the query point.
        // Radius values are in meters and must be finite and positive.
        // KNearest currently returns an empty result.
        std::vector<std::size_t> find_neighbours(std::size_t query_index, SearchCriteria criteria) const override;

        std::optional<NearestNeighbour> find_nearest_neighbour(const Point2D& query) const override;

    private:
        std::span<const Point2D> points_;
};

}  // namespace moving_robot::perception
