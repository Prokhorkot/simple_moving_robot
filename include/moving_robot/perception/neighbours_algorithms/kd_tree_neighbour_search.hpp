#pragma once

#include "moving_robot/perception/neighbours_algorithms/neighbour_search.hpp"

namespace moving_robot::perception {

class KdTreeNeighbourSearch final : public NeighbourSearch {
    public:
        void prepare(std::span<const Point2D> points) override;

        // Radius results include the boundary and are sorted by input index. KNearest returns an empty result.
        std::vector<std::size_t> find_neighbours(std::size_t query_index, SearchCriteria criteria) const override;

        std::optional<NearestNeighbour> find_nearest_neighbour(const Point2D& query) const override;

    private:
        struct Node {
            std::size_t point_index;
            Point2D lower{};
            Point2D upper{};
        };

        // Each subtree occupies a contiguous span with its root at the median.
        static void build(std::span<Node> nodes, std::span<const Point2D> points, std::size_t axis);
        void collect_neighbours(
            std::span<const Node> nodes, const Point2D& query, double radius, std::vector<std::size_t>& neighbours
        ) const;
        template<typename Distance>
        static Distance distance_to_bounds(std::span<const Node> nodes, const Point2D& query);
        void search_nearest(
            std::span<const Node> nodes, const Point2D& query, long double lower_bound,
            std::size_t& best_index, long double& best_distance
        ) const;

        std::span<const Point2D> points_;
        std::vector<Node> nodes_;
};

}  // namespace moving_robot::perception
