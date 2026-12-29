#include "moving_robot/perception/neighbours_algorithms/kd_tree_neighbour_search.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "nearest_neighbour_distance.hpp"

namespace moving_robot::perception {

void KdTreeNeighbourSearch::prepare(std::span<const Point2D> points) {
    std::vector<Node> nodes;
    nodes.reserve(points.size());
    for (std::size_t index = 0; index < points.size(); ++index) {
        nodes.push_back(Node{index});
    }

    build(nodes, points, 0);
    nodes_ = std::move(nodes);
    points_ = points;
}

void KdTreeNeighbourSearch::build(std::span<Node> nodes, std::span<const Point2D> points, std::size_t axis) {
    if (nodes.empty()) {
        return;
    }

    const std::size_t median = nodes.size() / 2;
    const auto coordinate = axis == 0 ? &Point2D::x : &Point2D::y;
    std::ranges::nth_element(nodes, nodes.begin() + median,
        [points, coordinate](const Node& first, const Node& second) {
            return points[first.point_index].*coordinate < points[second.point_index].*coordinate;
        });

    Node& root = nodes[median];
    root.lower = points[root.point_index];
    root.upper = root.lower;
    for (const auto child : {nodes.first(median), nodes.subspan(median + 1)}) {
        if (child.empty()) {
            continue;
        }
        build(child, points, 1 - axis);
        const Node& child_root = child[child.size() / 2];
        root.lower.x = std::min(root.lower.x, child_root.lower.x);
        root.lower.y = std::min(root.lower.y, child_root.lower.y);
        root.upper.x = std::max(root.upper.x, child_root.upper.x);
        root.upper.y = std::max(root.upper.y, child_root.upper.y);
    }
}

std::vector<std::size_t> KdTreeNeighbourSearch::find_neighbours(
    std::size_t query_index, SearchCriteria criteria
) const {
    std::vector<std::size_t> neighbours;
    if (const Radius* radius = std::get_if<Radius>(&criteria); radius && !nodes_.empty()) {
        collect_neighbours(nodes_, points_[query_index], radius->value, neighbours);
        std::ranges::sort(neighbours);
    }
    return neighbours;
}

void KdTreeNeighbourSearch::collect_neighbours(
    std::span<const Node> nodes, const Point2D& query, double radius, std::vector<std::size_t>& neighbours
) const {
    if (nodes.empty()) {
        return;
    }

    const std::size_t median = nodes.size() / 2;
    const Node& root = nodes[median];
    if (distance_to_bounds<double>(nodes, query) > radius) {
        return;
    }

    const Point2D& point = points_[root.point_index];
    if (std::hypot(point.x - query.x, point.y - query.y) <= radius) {
        neighbours.push_back(root.point_index);
    }
    collect_neighbours(nodes.first(median), query, radius, neighbours);
    collect_neighbours(nodes.subspan(median + 1), query, radius, neighbours);
}

std::optional<NearestNeighbour> KdTreeNeighbourSearch::find_nearest_neighbour(const Point2D& query) const {
    if (nodes_.empty()) {
        return std::nullopt;
    }

    std::size_t best_index = 0;
    long double best_distance = std::numeric_limits<long double>::infinity();
    search_nearest(nodes_, query, 0.0L, best_index, best_distance);
    return detail::make_nearest_neighbour(best_index, best_distance);
}

template<typename Distance>
Distance KdTreeNeighbourSearch::distance_to_bounds(std::span<const Node> nodes, const Point2D& query) {
    if (nodes.empty()) {
        return std::numeric_limits<Distance>::infinity();
    }

    const Node& root = nodes[nodes.size() / 2];
    const Distance x = query.x;
    const Distance y = query.y;
    const Distance dx = std::max({root.lower.x - x, Distance{0}, x - root.upper.x});
    const Distance dy = std::max({root.lower.y - y, Distance{0}, y - root.upper.y});
    return std::hypot(dx, dy);
}

void KdTreeNeighbourSearch::search_nearest(
    std::span<const Node> nodes, const Point2D& query, long double lower_bound,
    std::size_t& best_index, long double& best_distance
) const {
    // Equal-distance subtrees can still contain a lower original index.
    if (nodes.empty() || lower_bound > best_distance) {
        return;
    }

    const std::size_t median = nodes.size() / 2;
    const std::size_t index = nodes[median].point_index;
    const long double distance = detail::point_distance(points_[index], query);
    if (distance < best_distance || (distance == best_distance && index < best_index)) {
        best_index = index;
        best_distance = distance;
    }

    auto first = nodes.first(median);
    auto second = nodes.subspan(median + 1);
    long double first_bound = distance_to_bounds<long double>(first, query);
    long double second_bound = distance_to_bounds<long double>(second, query);
    if (second_bound < first_bound) {
        std::swap(first, second);
        std::swap(first_bound, second_bound);
    }
    search_nearest(first, query, first_bound, best_index, best_distance);
    search_nearest(second, query, second_bound, best_index, best_distance);
}

}  // namespace moving_robot::perception
