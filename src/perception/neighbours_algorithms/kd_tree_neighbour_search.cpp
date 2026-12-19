#include "moving_robot/perception/neighbours_algorithms/kd_tree_neighbour_search.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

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
    const double dx = std::max({root.lower.x - query.x, 0.0, query.x - root.upper.x});
    const double dy = std::max({root.lower.y - query.y, 0.0, query.y - root.upper.y});
    if (std::hypot(dx, dy) > radius) {
        return;
    }

    const Point2D& point = points_[root.point_index];
    if (std::hypot(point.x - query.x, point.y - query.y) <= radius) {
        neighbours.push_back(root.point_index);
    }
    collect_neighbours(nodes.first(median), query, radius, neighbours);
    collect_neighbours(nodes.subspan(median + 1), query, radius, neighbours);
}

}  // namespace moving_robot::perception
