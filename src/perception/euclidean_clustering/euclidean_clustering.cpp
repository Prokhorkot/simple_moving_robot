#include "moving_robot/perception/euclidean_clustering/euclidean_clustering.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

#include "moving_robot/perception/neighbours_algorithms/brute_force_neighbour_search.hpp"
#include "moving_robot/perception/neighbours_algorithms/kd_tree_neighbour_search.hpp"

namespace moving_robot::perception {

EuclideanClustering::EuclideanClustering(
    double cluster_tolerance, std::size_t minimum_size, double delta_theta, double alpha
)
    : cluster_tolerance_{cluster_tolerance},
      minimum_size_{minimum_size},
      angular_spacing_scale_{std::abs(delta_theta) * alpha} {
    if (!std::isfinite(cluster_tolerance_) || cluster_tolerance_ <= 0.0) {
        throw std::invalid_argument("cluster_tolerance must be finite and positive");
    }
    if (minimum_size_ == 0) {
        throw std::invalid_argument("minimum_size must be at least one");
    }
    if (!std::isfinite(delta_theta)) {
        throw std::invalid_argument("delta_theta must be finite");
    }
    if (!std::isfinite(alpha) || alpha < 0.0) {
        throw std::invalid_argument("alpha must be finite and nonnegative");
    }
}

double EuclideanClustering::search_radius(const Point2D& point) const {
    double radius = cluster_tolerance_;
    if (angular_spacing_scale_ != 0.0 && (point.x != 0.0 || point.y != 0.0)) {
        const double range = std::hypot(point.x, point.y);
        const double adaptive_radius = cluster_tolerance_ + angular_spacing_scale_ * range;
        radius = std::min(adaptive_radius, std::numeric_limits<double>::max());
    }
    return radius;
}

std::vector<EuclideanClustering::Cluster> EuclideanClustering::cluster(std::span<const Point2D> points) const {
    return cluster(points, SearchBackend::kd_tree);
}

std::vector<EuclideanClustering::Cluster> EuclideanClustering::cluster(
    std::span<const Point2D> points, SearchBackend backend
) const {
    std::vector<Point2D> eligible_points;
    std::vector<double> search_radii;
    for (const Point2D& point : points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
            continue;
        }
        eligible_points.push_back(point);

        search_radii.push_back(search_radius(point));
    }

    BruteForceNeighbourSearch brute_force;
    KdTreeNeighbourSearch kd_tree;
    NeighbourSearch& search = backend == SearchBackend::kd_tree ? static_cast<NeighbourSearch&>(kd_tree) : brute_force;
    search.prepare(eligible_points);
    std::vector<Cluster> clusters;
    std::vector<bool> visited(eligible_points.size(), false);
    for (std::size_t seed_index = 0; seed_index < eligible_points.size(); ++seed_index) {
        if (visited[seed_index]) {
            continue;
        }

        Cluster component;
        std::queue<std::size_t> pending;
        visited[seed_index] = true;
        pending.push(seed_index);

        while (!pending.empty()) {
            const std::size_t query_index = pending.front();
            pending.pop();
            const Point2D& query = eligible_points[query_index];
            component.push_back(query);

            const double query_radius = search_radii[query_index];
            for (const std::size_t neighbor_index : search.find_neighbours(query_index, Radius{query_radius})) {
                if (visited[neighbor_index]) {
                    continue;
                }

                // The search already checked the query radius. A nearer neighbour can impose a smaller radius.
                const double neighbor_radius = search_radii[neighbor_index];
                const Point2D& neighbor = eligible_points[neighbor_index];
                if (neighbor_radius < query_radius &&
                    std::hypot(neighbor.x - query.x, neighbor.y - query.y) > neighbor_radius) {
                    continue;
                }

                visited[neighbor_index] = true;
                pending.push(neighbor_index);
            }
        }

        if (component.size() >= minimum_size_) {
            clusters.push_back(std::move(component));
        }
    }
    return clusters;
}

}  // namespace moving_robot::perception
