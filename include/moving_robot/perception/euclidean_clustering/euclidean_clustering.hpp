#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "moving_robot/perception/point_2d.hpp"

namespace moving_robot::perception {

class EuclideanClustering {
    public:
        using Cluster = std::vector<Point2D>;

        enum class SearchBackend {
            brute_force,
            kd_tree
        };

        // The base tolerance is in meters and must be finite and positive. The minimum size must be at least one.
        // The fixed angle increment is in radians. A zero increment or alpha disables adaptation.
        EuclideanClustering(
            double cluster_tolerance, std::size_t minimum_size, double delta_theta = 0.0,
            double alpha = 1.5
        );

        double search_radius(const Point2D& point) const;

        // Points are in meters relative to the sensor. Skip non-finite points and return components in BFS order.
        std::vector<Cluster> cluster(std::span<const Point2D> points) const;
        std::vector<Cluster> cluster(std::span<const Point2D> points, SearchBackend backend) const;

    private:
        double cluster_tolerance_;
        std::size_t minimum_size_;
        double angular_spacing_scale_;
};

}  // namespace moving_robot::perception
