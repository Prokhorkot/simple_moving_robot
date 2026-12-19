#include "moving_robot/perception/clustering_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "moving_robot/perception/jump_distance_clustering/scan_projection.hpp"

namespace moving_robot::perception {

namespace {
    using Marker = visualization_msgs::msg::Marker;

    constexpr char marker_namespace[] = "euclidean_clusters";
    constexpr double box_line_width_m = 0.04;
    constexpr double collapsed_extent_half_width_m = 0.04;

    geometry_msgs::msg::Point box_corner(double x, double y) {
        geometry_msgs::msg::Point corner;
        corner.x = x;
        corner.y = y;
        return corner;
    }

    void set_cluster_outline(Marker& marker, std::span<const Point2D> cluster) {
        Point2D lower = cluster.front();
        Point2D upper = lower;
        for (const Point2D& point : cluster.subspan(1)) {
            lower.x = std::min(lower.x, point.x);
            lower.y = std::min(lower.y, point.y);
            upper.x = std::max(upper.x, point.x);
            upper.y = std::max(upper.y, point.y);
        }

        // Give collapsed dimensions enough room to show a box outline.
        if (lower.x == upper.x) {
            lower.x -= collapsed_extent_half_width_m;
            upper.x += collapsed_extent_half_width_m;
        }
        if (lower.y == upper.y) {
            lower.y -= collapsed_extent_half_width_m;
            upper.y += collapsed_extent_half_width_m;
        }

        const auto first = box_corner(lower.x, lower.y);
        marker.points = {
            first, box_corner(upper.x, lower.y), box_corner(upper.x, upper.y), box_corner(lower.x, upper.y), first
        };
    }
}

ClusteringNode::ClusteringNode(const std::string& robot_namespace)
    : rclcpp::Node("clustering", robot_namespace, rclcpp::NodeOptions{}.use_global_arguments(false)) {
    cluster_markers_publisher_ = create_publisher<MarkerArray>("cluster_markers", rclcpp::QoS(1).reliable());
    scan_subscription_ = create_subscription<LaserScan>(
        "scan", rclcpp::SensorDataQoS(), std::bind(&ClusteringNode::handle_scan, this, std::placeholders::_1));
}

void ClusteringNode::handle_scan(LaserScan::ConstSharedPtr scan) {
    const double delta_theta = scan->angle_increment;
    if (!std::isfinite(scan->angle_min) || !std::isfinite(scan->angle_max) ||
        !std::isfinite(delta_theta) || delta_theta == 0.0 ||
        !std::isfinite(scan->range_min) || !std::isfinite(scan->range_max) || scan->range_min > scan->range_max) {
        return;
    }

    const auto beams = project_scan(scan->ranges, scan->angle_min, delta_theta, scan->range_min, scan->range_max);
    std::vector<Point2D> points;
    points.reserve(beams.size());
    for (const auto& beam : beams) {
        if (beam) {
            points.push_back(*beam);
        }
    }

    constexpr double cluster_tolerance_m = 0.20;
    constexpr std::size_t minimum_size = 2;
    const EuclideanClustering clustering(cluster_tolerance_m, minimum_size, delta_theta);
    const auto clusters = clustering.cluster(points);
    RCLCPP_DEBUG(get_logger(), "Scan produced %zu clusters", clusters.size());
    publish_clusters(*scan, clusters);
}

void ClusteringNode::publish_clusters(const LaserScan& scan, std::span<const EuclideanClustering::Cluster> clusters) {
    MarkerArray markers;
    markers.markers.reserve(std::max(clusters.size(), previous_cluster_count_));

    for (std::size_t i = 0; i < clusters.size(); ++i) {
        Marker marker;
        marker.header = scan.header;
        marker.ns = marker_namespace;
        marker.id = static_cast<std::int32_t>(i);
        marker.type = Marker::LINE_STRIP;
        marker.action = Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = box_line_width_m;
        marker.lifetime.sec = 1;
        marker.color.r = 0.10F;
        marker.color.g = 0.85F;
        marker.color.b = 1.0F;
        marker.color.a = 1.0F;
        set_cluster_outline(marker, clusters[i]);
        markers.markers.push_back(std::move(marker));
    }

    for (std::size_t i = clusters.size(); i < previous_cluster_count_; ++i) {
        Marker marker;
        marker.header = scan.header;
        marker.ns = marker_namespace;
        marker.id = static_cast<std::int32_t>(i);
        marker.action = Marker::DELETE;
        markers.markers.push_back(std::move(marker));
    }

    cluster_markers_publisher_->publish(markers);
    previous_cluster_count_ = clusters.size();
}

}  // namespace moving_robot::perception
