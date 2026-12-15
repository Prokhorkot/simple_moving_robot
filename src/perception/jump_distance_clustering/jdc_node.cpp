#include "moving_robot/perception/jump_distance_clustering/jdc_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <numbers>
#include <utility>

#include "geometry_msgs/msg/point.hpp"
#include "moving_robot/perception/jump_distance_clustering/scan_projection.hpp"

namespace moving_robot::perception {

namespace {
    using Marker = visualization_msgs::msg::Marker;

    constexpr char marker_namespace[] = "jdc_clusters";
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

JdcNode::JdcNode(const std::string& robot_namespace)
    : rclcpp::Node("jdc", robot_namespace, rclcpp::NodeOptions{}.use_global_arguments(false)) {
    cluster_markers_publisher_ = create_publisher<MarkerArray>("cluster_markers", rclcpp::QoS(1).reliable());
    scan_subscription_ = create_subscription<LaserScan>(
        "scan", rclcpp::SensorDataQoS(), std::bind(&JdcNode::handle_scan, this, std::placeholders::_1));
}

void JdcNode::handle_scan(LaserScan::ConstSharedPtr scan) {
    const double angle_increment_rad = scan->angle_increment;
    if (!std::isfinite(scan->angle_min) || !std::isfinite(scan->angle_max) ||
        !std::isfinite(angle_increment_rad) || angle_increment_rad == 0.0 ||
        !std::isfinite(scan->range_min) || !std::isfinite(scan->range_max) || scan->range_min > scan->range_max) {
        return;
    }

    constexpr double full_turn_tolerance_rad = 0.0001;
    const double angular_coverage_rad = static_cast<double>(scan->ranges.size()) * std::abs(angle_increment_rad);
    const bool full_turn = std::abs(angular_coverage_rad - 2.0 * std::numbers::pi) <= full_turn_tolerance_rad;
    const auto beams = project_scan(scan->ranges, scan->angle_min, angle_increment_rad, scan->range_min, scan->range_max);

    constexpr std::size_t min_cluster_size = 2;
    const JumpDistanceClustering jdc(min_cluster_size, angle_increment_rad, full_turn);
    const auto clusters = jdc.cluster(beams);
    RCLCPP_DEBUG(get_logger(), "Scan produced %zu clusters", clusters.size());
    publish_clusters(*scan, clusters);
}

void JdcNode::publish_clusters(const LaserScan& scan, std::span<const JumpDistanceClustering::Cluster> clusters) {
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
