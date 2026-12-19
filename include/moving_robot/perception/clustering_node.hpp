#pragma once

#include <cstddef>
#include <span>
#include <string>

#include "moving_robot/perception/euclidean_clustering/euclidean_clustering.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace moving_robot::perception {

class ClusteringNode : public rclcpp::Node {
    public:
        explicit ClusteringNode(const std::string& robot_namespace);

    private:
        using LaserScan = sensor_msgs::msg::LaserScan;
        using MarkerArray = visualization_msgs::msg::MarkerArray;

        void handle_scan(LaserScan::ConstSharedPtr scan);
        void publish_clusters(const LaserScan& scan, std::span<const EuclideanClustering::Cluster> clusters);

        std::size_t previous_cluster_count_ = 0;
        rclcpp::Subscription<LaserScan>::SharedPtr scan_subscription_;
        rclcpp::Publisher<MarkerArray>::SharedPtr cluster_markers_publisher_;
};

}  // namespace moving_robot::perception
