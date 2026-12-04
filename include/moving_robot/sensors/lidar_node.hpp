#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "moving_robot/sensors/lidar.hpp"

namespace moving_robot::sensors {

class LidarNode : public rclcpp::Node {
    public:
        explicit LidarNode(const rclcpp::NodeOptions& options);

    private:
        using LaserScan = sensor_msgs::msg::LaserScan;
        using OccupancyGrid = nav_msgs::msg::OccupancyGrid;

        void handle_map(OccupancyGrid::ConstSharedPtr map);
        void publish_scan();

        template <typename T>
        T declare_startup_parameter(const std::string& name, T default_value);

        std::int32_t read_robot_id();
        double read_scan_hz();
        int read_int_parameter(const std::string& name, int default_value);
        LidarConfig read_lidar_config();

        const std::string robot_frame_prefix_;
        const std::string robot_base_frame_;
        double scan_hz_;
        float scan_time_{};
        Lidar lidar_;
        std::mutex map_mutex_;
        OccupancyGrid::ConstSharedPtr latest_map_;
        tf2_ros::Buffer tf_buffer_;
        tf2_ros::TransformListener tf_listener_;
        rclcpp::CallbackGroup::SharedPtr grid_callback_group_;
        rclcpp::CallbackGroup::SharedPtr scan_callback_group_;
        rclcpp::Subscription<OccupancyGrid>::SharedPtr grid_subscription_;
        rclcpp::Publisher<LaserScan>::SharedPtr scan_publisher_;
        rclcpp::TimerBase::SharedPtr scan_timer_;
};

}  // namespace moving_robot::sensors
