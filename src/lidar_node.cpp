#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "lidar.hpp"
#include "snapshots.hpp"

namespace {
    using LaserScan = sensor_msgs::msg::LaserScan;
    using OccupancyGrid = nav_msgs::msg::OccupancyGrid;

    class LidarNode : public rclcpp::Node {
        public:
            LidarNode()
                : rclcpp::Node("lidar"),
                  robot_frame_prefix_{"robot_" + std::to_string(read_robot_id())},
                  robot_base_frame_{robot_frame_prefix_ + "/base_link"},
                  scan_hz_{read_scan_hz()},
                  lidar_{read_lidar_config()},
                  tf_buffer_{get_clock()},
                  tf_listener_{tf_buffer_} {
                grid_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
                rclcpp::SubscriptionOptions grid_options;
                grid_options.callback_group = grid_callback_group_;
                grid_subscription_ = create_subscription<OccupancyGrid>(
                    "/playground/occupancy_grid", rclcpp::QoS(1).reliable().transient_local(),
                    std::bind(&LidarNode::handle_map, this, std::placeholders::_1),
                    grid_options);

                const double period_ns = 1.0e9 / scan_hz_;
                const std::chrono::nanoseconds period{static_cast<std::chrono::nanoseconds::rep>(period_ns)};
                scan_time_ = std::chrono::duration<float>(period).count();

                scan_publisher_ = create_publisher<LaserScan>(
                    "/" + robot_frame_prefix_ + "/scan", rclcpp::SensorDataQoS());
                scan_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
                scan_timer_ = create_wall_timer(
                    period,
                    std::bind(&LidarNode::publish_scan, this),
                    scan_callback_group_);
            }

        private:
            void handle_map(OccupancyGrid::ConstSharedPtr map);
            void publish_scan();

            template <typename T>
            T declare_startup_parameter(const std::string& name, T default_value) {
                rcl_interfaces::msg::ParameterDescriptor descriptor;
                descriptor.read_only = true;
                return declare_parameter<T>(name, default_value, descriptor);
            }

            std::int32_t read_robot_id() {
                const std::int64_t id = declare_startup_parameter<std::int64_t>("robot_id", 0);
                if (id <= 0 || !std::in_range<std::int32_t>(id)) {
                    throw std::invalid_argument("robot_id is required and must be a positive 32-bit integer");
                }
                return static_cast<std::int32_t>(id);
            }

            double read_scan_hz() {
                const double hz = declare_startup_parameter("scan_hz", 100.0);
                if (!std::isfinite(hz) || hz <= 0.0) {
                    throw std::invalid_argument("scan_hz must be finite and positive");
                }

                const double period_ns = 1.0e9 / hz;
                const double max_period_ns = static_cast<double>(std::chrono::nanoseconds::max().count());
                if (period_ns < 1.0 || period_ns >= max_period_ns) {
                    throw std::invalid_argument("scan_hz must yield a positive, representable timer period");
                }
                return hz;
            }

            int read_int_parameter(const std::string& name, int default_value) {
                const std::int64_t value = declare_startup_parameter<std::int64_t>(name, default_value);
                if (!std::in_range<int>(value)) {
                    throw std::invalid_argument(name + " must fit in an int");
                }
                return static_cast<int>(value);
            }

            LidarConfig read_lidar_config() {
                const LidarConfig defaults;
                return {
                    read_int_parameter("ray_count", defaults.ray_count),
                    read_int_parameter("range_cells", defaults.range_cells),
                    read_int_parameter("worker_count", defaults.worker_count),
                };
            }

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

    void LidarNode::handle_map(OccupancyGrid::ConstSharedPtr map) {
        const auto width = static_cast<std::size_t>(map->info.width);
        const auto height = static_cast<std::size_t>(map->info.height);
        const auto cell_count = map->data.size();
        const bool valid_grid = width > 0 && height > 0 &&
            std::in_range<int>(width) && std::in_range<int>(height) &&
            cell_count / width == height && cell_count % width == 0;

        const auto& stamp = map->header.stamp;
        const bool valid_header = map->header.frame_id == "world" &&
            stamp.sec >= 0 && stamp.nanosec < 1'000'000'000 && (stamp.sec != 0 || stamp.nanosec != 0);

        const double resolution = map->info.resolution;
        const double max_range = resolution * lidar_.config().range_cells;
        const bool valid_scale = resolution > 0.0 && max_range <= std::numeric_limits<float>::max();

        const std::lock_guard<std::mutex> lock(map_mutex_);
        latest_map_ = valid_grid && valid_header && valid_scale ? std::move(map) : nullptr;
    }

    void LidarNode::publish_scan() {
        OccupancyGrid::ConstSharedPtr map;
        {
            const std::lock_guard<std::mutex> lock(map_mutex_);
            map = latest_map_;
        }
        if (!map) {
            return;
        }

        geometry_msgs::msg::TransformStamped pose;
        try {
            pose = tf_buffer_.lookupTransform("world", robot_base_frame_, rclcpp::Time{map->header.stamp},
                rclcpp::Duration{std::chrono::milliseconds{10}});
        } catch (const tf2::TransformException&) {
            return;
        }

        const double resolution = map->info.resolution;
        const auto& translation = pose.transform.translation;
        const auto& origin = map->info.origin.position;
        const double x = std::floor((translation.x - origin.x) / resolution);
        const double y = std::floor((translation.y - origin.y) / resolution);
        if (!(x >= 0 && x < map->info.width && y >= 0 && y < map->info.height)) {
            return;
        }
        const Position robot_cell{static_cast<int>(x), static_cast<int>(y)};

        LaserScan message;
        message.header.stamp = map->header.stamp;
        message.header.frame_id = robot_frame_prefix_ + "/laser";

        const LidarConfig& config = lidar_.config();
        const double angle_increment = 2.0 * std::numbers::pi / config.ray_count;
        message.angle_min = 0.0f;
        message.angle_max = static_cast<float>(angle_increment * (config.ray_count - 1));
        message.angle_increment = static_cast<float>(angle_increment);
        message.time_increment = 0.0f;
        message.scan_time = scan_time_;
        message.range_min = 0.5F * map->info.resolution;
        message.range_max = static_cast<float>(config.range_cells * resolution);
        const ObsticleSnapshot snapshot{
            static_cast<int>(map->info.width), static_cast<int>(map->info.height), map->data};
        message.ranges = lidar_.scan(snapshot, robot_cell, resolution);
        scan_publisher_->publish(message);
    }
}

int main(int argc, char* argv[]) {
    int exit_code = 0;
    try {
        rclcpp::init(argc, argv);

        auto node = std::make_shared<LidarNode>();
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 2);
        executor.add_node(node);
        executor.spin();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "lidar_node: %s\n", error.what());
        exit_code = 1;
    }
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return exit_code;
}
