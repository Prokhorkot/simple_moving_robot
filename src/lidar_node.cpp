#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include "lidar.hpp"
#include "moving_robot/msg/grid_snapshot.hpp"
#include "snapshots.hpp"

namespace {
    using GridSnapshot = moving_robot::msg::GridSnapshot;
    using LaserScan = sensor_msgs::msg::LaserScan;

    class LidarNode : public rclcpp::Node {
        public:
            LidarNode()
                : rclcpp::Node("lidar"),
                  robot_id_{read_robot_id()},
                  scan_hz_{read_scan_hz()},
                  lidar_{read_lidar_config()} {
                grid_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
                rclcpp::SubscriptionOptions grid_options;
                grid_options.callback_group = grid_callback_group_;
                grid_subscription_ = create_subscription<GridSnapshot>(
                    "playground/grid", 1,
                    std::bind(&LidarNode::handle_grid_snapshot, this, std::placeholders::_1),
                    grid_options);

                const double period_ns = 1.0e9 / scan_hz_;
                const std::chrono::nanoseconds period{static_cast<std::chrono::nanoseconds::rep>(period_ns)};
                scan_time_ = std::chrono::duration<float>(period).count();

                scan_publisher_ = create_publisher<LaserScan>(
                    "/robot_" + std::to_string(robot_id_) + "/scan", rclcpp::SensorDataQoS());
                scan_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
                scan_timer_ = create_wall_timer(
                    period,
                    std::bind(&LidarNode::publish_scan, this),
                    scan_callback_group_);
            }

        private:
            struct ScanInput {
                using ConstSharedPtr = std::shared_ptr<const ScanInput>;

                ObsticleSnapshot snapshot;
                Position robot_position;
            };

            void handle_grid_snapshot(GridSnapshot::ConstSharedPtr message) {
                if (message->width <= 0 || message->height <= 0) {
                    const std::lock_guard<std::mutex> lock(scan_input_mutex_);
                    latest_scan_input_.reset();
                    return;
                }

                const std::size_t width = static_cast<std::size_t>(message->width);
                const std::size_t height = static_cast<std::size_t>(message->height);
                const std::size_t cell_count = message->cells.size();
                if (cell_count / width != height || cell_count % width != 0) {
                    const std::lock_guard<std::mutex> lock(scan_input_mutex_);
                    latest_scan_input_.reset();
                    return;
                }

                ObsticleSnapshot snapshot{message->width, message->height, {}};
                snapshot.occupied.reserve(cell_count);
                std::optional<Position> robot_position;
                for (std::size_t index = 0; index < cell_count; ++index) {
                    const std::int32_t occupant_id = message->cells[index].occupant_id;
                    snapshot.occupied.push_back(occupant_id != 0);
                    if (occupant_id == robot_id_) {
                        robot_position = snapshot.invert_index(index);
                    }
                }

                if (!robot_position) {
                    const std::lock_guard<std::mutex> lock(scan_input_mutex_);
                    latest_scan_input_.reset();
                    return;
                }

                ScanInput::ConstSharedPtr scan_input =
                    std::make_shared<const ScanInput>(std::move(snapshot), *robot_position);
                const std::lock_guard<std::mutex> lock(scan_input_mutex_);
                latest_scan_input_ = std::move(scan_input);
            }

            void publish_scan() {
                ScanInput::ConstSharedPtr scan_input;
                {
                    const std::lock_guard<std::mutex> lock(scan_input_mutex_);
                    scan_input = latest_scan_input_;
                }
                if (!scan_input) {
                    return;
                }

                LaserScan message;
                message.header.stamp = now();
                message.header.frame_id = "robot_" + std::to_string(robot_id_) + "/laser";

                const LidarConfig& config = lidar_.config();
                const double angle_increment = 2.0 * std::numbers::pi / config.ray_count;
                message.angle_min = 0.0f;
                message.angle_max = static_cast<float>(angle_increment * (config.ray_count - 1));
                message.angle_increment = static_cast<float>(angle_increment);
                message.time_increment = 0.0f;
                message.scan_time = scan_time_;
                message.range_min = static_cast<float>(config.meters_per_cell);
                message.range_max = static_cast<float>(config.range_cells * config.meters_per_cell);
                message.ranges = lidar_.scan(scan_input->snapshot, scan_input->robot_position);
                scan_publisher_->publish(message);
            }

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
                    declare_startup_parameter("meters_per_cell", defaults.meters_per_cell),
                    read_int_parameter("worker_count", defaults.worker_count),
                };
            }

            std::int32_t robot_id_;
            double scan_hz_;
            float scan_time_{};
            Lidar lidar_;
            std::mutex scan_input_mutex_;
            ScanInput::ConstSharedPtr latest_scan_input_;
            rclcpp::CallbackGroup::SharedPtr grid_callback_group_;
            rclcpp::CallbackGroup::SharedPtr scan_callback_group_;
            rclcpp::Subscription<GridSnapshot>::SharedPtr grid_subscription_;
            rclcpp::Publisher<LaserScan>::SharedPtr scan_publisher_;
            rclcpp::TimerBase::SharedPtr scan_timer_;
    };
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
