#include <cstdio>
#include <exception>
#include <memory>

#include "moving_robot/sensors/lidar_node.hpp"

int main(int argc, char* argv[]) {
    int exit_code = 0;
    try {
        rclcpp::init(argc, argv);

        auto node = std::make_shared<moving_robot::sensors::LidarNode>(rclcpp::NodeOptions{});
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
