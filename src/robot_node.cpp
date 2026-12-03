#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstdint>
#include <exception>
#include <functional>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>

#include <fcntl.h>
#include <ncurses.h>
#include <poll.h>
#include <unistd.h>

#include "moving_robot/msg/delete_robot.hpp"
#include "moving_robot/msg/move_command.hpp"
#include "moving_robot/srv/register_robot.hpp"
#include "rclcpp/rclcpp.hpp"

#include "lidar_node.hpp"
#include "position.hpp"
#include "robot.hpp"
#include "terminal.hpp"

namespace {
    using DeleteRobot = moving_robot::msg::DeleteRobot;
    using MoveCommand = moving_robot::msg::MoveCommand;
    using RegisterRobot = moving_robot::srv::RegisterRobot;

    class WakePipe {
        public:
            WakePipe() {
                if (pipe2(descriptors_, O_NONBLOCK | O_CLOEXEC) == -1) {
                    throw std::system_error(errno, std::generic_category(), "create terminal wake pipe");
                }
            }

            ~WakePipe() {
                close(descriptors_[0]);
                close(descriptors_[1]);
            }

            WakePipe(const WakePipe&) = delete;
            WakePipe& operator=(const WakePipe&) = delete;

            int read_fd() const {
                return descriptors_[0];
            }

            void notify() const {
                const char notification = 0;
                ssize_t written;
                do {
                    written = write(descriptors_[1], &notification, sizeof(notification));
                } while (written == -1 && errno == EINTR);

                if (written == -1 && errno != EAGAIN) {
                    throw std::system_error(errno, std::generic_category(), "signal terminal wake pipe");
                }
            }

            void consume_notification() const {
                char notification;
                ssize_t count;
                do {
                    count = read(read_fd(), &notification, sizeof(notification));
                } while (count == -1 && errno == EINTR);

                if (count == 0) {
                    throw std::runtime_error("terminal wake pipe closed");
                }
                if (count == -1 && errno != EAGAIN) {
                    throw std::system_error(errno, std::generic_category(), "read terminal wake pipe");
                }
            }

        private:
            int descriptors_[2];
    };

    class RobotNode : public rclcpp::Node {
        public:
            static std::shared_ptr<RobotNode> create(const WakePipe& wake_pipe, Position position = {0, 0}) {
                auto node = std::shared_ptr<RobotNode>{new RobotNode(wake_pipe, position)};
                node->get_node_base_interface()->get_context()->add_pre_shutdown_callback(
                    [weak_node = std::weak_ptr<RobotNode>{node}] {
                        if (const auto robot = weak_node.lock()) {
                            robot->request_removal();
                        }
                    });
                return node;
            }

            std::int32_t robot_id() const {
                return *robot_id_;
            }

            bool round_ended() const {
                return round_ended_.load();
            }

            bool handle_key(int key) {
                const auto input = robot_.handle_input(key);
                if (!input.keep_running) {
                    return false;
                }
                if (input.direction) {
                    MoveCommand command;
                    command.robot_id = *robot_id_;
                    command.direction = static_cast<std::uint8_t>(*input.direction);
                    move_publisher_->publish(command);
                }
                return true;
            }

        private:
            explicit RobotNode(const WakePipe& wake_pipe, Position position)
                : rclcpp::Node("robot"),
                  robot_{position},
                  wake_pipe_{wake_pipe},
                  registration_client_{create_client<RegisterRobot>("/playground/register_robot")},
                  move_publisher_{create_publisher<MoveCommand>("robot/move", 10)},
                  delete_publisher_{create_publisher<DeleteRobot>("robot/delete", 10)} {
                round_ended_subscription_ = create_subscription<DeleteRobot>(
                    "/playground/round_ended", 10,
                    std::bind(&RobotNode::handle_round_ended, this, std::placeholders::_1));
                if (!register_with_playground()) {
                    throw std::runtime_error("Robot registration failed");
                }
            }

            void request_removal() {
                if (!robot_id_ || round_ended() || !rclcpp::ok()) {
                    return;
                }
                try {
                    DeleteRobot message;
                    message.robot_id = *robot_id_;
                    delete_publisher_->publish(message);
                    delete_publisher_->wait_for_all_acked(std::chrono::milliseconds{200});
                } catch (const std::exception&) {
                }
            }

            void handle_round_ended(DeleteRobot::ConstSharedPtr message) {
                if (robot_id_ == message->robot_id) {
                    round_ended_.store(true);
                    wake_pipe_.notify();
                }
            }

            bool register_with_playground() {
                if (robot_id_) {
                    return true;
                }

                if (!registration_client_->wait_for_service()) {
                    return false;
                }
                if (!rclcpp::ok()) {
                    return false;
                }

                const Position spawn = robot_.preferred_spawn();
                const auto request = std::make_shared<RegisterRobot::Request>();
                request->preferred_x = spawn.x;
                request->preferred_y = spawn.y;

                rclcpp::Client<RegisterRobot>::FutureAndRequestId pending = registration_client_->async_send_request(request);
                const auto result = rclcpp::spin_until_future_complete(
                    get_node_base_interface(), pending, std::chrono::seconds{5});
                if (result != rclcpp::FutureReturnCode::SUCCESS) {
                    registration_client_->remove_pending_request(pending);
                    return false;
                }

                const auto response = pending.get();
                if (!response->success) {
                    return false;
                }

                robot_id_ = response->robot_id;
                return true;
            }

            Robot robot_;
            const WakePipe& wake_pipe_;
            rclcpp::Client<RegisterRobot>::SharedPtr registration_client_;
            rclcpp::Publisher<MoveCommand>::SharedPtr move_publisher_;
            rclcpp::Publisher<DeleteRobot>::SharedPtr delete_publisher_;
            rclcpp::Subscription<DeleteRobot>::SharedPtr round_ended_subscription_;
            std::optional<std::int32_t> robot_id_;
            std::atomic_bool round_ended_{false};
    };

    void run_terminal(RobotNode& node, const WakePipe& wake_pipe, const std::atomic_bool& spin_finished) {
        pollfd watched[] = {
            {STDIN_FILENO, POLLIN, 0},
            {wake_pipe.read_fd(), POLLIN, 0},
        };
        auto running = [&] {
            return rclcpp::ok() && !node.round_ended() && !spin_finished.load();
        };

        while (running()) {
            const int ready = poll(watched, std::size(watched), -1);
            if (ready == -1) {
                if (errno == EINTR) {
                    continue;
                }
                throw std::system_error(errno, std::generic_category(), "wait for terminal input");
            }
            if (watched[1].revents & POLLIN) {
                wake_pipe.consume_notification();
            }
            if (!running()) {
                return;
            }

            constexpr short descriptor_errors = POLLERR | POLLHUP | POLLNVAL;
            if ((watched[0].revents | watched[1].revents) & descriptor_errors) {
                throw std::runtime_error("terminal input or wake pipe unavailable");
            }
            if (watched[0].revents & POLLIN) {
                while (running()) {
                    const int key = getch();
                    if (key == ERR) {
                        break;
                    }
                    if (!running() || !node.handle_key(key)) {
                        return;
                    }
                }
            }
        }
    }
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    int exit_code = 0;
    bool round_ended = false;
    try {
        WakePipe wake_pipe;
        auto node = RobotNode::create(wake_pipe);
        std::shared_ptr<LidarNode> lidar;
        try {
            const std::int32_t robot_id = node->robot_id();
            rclcpp::NodeOptions lidar_options;
            lidar_options.use_global_arguments(false);
            lidar_options.arguments({"--ros-args", "-r", "__node:=robot_" + std::to_string(robot_id) + "_lidar"});
            lidar_options.append_parameter_override("robot_id", static_cast<std::int64_t>(robot_id));

            constexpr std::array lidar_parameters{"ray_count", "range_cells", "scan_hz", "worker_count"};
            const auto& overrides = node->get_node_parameters_interface()->get_parameter_overrides();
            for (const char* parameter : lidar_parameters) {
                const auto entry = overrides.find("lidar." + std::string{parameter});
                if (entry != overrides.end()) {
                    lidar_options.append_parameter_override(parameter, entry->second);
                }
            }
            lidar = std::make_shared<LidarNode>(lidar_options);

            rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 2);
            executor.add_node(node);
            executor.add_node(lidar);

            Terminal terminal;
            timeout(0);
            mvprintw(0, 0, "Press Q to exit | Robot ID: %" PRId32, robot_id);
            refresh();

            bool spin_failed = false;
            std::atomic_bool spin_finished{false};
            std::thread ros_thread([&executor, &wake_pipe, &spin_failed, &spin_finished] {
                try {
                    executor.spin();
                } catch (const std::exception&) {
                    spin_failed = rclcpp::ok();
                }
                spin_finished.store(true);
                try {
                    wake_pipe.notify();
                } catch (const std::exception&) {
                    spin_failed = true;
                }
            });

            try {
                run_terminal(*node, wake_pipe, spin_finished);
            } catch (const std::exception&) {
                exit_code = 1;
            }
            rclcpp::shutdown();
            ros_thread.join();
            round_ended = node->round_ended();
            if (spin_failed) {
                exit_code = 1;
            }
        } catch (const std::exception&) {
            // Keep the registered robot alive while its shutdown callback requests removal.
            if (rclcpp::ok()) {
                rclcpp::shutdown();
            }
            throw;
        }
    } catch (const std::exception& error) {
        std::fprintf(stderr, "robot_node: %s\n", error.what());
        exit_code = 1;
    }
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    if (round_ended) {
        std::puts("Round over.");
    }
    return exit_code;
}
