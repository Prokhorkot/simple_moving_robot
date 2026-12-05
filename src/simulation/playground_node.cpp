#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "moving_robot/msg/delete_robot.hpp"
#include "moving_robot/msg/grid_cell.hpp"
#include "moving_robot/msg/grid_snapshot.hpp"
#include "moving_robot/msg/move_command.hpp"
#include "moving_robot/srv/register_robot.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "moving_robot/simulation/playground.hpp"

namespace moving_robot::simulation {

using common::CellSnapshot;
using common::Directions;
using common::ObjectID;
using common::ObjectType;
using common::PlaygroundSnapshot;

namespace {
    using DeleteRobot = moving_robot::msg::DeleteRobot;
    using GridCell = moving_robot::msg::GridCell;
    using GridSnapshot = moving_robot::msg::GridSnapshot;
    using Marker = visualization_msgs::msg::Marker;
    using MarkerArray = visualization_msgs::msg::MarkerArray;
    using MoveCommand = moving_robot::msg::MoveCommand;
    using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
    using RegisterRobot = moving_robot::srv::RegisterRobot;
    using TransformStamped = geometry_msgs::msg::TransformStamped;

    static_assert(static_cast<std::uint8_t>(ObjectType::Unknown) == GridCell::TYPE_UNKNOWN);
    static_assert(static_cast<std::uint8_t>(ObjectType::Robot) == GridCell::TYPE_ROBOT);
    static_assert(static_cast<std::uint8_t>(ObjectType::Barrier) == GridCell::TYPE_BARRIER);

    constexpr int trail_lifetime_seconds = 1;

    template <class Broadcaster>
    Broadcaster make_broadcaster(rclcpp::Node& node) {
        if constexpr (requires { typename Broadcaster::RequiredInterfaces; }) {
            using Interfaces = typename Broadcaster::RequiredInterfaces;
            return Broadcaster{Interfaces{node.get_node_parameters_interface(), node.get_node_topics_interface()}};
        } else {
            return Broadcaster{&node};
        }
    }

    template <int Width, int Height>
    class PlaygroundNode : public rclcpp::Node {
        public:
            PlaygroundNode()
                : rclcpp::Node("playground"),
                  map_resolution_{read_map_resolution()},
                  transform_broadcaster_{make_broadcaster<tf2_ros::TransformBroadcaster>(*this)},
                  static_transform_broadcaster_{make_broadcaster<tf2_ros::StaticTransformBroadcaster>(*this)} {
                using std::placeholders::_1;
                using std::placeholders::_2;

                register_service_ = create_service<RegisterRobot>(
                    "playground/register_robot",
                    std::bind(&PlaygroundNode::handle_register_robot, this, _1, _2));
                move_subscription_ = create_subscription<MoveCommand>(
                    "robot/move", 10,
                    std::bind(&PlaygroundNode::handle_move, this, _1));
                delete_subscription_ = create_subscription<DeleteRobot>(
                    "robot/delete", 10,
                    std::bind(&PlaygroundNode::handle_delete, this, _1));
                grid_publisher_ = create_publisher<GridSnapshot>("playground/grid", 10);
                occupancy_grid_publisher_ = create_publisher<OccupancyGrid>(
                    "/playground/occupancy_grid", rclcpp::QoS(1).reliable().transient_local());
                robot_markers_publisher_ = create_publisher<MarkerArray>(
                    "/playground/robot_markers", rclcpp::QoS(1).reliable().transient_local());
                round_ended_publisher_ = create_publisher<DeleteRobot>("/playground/round_ended", 10);
                publish_grid();
                tick_timer_ = create_wall_timer(
                    std::chrono::milliseconds{20},
                    std::bind(&PlaygroundNode::next_tick, this));
                // Automatic scrolling is disabled for the static environment.
                // grid_scroll_timer_ = create_wall_timer(
                //     std::chrono::milliseconds{1000},
                //     std::bind(&PlaygroundNode::move_grid, this));
                robot_poses_timer_ = create_wall_timer(
                    std::chrono::milliseconds{250},
                    std::bind(&PlaygroundNode::publish_robot_poses_and_markers, this));
            }

        private:
            struct RobotPoseSnapshot {
                std::vector<TransformStamped> transforms;
                MarkerArray markers;
            };

            float read_map_resolution() {
                rcl_interfaces::msg::ParameterDescriptor descriptor;
                descriptor.read_only = true;
                const double meters_per_cell = declare_parameter<double>("meters_per_cell", 0.2, descriptor);
                if (!std::isfinite(meters_per_cell) || meters_per_cell <= 0.0 ||
                    meters_per_cell > std::numeric_limits<float>::max()) {
                    throw std::invalid_argument("meters_per_cell must be a finite, positive map resolution");
                }
                const auto resolution = static_cast<float>(meters_per_cell);
                if (resolution == 0.0F) {
                    throw std::invalid_argument("meters_per_cell is too small for the map resolution");
                }
                return resolution;
            }

            void next_tick() {
                if (playground_.next_tick()) {
                    publish_grid();
                }
            }

            // void move_grid() {
            //     const std::vector<ObjectID> failed_robots = playground_.move_grid();
            //     if (!failed_robots.empty()) {
            //         for (const ObjectID robot_id: failed_robots) {
            //             DeleteRobot message;
            //             message.robot_id = robot_id;
            //             round_ended_publisher_->publish(message);
            //         }
            //     }
            //     publish_grid();
            // }

            void handle_delete(DeleteRobot::ConstSharedPtr message) {
                if (playground_.remove_robot(message->robot_id)) {
                    publish_grid();
                }
            }

            void publish_grid() {
                const PlaygroundSnapshot snapshot = playground_.snapshot();
                const rclcpp::Time stamp = now();
                GridSnapshot message;
                message.width = snapshot.width;
                message.height = snapshot.height;
                message.cells.reserve(snapshot.cells.size());
                for (const CellSnapshot& cell : snapshot.cells) {
                    auto& output = message.cells.emplace_back();
                    output.occupant_id = cell.occupant.value_or(0);
                    output.occupant_type = static_cast<std::uint8_t>(cell.occupant_type);
                    output.trail_robot_ids.assign(
                        cell.trail_robot_ids.begin(), cell.trail_robot_ids.end());
                }
                grid_publisher_->publish(message);
                publish_map_and_robots(snapshot, stamp);
            }

            void publish_map_and_robots(const PlaygroundSnapshot& snapshot, const rclcpp::Time& stamp) {
                OccupancyGrid message;
                message.header.frame_id = "world";
                message.header.stamp = stamp;
                message.info.resolution = map_resolution_;
                message.info.width = static_cast<std::uint32_t>(snapshot.width);
                message.info.height = static_cast<std::uint32_t>(snapshot.height);
                message.info.origin.orientation.w = 1.0;
                message.data.reserve(snapshot.cells.size());

                const auto width = static_cast<std::size_t>(snapshot.width);
                const auto height = static_cast<std::size_t>(snapshot.height);

                auto robot_poses = std::make_shared<RobotPoseSnapshot>();

                for (std::size_t y = 0; y < height; ++y) {
                    const std::size_t row = y * width;
                    for (std::size_t x = 0; x < width; ++x) {
                        const CellSnapshot& cell = snapshot.cells[row + x];
                        message.data.push_back(cell.occupant ? 100 : 0);

                        if (cell.occupant_type == ObjectType::Robot && cell.occupant) {
                            const ObjectID robot_id = *cell.occupant;
                            const std::string prefix = robot_frame_prefix(robot_id);
                            auto& transform = robot_poses->transforms.emplace_back();
                            transform.header = message.header;
                            transform.child_frame_id = prefix + "/base_link";
                            transform.transform.translation.x = (x + 0.5) * map_resolution_;
                            transform.transform.translation.y = (y + 0.5) * map_resolution_;
                            transform.transform.rotation.w = 1.0;
                            append_robot_markers(robot_poses->markers, robot_id, prefix, transform);
                        }
                    }
                }
                occupancy_grid_publisher_->publish(message);
                std::shared_ptr<const RobotPoseSnapshot> next_poses = std::move(robot_poses);
                {
                    const std::lock_guard<std::mutex> lock(robot_poses_mutex_);
                    robot_poses_.swap(next_poses);
                }
                publish_robot_poses_and_markers();
            }

            void append_robot_markers(
                MarkerArray& robot_markers, ObjectID id, const std::string& prefix, const TransformStamped& transform
            ) {
                Marker position;
                position.header = transform.header;
                position.ns = prefix;
                position.id = 0;
                position.type = Marker::SPHERE;
                position.action = Marker::ADD;
                position.pose.position.x = transform.transform.translation.x;
                position.pose.position.y = transform.transform.translation.y;
                position.pose.position.z = 0.3 * map_resolution_;
                position.pose.orientation = transform.transform.rotation;
                position.scale.x = map_resolution_;
                position.scale.y = position.scale.x;
                position.scale.z = position.scale.x;
                position.color.r = 0.15F;
                position.color.g = 0.45F;
                position.color.b = 1.0F;
                position.color.a = 1.0F;
                position.lifetime.sec = trail_lifetime_seconds;

                Marker label = position;
                label.id = 1;
                label.type = Marker::TEXT_VIEW_FACING;
                label.pose.position.z = 0.85 * map_resolution_;
                label.scale.z = 0.4 * map_resolution_;
                label.color.r = 1.0F;
                label.color.g = 1.0F;
                label.text = std::to_string(id);
                robot_markers.markers.push_back(std::move(position));
                robot_markers.markers.push_back(std::move(label));
            }

            void publish_robot_poses_and_markers() {
                std::shared_ptr<const RobotPoseSnapshot> poses;
                {
                    const std::lock_guard<std::mutex> lock(robot_poses_mutex_);
                    poses = robot_poses_;
                }
                // Late LiDAR listeners need the pose at the cached map's timestamp.
                if (!poses->transforms.empty()) {
                    transform_broadcaster_.sendTransform(poses->transforms);
                }
                robot_markers_publisher_->publish(poses->markers);
            }

            static std::string robot_frame_prefix(ObjectID id) {
                return "robot_" + std::to_string(id);
            }

            void publish_laser_transform(ObjectID id) {
                const std::string prefix = robot_frame_prefix(id);
                TransformStamped transform;
                transform.header.stamp = now();
                transform.header.frame_id = prefix + "/base_link";
                transform.child_frame_id = prefix + "/laser";
                transform.transform.rotation.w = 1.0;
                static_transform_broadcaster_.sendTransform(transform);
            }

            void handle_move(MoveCommand::ConstSharedPtr command) {
                if (command->direction > static_cast<unsigned int>(Directions::Right)) {
                    return;
                }
                playground_.queue_robot_move(
                    command->robot_id, static_cast<Directions>(command->direction));
            }

            void handle_register_robot(
                const RegisterRobot::Request::SharedPtr request,
                RegisterRobot::Response::SharedPtr response
            ) {
                const ObjectID id = playground_.register_robot({request->preferred_x, request->preferred_y});
                response->success = id != -1;
                response->robot_id = id;
                if (response->success) {
                    publish_laser_transform(id);
                    publish_grid();
                }
            }

            Playground<Width, Height> playground_{trail_lifetime_seconds};
            const float map_resolution_;
            std::mutex robot_poses_mutex_;
            std::shared_ptr<const RobotPoseSnapshot> robot_poses_ = std::make_shared<const RobotPoseSnapshot>();
            tf2_ros::TransformBroadcaster transform_broadcaster_;
            tf2_ros::StaticTransformBroadcaster static_transform_broadcaster_;
            rclcpp::Service<RegisterRobot>::SharedPtr register_service_;
            rclcpp::Subscription<MoveCommand>::SharedPtr move_subscription_;
            rclcpp::Subscription<DeleteRobot>::SharedPtr delete_subscription_;
            rclcpp::Publisher<GridSnapshot>::SharedPtr grid_publisher_;
            rclcpp::Publisher<OccupancyGrid>::SharedPtr occupancy_grid_publisher_;
            rclcpp::Publisher<MarkerArray>::SharedPtr robot_markers_publisher_;
            rclcpp::TimerBase::SharedPtr tick_timer_;
            rclcpp::Publisher<DeleteRobot>::SharedPtr round_ended_publisher_;
            // rclcpp::TimerBase::SharedPtr grid_scroll_timer_;
            rclcpp::TimerBase::SharedPtr robot_poses_timer_;
    };

    using ConfiguredPlaygroundNode =
        PlaygroundNode<MOVING_ROBOT_PLAYGROUND_WIDTH, MOVING_ROBOT_PLAYGROUND_HEIGHT>;
}

}  // namespace moving_robot::simulation

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    int exit_code = 0;
    try {
        rclcpp::spin(std::make_shared<moving_robot::simulation::ConfiguredPlaygroundNode>());
    } catch (const std::exception&) {
        exit_code = 1;
    }
    rclcpp::shutdown();
    return exit_code;
}
