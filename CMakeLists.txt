cmake_minimum_required(VERSION 3.20)

project(moving_robot LANGUAGES C CXX)

set(MOVING_ROBOT_PLAYGROUND_WIDTH 100 CACHE STRING "Playground width in cells")
set(MOVING_ROBOT_PLAYGROUND_HEIGHT 100 CACHE STRING "Playground height in cells")
if(NOT MOVING_ROBOT_PLAYGROUND_WIDTH MATCHES "^[1-9][0-9]*$" OR
   NOT MOVING_ROBOT_PLAYGROUND_HEIGHT MATCHES "^[1-9][0-9]*$")
    message(FATAL_ERROR "Playground width and height must be positive integers")
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}_interfaces
    "msg/MoveCommand.msg"
    "msg/DeleteRobot.msg"
    "msg/GridCell.msg"
    "msg/GridSnapshot.msg"
    "srv/RegisterRobot.srv"
    LIBRARY_NAME ${PROJECT_NAME}
)
rosidl_get_typesupport_target(cpp_typesupport ${PROJECT_NAME}_interfaces rosidl_typesupport_cpp)

set(CURSES_NEED_NCURSES TRUE)
find_package(Curses REQUIRED)
find_package(Threads REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)

add_library(common_model STATIC src/common/position.cpp)
target_include_directories(common_model PUBLIC include)
target_compile_features(common_model PUBLIC cxx_std_20)

add_library(playground_model STATIC src/simulation/trail.cpp)
target_link_libraries(playground_model PUBLIC common_model Threads::Threads)
target_compile_definitions(playground_model PUBLIC
    MOVING_ROBOT_PLAYGROUND_WIDTH=${MOVING_ROBOT_PLAYGROUND_WIDTH}
    MOVING_ROBOT_PLAYGROUND_HEIGHT=${MOVING_ROBOT_PLAYGROUND_HEIGHT}
)

add_library(lidar_model STATIC src/sensors/lidar.cpp)
target_link_libraries(lidar_model PUBLIC common_model PRIVATE OpenMP::OpenMP_CXX)

add_executable(playground_node src/simulation/playground_node.cpp)
target_link_libraries(playground_node PRIVATE
    playground_model rclcpp::rclcpp "${cpp_typesupport}"
    geometry_msgs::geometry_msgs__rosidl_generator_cpp
    nav_msgs::nav_msgs__rosidl_typesupport_cpp
    rcl_interfaces::rcl_interfaces__rosidl_generator_cpp
    tf2_ros::tf2_ros
    visualization_msgs::visualization_msgs__rosidl_typesupport_cpp
)

add_library(lidar_node_lib STATIC src/sensors/lidar_node.cpp)
target_link_libraries(lidar_node_lib
    PUBLIC
        lidar_model
        nav_msgs::nav_msgs__rosidl_typesupport_cpp
        rclcpp::rclcpp
        sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
        tf2_ros::tf2_ros
    PRIVATE
        geometry_msgs::geometry_msgs__rosidl_generator_cpp
        rcl_interfaces::rcl_interfaces__rosidl_generator_cpp
)

add_executable(lidar_node src/sensors/lidar_main.cpp)
target_link_libraries(lidar_node PRIVATE lidar_node_lib)

add_executable(robot_node src/control/robot_node.cpp src/control/robot.cpp src/control/wake_pipe.cpp)
target_include_directories(robot_node PRIVATE ${CURSES_INCLUDE_DIRS})
target_link_libraries(robot_node PRIVATE
    common_model lidar_node_lib rclcpp::rclcpp "${cpp_typesupport}" Threads::Threads ${CURSES_LIBRARIES}
)

add_executable(renderer_node src/visualisation/renderer_node.cpp src/visualisation/renderer.cpp)
target_include_directories(renderer_node PRIVATE src/control ${CURSES_INCLUDE_DIRS})
target_link_libraries(renderer_node PRIVATE common_model rclcpp::rclcpp "${cpp_typesupport}" ${CURSES_LIBRARIES})

install(TARGETS playground_node robot_node renderer_node lidar_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    enable_testing()
    add_executable(lidar_dda_test tests/lidar_dda_test.cpp)
    target_link_libraries(lidar_dda_test PRIVATE lidar_model)
    add_test(NAME lidar_dda_test COMMAND lidar_dda_test)
endif()

ament_package()
