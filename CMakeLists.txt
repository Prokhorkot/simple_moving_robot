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

include(FetchContent)
FetchContent_Declare(fastnoise_lite
    GIT_REPOSITORY https://github.com/Auburn/FastNoiseLite.git
    GIT_TAG 7ccfbc16eb1c932568f177d63a9ba51d89bbe516 # v1.1.1
)
FetchContent_MakeAvailable(fastnoise_lite)

add_library(fastnoise_lite INTERFACE)
add_library(FastNoiseLite::FastNoiseLite ALIAS fastnoise_lite)
target_include_directories(fastnoise_lite SYSTEM INTERFACE "${fastnoise_lite_SOURCE_DIR}/Cpp")

add_library(common_model STATIC src/common/position.cpp)
target_include_directories(common_model PUBLIC include)
target_compile_features(common_model PUBLIC cxx_std_20)

add_library(playground_model STATIC
    src/simulation/environment_generator.cpp
    src/simulation/trail.cpp
)
target_link_libraries(playground_model PUBLIC common_model Threads::Threads)
target_compile_definitions(playground_model PUBLIC
    MOVING_ROBOT_PLAYGROUND_WIDTH=${MOVING_ROBOT_PLAYGROUND_WIDTH}
    MOVING_ROBOT_PLAYGROUND_HEIGHT=${MOVING_ROBOT_PLAYGROUND_HEIGHT}
)

add_library(road_generator_model STATIC src/simulation/road_generator.cpp)
target_include_directories(road_generator_model PUBLIC include)
target_compile_features(road_generator_model PUBLIC cxx_std_20)
target_link_libraries(road_generator_model PUBLIC FastNoiseLite::FastNoiseLite)
# FastNoiseLite's Perlin hashing relies on signed integer wraparound.
target_compile_options(road_generator_model PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-fwrapv>
)
target_link_libraries(playground_model PUBLIC road_generator_model)

add_library(lidar_model STATIC src/sensors/lidar.cpp)
target_link_libraries(lidar_model PUBLIC common_model PRIVATE OpenMP::OpenMP_CXX)

add_library(scan_projection_model STATIC src/perception/jump_distance_clustering/scan_projection.cpp)
target_include_directories(scan_projection_model PUBLIC include)
target_compile_features(scan_projection_model PUBLIC cxx_std_20)

add_library(jump_distance_clustering_model STATIC src/perception/jump_distance_clustering/jump_distance_clustering.cpp)
target_include_directories(jump_distance_clustering_model PUBLIC include)
target_compile_features(jump_distance_clustering_model PUBLIC cxx_std_20)

add_library(neighbours_algorithms STATIC
    src/perception/neighbours_algorithms/brute_force_neighbour_search.cpp
    src/perception/neighbours_algorithms/kd_tree_neighbour_search.cpp
)
target_include_directories(neighbours_algorithms PUBLIC include)
target_compile_features(neighbours_algorithms PUBLIC cxx_std_20)

add_library(euclidean_clustering_model STATIC src/perception/euclidean_clustering/euclidean_clustering.cpp)
target_include_directories(euclidean_clustering_model PUBLIC include)
target_compile_features(euclidean_clustering_model PUBLIC cxx_std_20)
target_link_libraries(euclidean_clustering_model PRIVATE neighbours_algorithms)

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

add_library(clustering_node_lib STATIC src/perception/clustering_node.cpp)
target_link_libraries(clustering_node_lib
    PUBLIC
        euclidean_clustering_model rclcpp::rclcpp sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
        visualization_msgs::visualization_msgs__rosidl_typesupport_cpp
    PRIVATE
        scan_projection_model
)

add_executable(robot_node src/control/robot_node.cpp src/control/robot.cpp src/control/wake_pipe.cpp)
target_include_directories(robot_node PRIVATE ${CURSES_INCLUDE_DIRS})
target_link_libraries(robot_node PRIVATE
    common_model lidar_node_lib clustering_node_lib rclcpp::rclcpp "${cpp_typesupport}" Threads::Threads ${CURSES_LIBRARIES}
)

add_executable(renderer_node src/visualisation/renderer_node.cpp src/visualisation/renderer.cpp)
target_include_directories(renderer_node PRIVATE src/control ${CURSES_INCLUDE_DIRS})
target_link_libraries(renderer_node PRIVATE common_model rclcpp::rclcpp "${cpp_typesupport}" ${CURSES_LIBRARIES})

install(TARGETS playground_node robot_node renderer_node lidar_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    enable_testing()
    add_executable(jump_distance_clustering_test tests/jump_distance_clustering_test.cpp)
    target_link_libraries(jump_distance_clustering_test PRIVATE jump_distance_clustering_model scan_projection_model)
    add_test(NAME jump_distance_clustering_test COMMAND jump_distance_clustering_test)

    add_executable(euclidean_clustering_test tests/euclidean_clustering_test.cpp)
    target_link_libraries(euclidean_clustering_test PRIVATE euclidean_clustering_model)
    add_test(NAME euclidean_clustering_test COMMAND euclidean_clustering_test)

    add_executable(neighbours_algorithms_test tests/neighbours_algorithms_test.cpp)
    target_link_libraries(neighbours_algorithms_test PRIVATE neighbours_algorithms)
    add_test(NAME neighbours_algorithms_test COMMAND neighbours_algorithms_test)

    add_executable(lidar_dda_test tests/lidar_dda_test.cpp)
    target_link_libraries(lidar_dda_test PRIVATE lidar_model)
    add_test(NAME lidar_dda_test COMMAND lidar_dda_test)

    add_executable(road_generator_test tests/road_generator_test.cpp)
    target_link_libraries(road_generator_test PRIVATE road_generator_model)
    add_test(NAME road_generator_test COMMAND road_generator_test)

    add_executable(playground_environment_test tests/playground_environment_test.cpp)
    target_link_libraries(playground_environment_test PRIVATE playground_model)
    add_test(NAME playground_environment_test COMMAND playground_environment_test)
endif()

option(BUILD_BENCHMARKS "Build offline LiDAR benchmarks" OFF)
if(BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

ament_package()
