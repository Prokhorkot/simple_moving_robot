cmake_minimum_required(VERSION 3.16)

if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(lidar_benchmarks LANGUAGES CXX)
    find_package(OpenMP REQUIRED)
    set(src ../src)
    add_library(offline_models STATIC
        ${src}/common/position.cpp
        ${src}/simulation/environment_generator.cpp
        ${src}/sensors/lidar.cpp
        ${src}/perception/jump_distance_clustering/scan_projection.cpp
        ${src}/perception/neighbours_algorithms/brute_force_neighbour_search.cpp
        ${src}/perception/neighbours_algorithms/kd_tree_neighbour_search.cpp
        ${src}/perception/euclidean_clustering/euclidean_clustering.cpp
    )
    target_include_directories(offline_models PUBLIC ../include)
    target_compile_features(offline_models PUBLIC cxx_std_20)
    target_link_libraries(offline_models PUBLIC OpenMP::OpenMP_CXX)
    set(models offline_models)
else()
    set(models playground_model lidar_model scan_projection_model neighbours_algorithms euclidean_clustering_model)
endif()

find_package(benchmark CONFIG REQUIRED)
add_executable(neighbour_search_benchmark neighbour_search_benchmark.cpp)
target_compile_features(neighbour_search_benchmark PRIVATE cxx_std_20)
target_link_libraries(neighbour_search_benchmark PRIVATE ${models} benchmark::benchmark)
