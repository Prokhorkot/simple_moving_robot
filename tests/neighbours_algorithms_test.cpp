#include "moving_robot/perception/neighbours_algorithms/brute_force_neighbour_search.hpp"
#include "moving_robot/perception/neighbours_algorithms/kd_tree_neighbour_search.hpp"

#include <array>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace {
    using moving_robot::perception::BruteForceNeighbourSearch;
    using moving_robot::perception::KdTreeNeighbourSearch;
    using moving_robot::perception::KNearest;
    using moving_robot::perception::NeighbourSearch;
    using moving_robot::perception::Point2D;
    using moving_robot::perception::Radius;
    using moving_robot::perception::SearchCriteria;

    constexpr std::array points{
        Point2D{1.0, 0.0}, Point2D{0.8, 0.8}, Point2D{0.0, 0.0}, Point2D{0.0, 0.0}
    };

    void expect_neighbours(
        const NeighbourSearch& search, std::size_t query_index, SearchCriteria criteria,
        const std::vector<std::size_t>& expected
    ) {
        if (search.find_neighbours(query_index, criteria) != expected) {
            throw std::runtime_error("unexpected neighbour indices");
        }
    }

    void expect_nearest_neighbour(
        const NeighbourSearch& search, const Point2D& query, std::size_t point_index, double distance_m
    ) {
        const auto result = search.find_nearest_neighbour(query);
        if (!result || result->point_index != point_index || result->distance_m != distance_m) {
            throw std::runtime_error("unexpected nearest neighbour index or distance");
        }
    }

    void expect_empty_target(const NeighbourSearch& search) {
        if (search.find_nearest_neighbour(Point2D{0.0, 0.0})) {
            throw std::runtime_error("unexpected nearest neighbour in an empty cloud");
        }
    }

    void test_nearest_neighbour(NeighbourSearch& search) {
        search.prepare({});
        expect_empty_target(search);

        constexpr std::array singleton{Point2D{3.0, 4.0}};
        search.prepare(singleton);
        expect_nearest_neighbour(search, Point2D{0.0, 0.0}, 0, 5.0);

        constexpr std::array target{
            Point2D{-1.0, 0.0}, Point2D{1.0, 0.0}, Point2D{-1.0, 0.0}, Point2D{9.0, 0.0}
        };
        constexpr std::array queries{
            Point2D{0.0, 0.0}, Point2D{-1.0, 0.0}, Point2D{12.0, 4.0}, Point2D{1.0, 0.0}
        };
        search.prepare(target);
        expect_nearest_neighbour(search, queries[0], 0, 1.0);
        expect_nearest_neighbour(search, queries[1], 0, 0.0);
        expect_nearest_neighbour(search, queries[2], 3, 5.0);
        expect_nearest_neighbour(search, queries[3], 1, 0.0);

        constexpr std::array replacement{Point2D{15.0, 0.0}, Point2D{3.0, 0.0}};
        search.prepare(replacement);
        expect_nearest_neighbour(search, queries[0], 1, 3.0);

        constexpr double max = std::numeric_limits<double>::max();
        constexpr std::array distant_points{Point2D{-max, 0.0}, Point2D{-max / 2.0, 0.0}};
        search.prepare(distant_points);
        expect_nearest_neighbour(search, Point2D{max, 0.0}, 1, std::numeric_limits<double>::infinity());

        // The left child matches first, but the equally distant right child has the lower input index.
        constexpr std::array split_tie{Point2D{3.0, 4.0}, Point2D{-3.0, 4.0}, Point2D{0.0, 10.0}};
        search.prepare(split_tie);
        expect_nearest_neighbour(search, Point2D{0.0, 0.0}, 0, 5.0);

        search.prepare({});
        expect_empty_target(search);
    }

    void compare_nearest_neighbour_queries(NeighbourSearch& brute_force, NeighbourSearch& kd_tree) {
        std::mt19937 generator{32};
        std::uniform_int_distribution<int> target_coordinate{-100, 100};
        std::uniform_int_distribution<int> query_coordinate{-200, 200};
        std::vector<Point2D> queries;
        for (std::size_t index = 0; index < 256; ++index) {
            queries.push_back(Point2D{query_coordinate(generator) / 8.0, query_coordinate(generator) / 8.0});
        }
        queries.push_back(Point2D{30.0, -30.0});

        for (const std::size_t cloud_size : {1, 2, 17, 64, 257}) {
            std::vector<Point2D> cloud;
            cloud.reserve(cloud_size);
            for (std::size_t index = 0; index < cloud_size; ++index) {
                cloud.push_back(Point2D{target_coordinate(generator) / 8.0, target_coordinate(generator) / 8.0});
            }
            cloud.back() = cloud.front();
            brute_force.prepare(cloud);
            kd_tree.prepare(cloud);
            for (const Point2D& query : queries) {
                const auto expected = brute_force.find_nearest_neighbour(query);
                if (!expected) {
                    throw std::runtime_error("brute-force search returned no match for a populated cloud");
                }
                expect_nearest_neighbour(kd_tree, query, expected->point_index, expected->distance_m);
            }
            expect_nearest_neighbour(kd_tree, cloud.front(), 0, 0.0);
        }
    }

    void compare_radius_queries(
        NeighbourSearch& brute_force, NeighbourSearch& kd_tree, std::span<const Point2D> cloud
    ) {
        brute_force.prepare(cloud);
        kd_tree.prepare(cloud);
        for (std::size_t index = 0; index < cloud.size(); ++index) {
            for (const double radius : {0.5, 1.0, 2.0, 10.0}) {
                expect_neighbours(kd_tree, index, Radius{radius}, brute_force.find_neighbours(index, Radius{radius}));
            }
        }
    }
}

int main() {
    try {
        BruteForceNeighbourSearch brute_force;
        NeighbourSearch& search = brute_force;
        search.prepare(points);
        expect_neighbours(search, 2, Radius{1.0}, {0, 2, 3});
        expect_neighbours(search, 2, Radius{0.5}, {2, 3});
        expect_neighbours(search, 1, Radius{1.0}, {0, 1});
        expect_neighbours(search, 2, KNearest{1}, {});

        constexpr std::array replacement_points{Point2D{5.0, 0.0}, Point2D{9.0, 0.0}};
        search.prepare(replacement_points);
        expect_neighbours(search, 0, Radius{1.0}, {0});

        KdTreeNeighbourSearch kd_tree;
        compare_radius_queries(brute_force, kd_tree, points);
        constexpr std::array split_points{
            Point2D{-2.0, 0.0}, Point2D{0.0, 0.0}, Point2D{1.0, 0.0}, Point2D{2.0, 0.0},
            Point2D{1.0, 1.0}, Point2D{1.0, -1.0}, Point2D{0.0, 0.0}
        };
        compare_radius_queries(brute_force, kd_tree, split_points);
        compare_radius_queries(brute_force, kd_tree, replacement_points);
        compare_radius_queries(brute_force, kd_tree, {});
        constexpr std::array singleton{Point2D{50.0, 50.0}};
        compare_radius_queries(brute_force, kd_tree, singleton);
        expect_neighbours(kd_tree, 0, KNearest{1}, {});

        test_nearest_neighbour(brute_force);
        test_nearest_neighbour(kd_tree);
        compare_nearest_neighbour_queries(brute_force, kd_tree);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
