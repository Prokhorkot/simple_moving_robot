#include "moving_robot/perception/neighbours_algorithms/brute_force_neighbour_search.hpp"
#include "moving_robot/perception/neighbours_algorithms/kd_tree_neighbour_search.hpp"

#include <array>
#include <iostream>
#include <stdexcept>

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
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
