#include "moving_robot/simulation/road_generator.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
    using moving_robot::simulation::RoadBoundaries;
    using moving_robot::simulation::RoadGenerator;

    bool same_boundaries(RoadBoundaries first, RoadBoundaries second) {
        return first.left == second.left && first.right == second.right;
    }

    void check_seeded_geometry() {
        const RoadGenerator road{100, 20.0F, 30.0F, 0.02F, 17};
        const RoadGenerator same_seed{100, 20.0F, 30.0F, 0.02F, 17};
        const RoadGenerator other_seed{100, 20.0F, 30.0F, 0.02F, 23};
        std::array<RoadBoundaries, 201> samples;
        for (int row = 0; row <= 200; ++row) {
            samples[row] = road.get_boundaries(row);
        }

        bool different_seed_changes_geometry = false;
        for (int row = 200; row >= 0; --row) {
            if (!same_boundaries(samples[row], same_seed.get_boundaries(row))) {
                throw std::runtime_error("road geometry depends on sample order");
            }
            different_seed_changes_geometry |= !same_boundaries(samples[row], other_seed.get_boundaries(row));
        }
        if (!different_seed_changes_geometry) {
            throw std::runtime_error("changing the seed did not change the road geometry");
        }
    }

    void check_straight_geometry() {
        const RoadGenerator road{101, 20.0F, 0.0F, 0.02F, 17};
        for (int row : {-50, 0, 50}) {
            if (!same_boundaries(road.get_boundaries(row), {40.5F, 60.5F})) {
                throw std::runtime_error("zero amplitude must produce a centered straight road");
            }
        }

        const RoadGenerator full_width{100, 100.0F, 30.0F, 0.02F, 17};
        if (!same_boundaries(full_width.get_boundaries(25), {0.0F, 100.0F})) {
            throw std::runtime_error("full-width road must span the grid");
        }
    }

    void expect_in_bounds_with_fixed_width(RoadBoundaries edges) {
        if (!(edges.left >= 0.0F && edges.right <= 100.0F &&
              std::abs((edges.right - edges.left) - 20.0F) <= 1e-5F)) {
            throw std::runtime_error("road must stay in bounds and preserve its width");
        }
    }

    void check_bounded_geometry() {
        const RoadGenerator road{100, 20.0F, 200.0F, 0.13F, 17};
        bool reaches_left_edge = false;
        bool reaches_right_edge = false;
        for (int row = -200; row <= 200; ++row) {
            const RoadBoundaries edges = road.get_boundaries(row);
            expect_in_bounds_with_fixed_width(edges);
            reaches_left_edge |= edges.left == 0.0F;
            reaches_right_edge |= edges.right == 100.0F;
        }
        if (!reaches_left_edge || !reaches_right_edge) {
            throw std::runtime_error("large-amplitude samples did not exercise both clamps");
        }

        const RoadGenerator high_frequency{100, 20.0F, 200.0F, std::nextafter(1.0F, 0.0F), 17};
        expect_in_bounds_with_fixed_width(high_frequency.get_boundaries(std::numeric_limits<int>::min()));
        expect_in_bounds_with_fixed_width(high_frequency.get_boundaries(std::numeric_limits<int>::max()));
    }

    void expect_invalid(int grid_width, float road_width, float amplitude, float frequency) {
        try {
            RoadGenerator{grid_width, road_width, amplitude, frequency, 17};
        } catch (const std::invalid_argument&) {
            return;
        }
        throw std::runtime_error("invalid road generator settings were accepted");
    }

    void check_invalid_settings() {
        constexpr float infinity = std::numeric_limits<float>::infinity();
        constexpr float nan = std::numeric_limits<float>::quiet_NaN();
        expect_invalid(0, 20.0F, 30.0F, 0.02F);
        expect_invalid(100, 0.0F, 30.0F, 0.02F);
        expect_invalid(100, 101.0F, 30.0F, 0.02F);
        expect_invalid(100, nan, 30.0F, 0.02F);
        expect_invalid(100, 20.0F, -1.0F, 0.02F);
        expect_invalid(100, 20.0F, infinity, 0.02F);
        expect_invalid(100, 20.0F, 30.0F, 0.0F);
        expect_invalid(100, 20.0F, 30.0F, 1.0F);
        expect_invalid(100, 20.0F, 30.0F, nan);
    }
}

int main() {
    try {
        check_seeded_geometry();
        check_straight_geometry();
        check_bounded_geometry();
        check_invalid_settings();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
