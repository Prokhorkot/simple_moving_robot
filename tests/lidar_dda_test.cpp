#include "moving_robot/sensors/lidar.hpp"
#include "moving_robot/common/snapshots.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
    using moving_robot::common::ObsticleSnapshot;
    using moving_robot::common::Position;
    using moving_robot::sensors::Lidar;

    struct Grid {
        Grid(int width, int height)
            : width{width}, height{height}, cells(static_cast<std::size_t>(width) * height) {}

        void occupy(Position cell) {
            cells[static_cast<std::size_t>(cell.y) * width + cell.x] = 100;
        }

        ObsticleSnapshot snapshot() const {
            return {width, height, cells};
        }

        int width;
        int height;
        std::vector<std::int8_t> cells;
    };

    void expect_range(const char* label, float actual, double expected) {
        if (actual == expected || std::abs(actual - expected) <= 1e-6) {
            return;
        }
        throw std::runtime_error(std::string{label} + ": expected " + std::to_string(expected) +
            ", got " + std::to_string(actual));
    }

    void check_grid_edges() {
        Grid grid(7, 4);
        const Position origin{1, 1};
        grid.occupy(origin);
        const auto ranges = Lidar({4, 8, 1}).scan(grid.snapshot(), origin, 0.25);
        expect_range("east edge", ranges[0], 5.5 * 0.25);
        expect_range("north edge", ranges[1], 2.5 * 0.25);
        expect_range("west edge", ranges[2], 1.5 * 0.25);
        expect_range("south edge", ranges[3], 1.5 * 0.25);
    }

    void check_shallow_and_steep_rays() {
        Grid grid(9, 9);
        grid.occupy({5, 4});
        grid.occupy({4, 5});
        grid.occupy({6, 5});
        const Lidar lidar({12, 4, 1});
        const auto ranges = lidar.scan(grid.snapshot(), {4, 4}, 1.0);
        expect_range("adjacent east face", ranges[0], 0.5);
        expect_range("30 degree east face", ranges[1], 1.0 / std::sqrt(3.0));
        expect_range("60 degree north face", ranges[2], 1.0 / std::sqrt(3.0));
        expect_range("adjacent north face", ranges[3], 0.5);

        const auto parallel = Lidar({12, 4, 4}).scan(grid.snapshot(), {4, 4}, 1.0);
        if (parallel != ranges) {
            throw std::runtime_error("serial and parallel ranges differ");
        }
    }

    void check_diagonal_corner() {
        Grid grid(9, 9);
        grid.occupy({5, 4});
        grid.occupy({4, 5});
        const Lidar lidar({8, 2, 1});
        expect_range("corner-only side cells", lidar.scan(grid.snapshot(), {4, 4}, 1.0)[1],
            std::numeric_limits<double>::infinity());

        grid.occupy({5, 5});
        expect_range("diagonal cell entry", lidar.scan(grid.snapshot(), {4, 4}, 1.0)[1], std::sqrt(0.5));

        const Grid single_cell(1, 1);
        expect_range("diagonal exit at grid corner",
            lidar.scan(single_cell.snapshot(), {0, 0}, 1.0)[1], std::sqrt(0.5));
    }

    void check_range_limit() {
        Grid grid(9, 9);
        grid.occupy({5, 5});
        grid.occupy({3, 5});
        grid.occupy({6, 4});
        const auto ranges = Lidar({12, 1, 1}).scan(grid.snapshot(), {4, 4}, 1.0);
        expect_range("east face beyond range", ranges[0], std::numeric_limits<double>::infinity());
        expect_range("60 degree entry at maximum range", ranges[2], 1.0);
        expect_range("120 degree entry at maximum range", ranges[4], 1.0);
    }
}

int main() {
    try {
        check_grid_edges();
        check_shallow_and_steep_rays();
        check_diagonal_corner();
        check_range_limit();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
