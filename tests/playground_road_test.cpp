#include "moving_robot/simulation/playground.hpp"

#include <iostream>
#include <stdexcept>

namespace {
    using moving_robot::common::Directions;
    using moving_robot::common::ObjectType;
    using moving_robot::common::Position;
    using moving_robot::simulation::Playground;
    using moving_robot::simulation::RoadGenerator;

    void expect(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    void check_scrolling_road() {
        constexpr int width = 30;
        constexpr int height = 7;
        Playground<width, height> playground{5, 10.0F};
        Playground<width, height> same_seed{5, 10.0F};
        const RoadGenerator geometry{width, 10.0F, 10.0F, 0.01F, 1337};
        for (int scroll = 0; scroll <= 5 * height; ++scroll) {
            const auto snapshot = playground.snapshot();
            const auto repeated_snapshot = same_seed.snapshot();
            for (int y = 0; y < height; ++y) {
                const auto edges = geometry.get_boundaries(scroll + y);
                bool connected_to_row_below = y == 0;
                for (int x = 0; x < width; ++x) {
                    const auto i = y * width + x;
                    const double center = x + 0.5;
                    const bool terrain = center < edges.left || center >= edges.right;
                    const auto& cell = snapshot.cells[i];
                    expect(cell.occupant.has_value() == terrain, "row does not match the global road geometry");
                    expect(cell.occupant == repeated_snapshot.cells[i].occupant, "same seed must reproduce terrain");
                    if (terrain) {
                        expect(cell.occupant_type == ObjectType::Barrier, "terrain must be a barrier");
                    } else if (y > 0 && !snapshot.cells[i - width].occupant) {
                        connected_to_row_below = true;
                    }
                }
                expect(connected_to_row_below, "adjacent rows must share a drivable column");
            }
            playground.move_grid();
            same_seed.move_grid();
        }
    }

    void check_small_grids() {
        Playground<1, 2> single_column;
        Playground<2, 2> two_columns;
        for (int scroll = 0; scroll < 200; ++scroll) {
            expect(single_column.is_free(0, 0) && single_column.is_free(0, 1), "single column must stay open");
            expect(two_columns.is_free(0, 0) && two_columns.is_free(1, 0), "two-column road must stay connected");
            single_column.move_grid();
            two_columns.move_grid();
        }
    }

    void check_registration_and_movement() {
        Playground<10, 4> playground{5, 4.0F, 0.0F};
        const auto id = playground.register_robot({3, 0});
        expect(id == 1, "terrain must not consume robot IDs");
        const auto fallback_id = playground.register_robot({0, 0});
        const auto fallback = playground.robot_position(fallback_id);
        expect(fallback && fallback->x >= 3 && fallback->x <= 6, "fallback registration must stay on the road");
        expect(playground.remove_robot(fallback_id), "fallback robot must be registered");

        playground.queue_robot_move(id, Directions::Left);
        playground.next_tick();
        expect(playground.robot_position(id) == Position{3, 0}, "robot must not enter terrain");
        playground.queue_robot_move(id, Directions::Right);
        playground.next_tick();
        expect(playground.robot_position(id) == Position{4, 0}, "robot must move inside the road");
    }

    void check_scroll_collision() {
        constexpr int width = 20;
        Playground<width, 2> playground{5, 8.0F, 8.0F, 0.2F, 17};
        const RoadGenerator geometry{width, 8.0F, 8.0F, 0.2F, 17};
        for (int scroll = 0; scroll < 50; ++scroll) {
            const auto incoming = geometry.get_boundaries(scroll + 1);
            for (int x = 0; x < width; ++x) {
                const double center = x + 0.5;
                if (!playground.is_free(x, 0) || (center >= incoming.left && center < incoming.right)) {
                    continue;
                }
                const auto id = playground.register_robot({x, 0});
                const auto failed = playground.move_grid();
                const auto snapshot = playground.snapshot();
                expect(failed.size() == 1 && failed.front() == id, "scroll must report the collision");
                expect(!playground.is_registered_robot(id), "scroll must remove the robot");
                expect(snapshot.cells[x].occupant_type == ObjectType::Barrier && !playground.is_free(x, 0),
                    "scroll collision must preserve terrain");
                return;
            }
            playground.move_grid();
        }
        throw std::runtime_error("test road did not produce a scroll collision");
    }
}

int main() {
    try {
        check_scrolling_road();
        check_small_grids();
        check_registration_and_movement();
        check_scroll_collision();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
