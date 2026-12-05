#include "moving_robot/simulation/playground.hpp"

#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
    using moving_robot::common::Directions;
    using moving_robot::common::ObjectType;
    using moving_robot::common::Position;
    using moving_robot::simulation::EnvironmentGenerator;
    using moving_robot::simulation::EnvironmentGeneratorConfig;
    using moving_robot::simulation::Playground;
    using moving_robot::simulation::RoadGenerator;

    void expect(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    void check_polygon_startup_and_idle_ticks() {
        constexpr int width = 32;
        constexpr int height = 17;
        constexpr std::uint32_t seed = 42;
        EnvironmentGeneratorConfig config;
        config.target_occupancy_ratio = 0.25;

        EnvironmentGenerator generator{width, height, seed, config};
        const auto generated_cells = generator.generate();
        expect(!generated_cells.empty(), "fixture must generate polygon cells");
        std::vector<bool> expected_terrain(width * height);
        for (const Position cell : generated_cells) {
            expected_terrain[cell.y * width + cell.x] = true;
        }

        Playground<width, height> playground{5, seed, config};
        for (int tick = 0; tick < 5; ++tick) {
            const auto snapshot = playground.snapshot();
            expect(snapshot.width == width && snapshot.height == height &&
                snapshot.cells.size() == expected_terrain.size(), "snapshot must have the configured dimensions");
            for (std::size_t i = 0; i < snapshot.cells.size(); ++i) {
                const auto& cell = snapshot.cells[i];
                expect(cell.occupant.has_value() == expected_terrain[i], "snapshot must match the generated terrain");
                if (expected_terrain[i]) {
                    expect(cell.occupant_type == ObjectType::Barrier, "polygon cells must be barriers");
                }
            }
            expect(!playground.next_tick(), "an idle tick must leave the terrain stationary");
        }
    }

    void check_free_movement_and_map_edges() {
        EnvironmentGeneratorConfig config;
        config.target_occupancy_ratio = 0.0;
        Playground<3, 2> playground{5, 42, config};
        const auto id = playground.register_robot({0, 0});
        expect(id == 1 && playground.robot_position(id) == Position{0, 0}, "robot must take its free spawn");

        playground.queue_robot_move(id, Directions::Left);
        playground.next_tick();
        expect(playground.robot_position(id) == Position{0, 0}, "robot must stay within the map");

        playground.queue_robot_move(id, Directions::Right);
        playground.next_tick();
        expect(playground.robot_position(id) == Position{1, 0}, "robot must move into a free cell");
        expect(playground.robot_last_visited(id, {0, 0}) >= 0, "movement must leave a departure trail");
    }

    void check_polygon_collision_and_registration() {
        constexpr int width = 32;
        constexpr int height = 17;
        Playground<width, height> playground;
        for (int y = 0; y < height; ++y) {
            for (int x = 1; x < width; ++x) {
                const bool left_is_free = playground.is_free(x - 1, y);
                const bool right_is_free = playground.is_free(x, y);
                if (left_is_free == right_is_free) {
                    continue;
                }

                const Position spawn{left_is_free ? x - 1 : x, y};
                const Position barrier{left_is_free ? x : x - 1, y};
                const auto id = playground.register_robot(spawn);
                expect(id == 1, "terrain must not consume robot IDs");
                playground.queue_robot_move(id, left_is_free ? Directions::Right : Directions::Left);
                playground.next_tick();
                expect(playground.robot_position(id) == spawn, "robot must not enter a polygon obstacle");

                const auto fallback_id = playground.register_robot(barrier);
                const auto fallback = playground.robot_position(fallback_id);
                expect(fallback && *fallback != barrier && *fallback != spawn,
                    "registration must fall back to an unoccupied cell when the preferred cell is blocked");
                return;
            }
        }
        throw std::runtime_error("fixture must contain neighboring free and barrier cells");
    }

    void check_manual_scroll() {
        constexpr int width = 20;
        constexpr int height = 2;
        EnvironmentGeneratorConfig config;
        config.target_occupancy_ratio = 0.0;
        Playground<width, height> playground{5, 42, config};
        const RoadGenerator road{width, 2.0F, 9.0F, 0.01F, 1337};
        const auto incoming = road.get_boundaries(height);
        const int barrier_x = incoming.left > 0.5 ? 0 : width - 1;
        const auto id = playground.register_robot({barrier_x, height - 1});
        expect(playground.move_grid() == std::vector{id}, "manual scrolling must still report a collision");
        expect(!playground.is_registered_robot(id), "manual scrolling must remove the collided robot");

        const auto snapshot = playground.snapshot();
        for (int x = 0; x < width; ++x) {
            const double center = x + 0.5;
            const bool barrier = center < incoming.left || center >= incoming.right;
            expect((snapshot.cells[(height - 1) * width + x].occupant_type == ObjectType::Barrier) == barrier,
                "the first manual scroll must insert the road row at global index Height");
        }
    }
}

int main() {
    try {
        check_polygon_startup_and_idle_ticks();
        check_free_movement_and_map_edges();
        check_polygon_collision_and_registration();
        check_manual_scroll();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
