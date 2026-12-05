#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

#include "moving_robot/common/snapshots.hpp"
#include "moving_robot/common/position.hpp"
#include "moving_robot/simulation/environment_generator.hpp"
#include "moving_robot/simulation/road_generator.hpp"
#include "moving_robot/simulation/trail.hpp"

namespace moving_robot::simulation {

template <int Width, int Height>
class Playground {
    static_assert(Width > 0 && Height > 0, "Playground dimensions must be positive");

    public:
        explicit Playground(
            int trail_lifetime_seconds = 5,
            std::uint32_t environment_seed = 1337,
            EnvironmentGeneratorConfig environment_config = {}
        );

        common::ObjectID register_robot(common::Position preferred_spawn);
        bool remove_robot(common::ObjectID robot_id);

        bool is_registered_robot(common::ObjectID robot_id) const;
        std::optional<common::Position> robot_position(common::ObjectID robot_id) const;
        // Whole seconds since departure, 0 if occupied by this robot, or -1 if untracked.
        int robot_last_visited(common::ObjectID robot_id, const common::Position& position) const;

        bool queue_robot_move(common::ObjectID robot_id, common::Directions delta);
        bool next_tick();

        std::vector<common::ObjectID> move_grid();

        common::Position clip_to_bounds(common::Position position) const;
        bool is_free(int x, int y) const;
        common::PlaygroundSnapshot snapshot() const;

    private:
        using Occupant = std::optional<common::ObjectID>;
        static constexpr auto terrain_id = std::numeric_limits<common::ObjectID>::max();

        struct Cell {
            Occupant occupant;

            void mark_departure(common::ObjectID robot_id, std::chrono::seconds lifetime);
            void clear_trail(common::ObjectID robot_id);
            bool expire_trails(Trail::Clock::time_point now, std::chrono::seconds lifetime);
            const std::unordered_map<common::ObjectID, Trail>& visits() const;

        private:
            std::unordered_map<common::ObjectID, Trail> robot_visits;
        };

        struct RobotMoveCommand {
            common::ObjectID robot_id;
            common::Directions direction;
        };

        void execute_robot_moves(
            const std::vector<Occupant>& snapshot,
            std::vector<Occupant>& next_occupants
        );
        bool commit_robot_tick(const std::vector<Occupant>& next_occupants);
        void lift_robots();
        void rotate_grid();
        void insert_new_row(int logical_y);
        std::vector<common::ObjectID> place_robots_back();

        // Caller must hold actions_mutex.
        bool remove_robot_locked(common::ObjectID robot_id, bool clear_occupant);

        bool contains(int x, int y) const;
        common::ObjectID generate_object_id();
        std::size_t index(int x, int y) const;

        mutable std::mutex actions_mutex;

        static constexpr std::size_t cell_count =
            static_cast<std::size_t>(Width) * static_cast<std::size_t>(Height);
        static constexpr float default_road_width =
            std::min(static_cast<float>(Width), std::max(2.0F, 0.1F * Width));
        std::chrono::seconds trail_lifetime_;
        std::array<Cell, cell_count> world_{};
        std::size_t bottom_row_ = 0;
        RoadGenerator road_generator_{
            Width, default_road_width, std::min((Width - default_road_width) / 2.0F, 50.0F), 0.01F, 1337
        };
        std::int64_t next_global_y_ = Height;

        std::unordered_map<common::ObjectID, common::Position> robot_positions_;
        common::ObjectID last_object_id_ = 0;
        std::deque<RobotMoveCommand> robot_move_queue_;
};

}  // namespace moving_robot::simulation

#include "moving_robot/simulation/playground.tpp"
