#pragma once

#include <optional>

#include "moving_robot/common/directions.hpp"
#include "moving_robot/common/position.hpp"

namespace moving_robot::control {

class Robot {
    public:
        struct InputResult {
            bool keep_running;
            std::optional<common::Directions> direction;
        };

        explicit Robot(common::Position preferred_spawn = {0, 0});
        common::Position preferred_spawn() const;
        InputResult handle_input(int key) const;

    private:
        common::Position preferred_spawn_;
};

}  // namespace moving_robot::control
