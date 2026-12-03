#pragma once

#include "moving_robot/common/snapshots.hpp"
#include <ncurses.h>

namespace moving_robot::visualisation {

class Renderer {
    public:
        void draw_frame(
            const common::PlaygroundSnapshot& snapshot,
            const char* status = "[q to quit]"
        ) const;

    private:
        static chtype symbol_for(common::ObjectType type);
};

}  // namespace moving_robot::visualisation
