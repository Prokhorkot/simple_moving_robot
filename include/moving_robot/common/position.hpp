#pragma once

#include <string>

#include "moving_robot/common/directions.hpp"

namespace moving_robot::common {

struct Position {
    int x;
    int y;
    Position operator+(Directions direction) const;
    bool operator==(const Position&) const;
    bool operator!=(const Position&) const;
};

std::string to_string(const Position& position);

}  // namespace moving_robot::common
