#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "moving_robot/common/position.hpp"

namespace moving_robot::common {

using ObjectID = int;

enum class ObjectType : std::uint8_t {
    Unknown = 0,
    Robot = 1,
    Barrier = 2,
};

struct CellSnapshot {
    std::optional<ObjectID> occupant;
    std::vector<ObjectID> trail_robot_ids;
    ObjectType occupant_type = ObjectType::Unknown;
};

struct PlaygroundSnapshot {
    int width;
    int height;
    std::vector<CellSnapshot> cells;
};

struct ObsticleSnapshot {
    int width;
    int height;
    // The owner must keep these row-major cells alive while the view is in use.
    std::span<const std::int8_t> cells;

    bool contains(Position position) const noexcept {
        return position.x >= 0 && position.x < width && position.y >= 0 && position.y < height;
    }

    // The position must be within the grid.
    bool is_occupied(Position position) const noexcept {
        const auto index = static_cast<std::size_t>(position.y) * width + position.x;
        return cells[index] > 0;
    }
};

}  // namespace moving_robot::common
