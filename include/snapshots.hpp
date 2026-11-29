#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "position.hpp"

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
    std::vector<bool> occupied;

    std::size_t index(Position position) const noexcept {
        return static_cast<std::size_t>(position.y) * width + position.x;
    }

    Position invert_index(std::size_t cell_index) const noexcept {
        return {
            static_cast<int>(cell_index % width),
            static_cast<int>(cell_index / width),
        };
    }
};
