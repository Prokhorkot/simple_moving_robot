#pragma once

#include <cstddef>
#include <vector>

#include "position.hpp"

struct PlaygroundSnapshot;

struct LidarConfig {
    int ray_count = 8;
    int range_cells = 20;
    double meters_per_cell = 0.25;
    int worker_count = 1;
};

class Lidar {
    public:
        using RayPath = std::vector<Position>;

        explicit Lidar(LidarConfig config = {});
        const LidarConfig& config() const noexcept;
        const std::vector<RayPath>& ray_paths() const noexcept;
        std::vector<float> scan(const PlaygroundSnapshot& snapshot, Position origin) const;

    private:
        float measure_ray(
            const PlaygroundSnapshot& snapshot,
            Position origin,
            std::size_t ray_index
        ) const;

        LidarConfig config_;
        std::vector<RayPath> ray_paths_;
};
