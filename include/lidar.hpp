#pragma once

#include <cstddef>
#include <vector>

#include "position.hpp"

struct ObsticleSnapshot;

struct LidarConfig {
    int ray_count = 180;
    int range_cells = 20;
    int worker_count = 6;
};

class Lidar {
    public:
        struct RayStep {
            Position offset;
            double entry_distance_cells;
        };

        using RayPath = std::vector<RayStep>;

        explicit Lidar(LidarConfig config = {});
        const LidarConfig& config() const noexcept;
        const std::vector<RayPath>& ray_paths() const noexcept;

        // The snapshot and resolution must be valid, and the origin must be inside the grid.
        std::vector<float> scan(const ObsticleSnapshot& snapshot, Position origin, double resolution) const;

    private:
        float measure_ray(
            const ObsticleSnapshot& snapshot,
            Position origin,
            std::size_t ray_index,
            double resolution
        ) const;

        LidarConfig config_;
        std::vector<RayPath> ray_paths_;
};
