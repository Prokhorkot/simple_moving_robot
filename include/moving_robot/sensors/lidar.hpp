#pragma once

#include <cstddef>
#include <vector>

#include "moving_robot/common/position.hpp"

namespace moving_robot::common {
struct ObsticleSnapshot;
}

namespace moving_robot::sensors {

struct LidarConfig {
    int ray_count = 720;
    int range_cells = 100;
    int worker_count = 2;
};

class Lidar {
    public:
        struct RayStep {
            common::Position offset;
            double entry_distance_cells;
        };

        using RayPath = std::vector<RayStep>;

        explicit Lidar(LidarConfig config = {});
        const LidarConfig& config() const noexcept;
        const std::vector<RayPath>& ray_paths() const noexcept;

        // The snapshot and resolution must be valid, and the origin must be inside the grid.
        std::vector<float> scan(const common::ObsticleSnapshot& snapshot, common::Position origin, double resolution) const;

    private:
        float measure_ray(
            const common::ObsticleSnapshot& snapshot,
            common::Position origin,
            std::size_t ray_index,
            double resolution
        ) const;

        LidarConfig config_;
        std::vector<RayPath> ray_paths_;
};

}  // namespace moving_robot::sensors
