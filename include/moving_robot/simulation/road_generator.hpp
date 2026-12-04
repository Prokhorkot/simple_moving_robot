#pragma once

#include <FastNoiseLite.h>

namespace moving_robot::simulation {

struct RoadBoundaries {
    float left;
    float right;
};

class RoadGenerator {
    public:
        // Width and amplitude are in cells. Frequency is in noise units per row.
        RoadGenerator(int grid_width, float road_width, float noise_amplitude, float noise_frequency, int seed);

        // Returns grid-edge coordinates for the given longitudinal row.
        RoadBoundaries get_boundaries(int global_y) const;

    private:
        double grid_width_;
        double half_road_width_;
        float noise_amplitude_;
        FastNoiseLite noise_;
};

}  // namespace moving_robot::simulation
