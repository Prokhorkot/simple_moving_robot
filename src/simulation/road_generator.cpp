#include "moving_robot/simulation/road_generator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace moving_robot::simulation {

RoadGenerator::RoadGenerator(
        int grid_width, float road_width, float noise_amplitude, float noise_frequency, int seed
): grid_width_{static_cast<double>(grid_width)},
   half_road_width_{road_width / 2.0},
   noise_amplitude_{noise_amplitude},
   noise_{seed} {
    if (grid_width <= 0) {
        throw std::invalid_argument("grid width must be positive");
    }
    if (!std::isfinite(road_width) || road_width <= 0.0F || road_width > grid_width_) {
        throw std::invalid_argument("road width must be finite, positive, and at most the grid width");
    }
    if (!std::isfinite(noise_amplitude) || noise_amplitude < 0.0F) {
        throw std::invalid_argument("noise amplitude must be finite and nonnegative");
    }
    if (!std::isfinite(noise_frequency) || noise_frequency <= 0.0F || noise_frequency >= 1.0F) {
        throw std::invalid_argument("noise frequency must be finite and between 0 and 1 (exclusive)");
    }

    noise_.SetNoiseType(FastNoiseLite::NoiseType_Perlin);
    noise_.SetFrequency(noise_frequency);
}

RoadBoundaries RoadGenerator::get_boundaries(int global_y) const {
    const double sample = noise_.GetNoise(0.0, static_cast<double>(global_y));
    const double center = std::clamp(
        grid_width_ / 2.0 + noise_amplitude_ * sample, half_road_width_, grid_width_ - half_road_width_);
    return {
        static_cast<float>(center - half_road_width_),
        static_cast<float>(center + half_road_width_)
    };
}

}  // namespace moving_robot::simulation
