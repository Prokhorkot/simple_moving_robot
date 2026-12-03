#include "moving_robot/sensors/lidar.hpp"
#include "moving_robot/common/snapshots.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

namespace moving_robot::sensors {

using common::ObsticleSnapshot;
using common::Position;

namespace {
    constexpr int max_range_cells = std::numeric_limits<int>::max() / 4;

    bool same_crossing(double a, double b) {
        constexpr double tolerance = 8.0 * std::numeric_limits<double>::epsilon();
        return std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= tolerance * std::max(a, b);
    }

    Lidar::RayPath trace_ray(double angle, double range_cells) {
        const double dx = std::cos(angle);
        const double dy = std::sin(angle);
        const int step_x = dx < 0.0 ? -1 : 1;
        const int step_y = dy < 0.0 ? -1 : 1;
        const double infinity = std::numeric_limits<double>::infinity();
        const double delta_x = dx == 0.0 ? infinity : 1.0 / std::abs(dx);
        const double delta_y = dy == 0.0 ? infinity : 1.0 / std::abs(dy);

        // The sensor starts halfway to the first boundary on each axis.
        double next_x = 0.5 * delta_x;
        double next_y = 0.5 * delta_y;
        Position cell{0, 0};
        Lidar::RayPath path;

        while (true) {
            const double entry = std::min(next_x, next_y);
            if (entry > range_cells && !same_crossing(entry, range_cells)) {
                break;
            }

            const bool corner = same_crossing(next_x, next_y);
            const bool cross_x = corner || next_x < next_y;
            const bool cross_y = corner || next_y < next_x;
            if (cross_x) {
                cell.x += step_x;
                next_x = (std::abs(cell.x) + 0.5) * delta_x;
            }
            if (cross_y) {
                cell.y += step_y;
                next_y = (std::abs(cell.y) + 0.5) * delta_y;
            }
            path.push_back({cell, std::min(entry, range_cells)});
        }
        return path;
    }
}

Lidar::Lidar(LidarConfig config): config_{config} {
    if (config_.ray_count <= 0) {
        throw std::invalid_argument("ray_count must be positive");
    }
    if (config_.range_cells <= 0 || config_.range_cells > max_range_cells) {
        throw std::invalid_argument(
            "range_cells must be between 1 and " + std::to_string(max_range_cells));
    }
    if (config_.worker_count <= 0) {
        throw std::invalid_argument("worker_count must be positive");
    }

    ray_paths_.reserve(config_.ray_count);
    for (int ray = 0; ray < config_.ray_count; ++ray) {
        const double angle = 2.0 * std::numbers::pi * ray / config_.ray_count;
        ray_paths_.push_back(trace_ray(angle, config_.range_cells));
    }
}

const LidarConfig& Lidar::config() const noexcept {
    return config_;
}

const std::vector<Lidar::RayPath>& Lidar::ray_paths() const noexcept {
    return ray_paths_;
}

std::vector<float> Lidar::scan(const ObsticleSnapshot& snapshot, Position origin, double resolution) const {
    const std::size_t ray_count = static_cast<std::size_t>(config_.ray_count);
    std::vector<float> ranges(ray_count);

    const int workers = std::min(config_.worker_count, config_.ray_count);
    #pragma omp parallel for schedule(static) num_threads(workers) if(workers > 1)
    for (std::size_t ray_index = 0; ray_index < ray_count; ++ray_index) {
        ranges[ray_index] = measure_ray(snapshot, origin, ray_index, resolution);
    }
    return ranges;
}

float Lidar::measure_ray(
    const ObsticleSnapshot& snapshot,
    Position origin,
    std::size_t ray_index,
    double resolution
) const {
    for (const auto& step : ray_paths_[ray_index]) {
        const Position cell{origin.x + step.offset.x, origin.y + step.offset.y};
        if (!snapshot.contains(cell) || snapshot.is_occupied(cell)) {
            return static_cast<float>(step.entry_distance_cells * resolution);
        }
    }

    return std::numeric_limits<float>::infinity();
}

}  // namespace moving_robot::sensors
