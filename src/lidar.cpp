#include "lidar.hpp"
#include "snapshots.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

namespace {
    constexpr int max_range_cells = std::numeric_limits<int>::max() / 4;

    Position round_ray_endpoint(double x, double y) {
        return {static_cast<int>(std::lround(x)), static_cast<int>(std::lround(y))};
    }

    Lidar::RayPath trace_ray(Position endpoint) {
        const int dx = std::abs(endpoint.x);
        const int dy = -std::abs(endpoint.y);

        const int sx = endpoint.x < 0 ? -1 : 1;
        const int sy = endpoint.y < 0 ? -1 : 1;

        int err = dx + dy;
        Position cell{0, 0};
        Lidar::RayPath path;

        while (cell.x != endpoint.x || cell.y != endpoint.y) {
            const int e2 = 2 * err;
            if (e2 >= dy) {
                err += dy;
                cell.x += sx;
            }
            if (e2 <= dx) {
                err += dx;
                cell.y += sy;
            }
            path.push_back(cell);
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
    if (!std::isfinite(config_.meters_per_cell) || config_.meters_per_cell <= 0.0) {
        throw std::invalid_argument("meters_per_cell must be finite and positive");
    }
    if (config_.worker_count <= 0) {
        throw std::invalid_argument("worker_count must be positive");
    }

    ray_paths_.reserve(config_.ray_count);
    for (int ray = 0; ray < config_.ray_count; ++ray) {
        const double angle = 2.0 * std::numbers::pi * ray / config_.ray_count;
        const Position endpoint = round_ray_endpoint(
            config_.range_cells * std::cos(angle),
            -config_.range_cells * std::sin(angle));

        ray_paths_.push_back(trace_ray(endpoint));
    }
}

const LidarConfig& Lidar::config() const noexcept {
    return config_;
}

const std::vector<Lidar::RayPath>& Lidar::ray_paths() const noexcept {
    return ray_paths_;
}

std::vector<float> Lidar::scan(const PlaygroundSnapshot& snapshot, Position origin) const {
    if (snapshot.width <= 0 || snapshot.height <= 0) {
        throw std::invalid_argument("snapshot dimensions must be positive");
    }
    const std::size_t width = static_cast<std::size_t>(snapshot.width);
    const std::size_t height = static_cast<std::size_t>(snapshot.height);
    if (snapshot.cells.size() / width != height || snapshot.cells.size() % width != 0) {
        throw std::invalid_argument("snapshot cell count does not match its dimensions");
    }
    if (origin.x < 0 || origin.x >= snapshot.width || origin.y < 0 || origin.y >= snapshot.height) {
        throw std::invalid_argument("scan origin is outside the snapshot");
    }

    const std::size_t ray_count = static_cast<std::size_t>(config_.ray_count);
    std::vector<float> ranges(ray_count);

    const int workers = std::min(config_.worker_count, config_.ray_count);
    #pragma omp parallel for schedule(static) num_threads(workers) if(workers > 1)
    for (std::size_t ray_index = 0; ray_index < ray_count; ++ray_index) {
        ranges[ray_index] = measure_ray(snapshot, origin, ray_index);
    }
    return ranges;
}

float Lidar::measure_ray(
    const PlaygroundSnapshot& snapshot,
    Position origin,
    std::size_t ray_index
) const {
    for (const Position& offset : ray_paths_[ray_index]) {
        const double distance = std::hypot(offset.x, offset.y);
        if (distance > config_.range_cells) {
            break;
        }

        const bool outside = offset.x < -origin.x || offset.x >= snapshot.width - origin.x ||
                             offset.y < -origin.y || offset.y >= snapshot.height - origin.y;
        if (outside) {
            return static_cast<float>(distance * config_.meters_per_cell);
        }

        const int x = origin.x + offset.x;
        const int y = origin.y + offset.y;
        const std::size_t index = static_cast<std::size_t>(y) * snapshot.width + x;
        if (snapshot.cells[index].occupant) {
            return static_cast<float>(distance * config_.meters_per_cell);
        }
    }

    return std::numeric_limits<float>::infinity();
}
