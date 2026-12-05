#include "moving_robot/simulation/environment_generator.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <numbers>
#include <queue>
#include <stdexcept>
#include <utility>

namespace moving_robot::simulation {

namespace {
    using ScanlineSpan = std::pair<int, int>;

    constexpr int min_cell_coordinate = std::numeric_limits<int>::min();
    constexpr int max_cell_coordinate = std::numeric_limits<int>::max();

    void add_scanline_span(std::vector<ScanlineSpan>& spans, long double left, long double right) {
        const long double first = std::max<long double>(std::ceil(left), min_cell_coordinate);
        const long double last = std::min<long double>(std::floor(right), max_cell_coordinate);
        if (first <= last) {
            spans.emplace_back(static_cast<int>(first), static_cast<int>(last));
        }
    }
}

EnvironmentGenerator::EnvironmentGenerator(
    int width, int height, std::uint32_t seed, EnvironmentGeneratorConfig config
) : width_{width}, height_{height}, config_{config}, random_engine_{seed} {
    if (width_ <= 0 || height_ <= 0 ||
        static_cast<std::size_t>(width_) > distance_field_.max_size() / static_cast<std::size_t>(height_)) {
        throw std::invalid_argument("environment dimensions must describe a positive, representable grid");
    }
    if (!std::isfinite(config_.target_occupancy_ratio) ||
        config_.target_occupancy_ratio < 0.0 || config_.target_occupancy_ratio > 1.0) {
        throw std::invalid_argument("target occupancy ratio must be between 0 and 1");
    }
    if (config_.min_object_width <= 0 || config_.min_object_height <= 0) {
        throw std::invalid_argument("minimum object dimensions must be positive");
    }
    if (config_.min_vertices < 3 || config_.max_vertices < config_.min_vertices) {
        throw std::invalid_argument("vertex counts must be ordered and at least 3");
    }
    if (!std::isfinite(config_.min_radius) || !std::isfinite(config_.max_radius) ||
        config_.min_radius <= 0.0 || config_.max_radius < config_.min_radius) {
        throw std::invalid_argument("polygon radii must be finite, positive, and ordered");
    }
    if (config_.min_object_spacing < 0 || config_.max_placement_attempts < 0 ||
        config_.max_placement_attempts_per_polygon < 0) {
        throw std::invalid_argument("object spacing and placement attempt limits must be nonnegative");
    }
}

std::vector<common::Position> EnvironmentGenerator::generate() {
    const std::size_t cell_count = static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
    distance_field_.assign(cell_count, std::numeric_limits<int>::max());

    std::vector<common::Position> occupied_cells;
    if (config_.max_placement_attempts_per_polygon == 0) {
        return occupied_cells;
    }

    const RadiusRange radius_range{config_.min_radius, config_.max_radius};
    int consecutive_failures = 0;
    while (consecutive_failures < config_.max_placement_attempts &&
        static_cast<double>(occupied_cells.size()) / static_cast<double>(cell_count) <
            config_.target_occupancy_ratio) {
        const auto vertices = generate_polygon(radius_range);
        const auto local_cells = rasterize_polygon(vertices);
        const auto placement = find_best_placement(local_cells);
        if (!placement) {
            ++consecutive_failures;
            continue;
        }

        occupied_cells.insert(occupied_cells.end(), placement->begin(), placement->end());
        update_distance_field(*placement);
        consecutive_failures = 0;
    }
    return occupied_cells;
}

std::vector<EnvironmentGenerator::Vertex> EnvironmentGenerator::generate_polygon(RadiusRange radius_range) {
    constexpr double full_turn = 2.0 * std::numbers::pi;
    std::uniform_int_distribution<int> pick_vertex_count{config_.min_vertices, config_.max_vertices};
    std::uniform_real_distribution<double> pick_start_angle{0.0, full_turn};
    std::uniform_real_distribution<double> pick_radius{radius_range.min, radius_range.max};

    const int vertex_count = pick_vertex_count(random_engine_);
    const double start_angle = pick_start_angle(random_engine_);
    const double angle_step = full_turn / vertex_count;

    std::vector<Vertex> vertices;
    vertices.reserve(static_cast<std::size_t>(vertex_count));
    for (int i = 0; i < vertex_count; ++i) {
        const double angle = start_angle + i * angle_step;
        const double radius = pick_radius(random_engine_);
        vertices.push_back({radius * std::cos(angle), radius * std::sin(angle)});
    }
    return vertices;
}

std::vector<common::Position> EnvironmentGenerator::rasterize_polygon(std::span<const Vertex> vertices) const {
    if (vertices.size() < 3) {
        return {};
    }

    const auto [bottom, top] = std::ranges::minmax_element(vertices, {}, &Vertex::y);
    const double first_row = std::max<double>(std::ceil(bottom->y), min_cell_coordinate);
    const double last_row = std::min<double>(std::floor(top->y), max_cell_coordinate);
    if (first_row > last_row) {
        return {};
    }

    std::vector<common::Position> cells;
    std::vector<long double> intersections;
    std::vector<ScanlineSpan> spans;
    for (double scan_y = first_row; scan_y <= last_row; ++scan_y) {
        intersections.clear();
        spans.clear();

        Vertex previous = vertices.back();
        for (const Vertex current : vertices) {
            Vertex lower = previous;
            Vertex upper = current;
            previous = current;
            if (lower.y > upper.y) {
                std::swap(lower, upper);
            }
            if (scan_y < lower.y || scan_y > upper.y) {
                continue;
            }

            if (lower.y == upper.y) {
                add_scanline_span(spans, std::min(lower.x, upper.x), std::max(lower.x, upper.x));
            } else if (scan_y == upper.y) {
                // Upper endpoints belong to the boundary and are excluded from parity crossings.
                add_scanline_span(spans, upper.x, upper.x);
            } else {
                const long double above_lower = static_cast<long double>(scan_y) - lower.y;
                const long double below_upper = static_cast<long double>(upper.y) - scan_y;
                // Divide once to preserve integer crossings on lattice edges.
                intersections.push_back((below_upper * lower.x + above_lower * upper.x) /
                    (above_lower + below_upper));
            }
        }

        std::ranges::sort(intersections);
        for (std::size_t i = 0; i + 1 < intersections.size(); i += 2) {
            add_scanline_span(spans, intersections[i], intersections[i + 1]);
        }

        std::ranges::sort(spans);
        const int cell_y = static_cast<int>(scan_y);
        std::int64_t first_unfilled_x = min_cell_coordinate;
        for (const auto& [first, last] : spans) {
            for (std::int64_t x = std::max<std::int64_t>(first, first_unfilled_x); x <= last; ++x) {
                cells.push_back({static_cast<int>(x), cell_y});
            }
            first_unfilled_x = std::max(first_unfilled_x, static_cast<std::int64_t>(last) + 1);
        }
    }
    return cells;
}

std::vector<common::Position> EnvironmentGenerator::sample_positions() {
    std::vector<common::Position> eligible_centers;
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            const common::Position center{x, y};
            if (distance_at(center) > config_.min_object_spacing) {
                eligible_centers.push_back(center);
            }
        }
    }

    constexpr int batch_size = 20;
    std::vector<common::Position> sampled_centers;
    std::sample(eligible_centers.begin(), eligible_centers.end(), std::back_inserter(sampled_centers),
        batch_size, random_engine_);
    return sampled_centers;
}

std::vector<common::Position> EnvironmentGenerator::transform_object(
    std::span<const common::Position> local_cells, common::Position center
) const {
    std::vector<common::Position> world_cells;
    world_cells.reserve(local_cells.size());
    for (const common::Position local_cell : local_cells) {
        if (const auto world_cell = to_world_cell(local_cell, center)) {
            world_cells.push_back(*world_cell);
        }
    }
    return world_cells;
}

bool EnvironmentGenerator::validate_object(std::span<const common::Position> world_cells) const {
    const int minimum_distance = std::max(1, config_.min_object_spacing);
    return !world_cells.empty() && evaluate_placement(world_cells, {0, 0}) >= minimum_distance;
}

int EnvironmentGenerator::evaluate_placement(
    std::span<const common::Position> local_cells, common::Position center
) const {
    int minimum_distance = std::numeric_limits<int>::max();
    for (const common::Position local_cell : local_cells) {
        if (const auto world_cell = to_world_cell(local_cell, center)) {
            minimum_distance = std::min(minimum_distance, distance_at(*world_cell));
        }
    }
    return minimum_distance;
}

std::optional<std::vector<common::Position>> EnvironmentGenerator::find_best_placement(
    std::span<const common::Position> local_cells
) {
    if (local_cells.empty()) {
        return std::nullopt;
    }

    for (int attempt = 0; attempt < config_.max_placement_attempts_per_polygon; ++attempt) {
        const auto centers = sample_positions();
        if (centers.empty()) {
            break;
        }
        const auto best_center = std::ranges::max_element(centers, {}, [this](common::Position center) {
            return distance_at(center);
        });
        auto world_cells = transform_object(local_cells, *best_center);
        if (validate_object(world_cells)) {
            return world_cells;
        }
    }
    return std::nullopt;
}

void EnvironmentGenerator::update_distance_field(std::span<const common::Position> world_cells) {
    std::queue<common::Position> frontier;
    for (const common::Position cell : world_cells) {
        int& distance = distance_field_[index(cell)];
        if (distance != 0) {
            distance = 0;
            frontier.push(cell);
        }
    }

    constexpr common::Position neighbor_offsets[] = {
        {-1, -1}, {0, -1}, {1, -1},
        {-1, 0},           {1, 0},
        {-1, 1},  {0, 1},  {1, 1},
    };
    while (!frontier.empty()) {
        const common::Position cell = frontier.front();
        frontier.pop();
        const int candidate_distance = distance_at(cell) + 1;

        for (const common::Position offset : neighbor_offsets) {
            if (const auto neighbor = to_world_cell(offset, cell)) {
                int& neighbor_distance = distance_field_[index(*neighbor)];
                if (candidate_distance < neighbor_distance) {
                    neighbor_distance = candidate_distance;
                    frontier.push(*neighbor);
                }
            }
        }
    }
}

std::optional<common::Position> EnvironmentGenerator::to_world_cell(
    common::Position local_cell, common::Position center
) const {
    const std::int64_t x = static_cast<std::int64_t>(center.x) + local_cell.x;
    const std::int64_t y = static_cast<std::int64_t>(center.y) + local_cell.y;
    if (x < 0 || x >= width_ || y < 0 || y >= height_) {
        return std::nullopt;
    }
    return common::Position{static_cast<int>(x), static_cast<int>(y)};
}

std::size_t EnvironmentGenerator::index(common::Position world_cell) const {
    return static_cast<std::size_t>(world_cell.y) * static_cast<std::size_t>(width_) +
        static_cast<std::size_t>(world_cell.x);
}

int EnvironmentGenerator::distance_at(common::Position world_cell) const {
    return distance_field_[index(world_cell)];
}

}  // namespace moving_robot::simulation
