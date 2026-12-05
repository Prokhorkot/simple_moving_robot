#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <random>
#include <span>
#include <vector>

#include "moving_robot/common/position.hpp"

namespace moving_robot::simulation {

struct EnvironmentGeneratorConfig {
    double target_occupancy_ratio = 0.15;

    int min_object_width = 2;
    int min_object_height = 2;

    int min_vertices = 3;
    int max_vertices = 8;

    double min_radius = 2.0;
    double max_radius = 5.0;

    int min_object_spacing = 2;

    int max_placement_attempts = 10;              // Consecutive polygons that fail to place.
    int max_placement_attempts_per_polygon = 20;  // Batches of centers for one polygon.
};

class EnvironmentGenerator {
    public:
        EnvironmentGenerator(
            int width, int height, std::uint32_t seed, EnvironmentGeneratorConfig config = {}
        );

        // Generates a fresh map and returns its occupied cells in playground coordinates.
        std::vector<common::Position> generate();

    private:
        struct Vertex {
            double x;
            double y;
        };

        struct RadiusRange {
            double min;
            double max;
        };

        std::vector<Vertex> generate_polygon(RadiusRange radius_range);
        // Vertices must be finite. Integer local cell centers on the boundary are included.
        std::vector<common::Position> rasterize_polygon(std::span<const Vertex> vertices) const;

        std::vector<common::Position> sample_positions();
        std::vector<common::Position> transform_object(
            std::span<const common::Position> local_cells, common::Position center
        ) const;
        bool validate_object(std::span<const common::Position> world_cells) const;
        // Returns the minimum distance under the in-bounds cells, or INT_MAX if none remain.
        // The distance field must contain one entry per map cell.
        int evaluate_placement(
            std::span<const common::Position> local_cells, common::Position center
        ) const;
        std::optional<std::vector<common::Position>> find_best_placement(
            std::span<const common::Position> local_cells
        );

        // Adds in-bounds obstacle cells to the existing Chebyshev distance field.
        void update_distance_field(std::span<const common::Position> world_cells);

        std::optional<common::Position> to_world_cell(common::Position local_cell, common::Position center) const;
        std::size_t index(common::Position world_cell) const;
        int distance_at(common::Position world_cell) const;

        int width_;
        int height_;
        EnvironmentGeneratorConfig config_;
        std::mt19937 random_engine_;
        std::vector<int> distance_field_;
};

}  // namespace moving_robot::simulation
