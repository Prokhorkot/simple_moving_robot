#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace moving_robot::perception {

struct Point2D {
    double x;
    double y;
};

class JumpDistanceClustering {
    public:
        using Beam = std::optional<Point2D>;
        using Cluster = std::vector<Point2D>;

        // The base distance must be finite and positive, the multiplier finite and nonnegative,
        // the angle increment finite, and the minimum cluster size at least one.
        JumpDistanceClustering(
            std::size_t min_cluster_size, double angle_increment_rad, bool full_turn = true,
            double base_jump_distance_m = 0.20, double angular_spacing_multiplier = 1.5,
            std::size_t max_skipped_beams = 1
        );

        // Beams are in scan order, with points in meters relative to the sensor.
        // Non-finite points count as missing beams.
        // Consecutive valid returns can join if the number of skipped beams is within the limit
        // and their Cartesian distance is at most:
        // base_jump_distance_m + angular_spacing_multiplier * nearer_range_m * angular_separation_rad.
        // The angular separation is (skipped_beams + 1) * abs(angle_increment_rad).
        // Apply the same rule across the seam of a full turn. Only valid returns count toward minimum size.
        std::vector<Cluster> cluster(std::span<const Beam> beams) const;

    private:
        bool can_join(const Point2D& first, const Point2D& second, std::size_t skipped_beams) const;

        std::size_t min_cluster_size_;
        double angle_increment_rad_;
        bool full_turn_;
        double base_jump_distance_m_;
        double angular_spacing_multiplier_;
        std::size_t max_skipped_beams_;
};

}  // namespace moving_robot::perception
