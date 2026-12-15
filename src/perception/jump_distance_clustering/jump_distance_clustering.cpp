#include "moving_robot/perception/jump_distance_clustering/jump_distance_clustering.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace moving_robot::perception {

JumpDistanceClustering::JumpDistanceClustering(
    std::size_t min_cluster_size, double angle_increment_rad, bool full_turn, double base_jump_distance_m,
    double angular_spacing_multiplier, std::size_t max_skipped_beams
)
    : min_cluster_size_{min_cluster_size},
      angle_increment_rad_{std::abs(angle_increment_rad)},
      full_turn_{full_turn},
      base_jump_distance_m_{base_jump_distance_m},
      angular_spacing_multiplier_{angular_spacing_multiplier},
      max_skipped_beams_{max_skipped_beams} {
    if (!std::isfinite(base_jump_distance_m_) || base_jump_distance_m_ <= 0.0) {
        throw std::invalid_argument("base_jump_distance_m must be finite and positive");
    }
    if (!std::isfinite(angular_spacing_multiplier_) || angular_spacing_multiplier_ < 0.0) {
        throw std::invalid_argument("angular_spacing_multiplier must be finite and nonnegative");
    }
    if (min_cluster_size_ == 0) {
        throw std::invalid_argument("min_cluster_size must be at least one");
    }
}

std::vector<JumpDistanceClustering::Cluster> JumpDistanceClustering::cluster(std::span<const Beam> beams) const {
    std::vector<Cluster> clusters;
    std::size_t first_valid = 0;
    std::size_t last_valid = 0;
    for (std::size_t i = 0; i < beams.size(); ++i) {
        const Beam& beam = beams[i];
        if (!beam || !std::isfinite(beam->x) || !std::isfinite(beam->y)) {
            continue;
        }

        if (clusters.empty()) {
            first_valid = i;
            clusters.emplace_back();
        } else if (!can_join(*beams[last_valid], *beam, i - last_valid - 1)) {
            clusters.emplace_back();
        }
        clusters.back().push_back(*beam);
        last_valid = i;
    }

    if (full_turn_ && clusters.size() > 1 &&
        can_join(*beams[last_valid], *beams[first_valid], beams.size() - last_valid - 1 + first_valid)) {
        // Preserve circular beam order within the merged cluster.
        Cluster& first = clusters.front();
        Cluster& last = clusters.back();
        last.insert(last.end(), first.begin(), first.end());
        first = std::move(last);
        clusters.pop_back();
    }

    std::erase_if(clusters, [this](const Cluster& cluster) { return cluster.size() < min_cluster_size_; });
    return clusters;
}

bool JumpDistanceClustering::can_join(const Point2D& first, const Point2D& second, std::size_t skipped_beams) const {
    if (skipped_beams > max_skipped_beams_) {
        return false;
    }
    const double nearer_range_m = std::min(std::hypot(first.x, first.y), std::hypot(second.x, second.y));
    const double angular_separation_rad = (skipped_beams + 1) * angle_increment_rad_;
    const double threshold_m = base_jump_distance_m_ +
        angular_spacing_multiplier_ * nearer_range_m * angular_separation_rad;
    return std::hypot(second.x - first.x, second.y - first.y) <= threshold_m;
}

}  // namespace moving_robot::perception
