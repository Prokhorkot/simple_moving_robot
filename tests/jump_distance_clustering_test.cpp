#include "moving_robot/perception/jump_distance_clustering/jump_distance_clustering.hpp"
#include "moving_robot/perception/jump_distance_clustering/scan_projection.hpp"

#include <array>
#include <cmath>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace {
    using moving_robot::perception::JumpDistanceClustering;
    using moving_robot::perception::Point2D;
    using moving_robot::perception::project_scan;
    using Beam = JumpDistanceClustering::Beam;

    Point2D point_at(double range_m, double angle_rad) {
        return {range_m * std::cos(angle_rad), range_m * std::sin(angle_rad)};
    }

    void expect_point(const Beam& beam, Point2D expected) {
        constexpr double tolerance_m = 1e-9;
        if (beam && std::hypot(beam->x - expected.x, beam->y - expected.y) <= tolerance_m) {
            return;
        }
        throw std::runtime_error("unexpected projected point");
    }

    void check_scan_projection() {
        constexpr float infinity = std::numeric_limits<float>::infinity();
        constexpr float nan = std::numeric_limits<float>::quiet_NaN();
        const std::array ranges{1.0F, infinity, nan, 0.5F, 4.0F, 3.0F};
        constexpr double quarter_turn = std::numbers::pi / 2.0;
        const auto beams = project_scan(ranges, quarter_turn, -quarter_turn, 1.0, 3.0);
        if (beams.size() != ranges.size() || beams[1] || beams[2] || beams[3] || beams[4]) {
            throw std::runtime_error("projection must preserve missing beam positions");
        }
        expect_point(beams.front(), {0.0, 1.0});
        expect_point(beams.back(), {3.0, 0.0});
    }

    void expect_sizes(
        const char* label, const std::vector<JumpDistanceClustering::Cluster>& clusters,
        std::initializer_list<std::size_t> sizes
    ) {
        if (clusters.size() != sizes.size()) {
            throw std::runtime_error(label);
        }
        std::size_t i = 0;
        for (const std::size_t size : sizes) {
            if (clusters[i++].size() != size) {
                throw std::runtime_error(label);
            }
        }
    }

    void check_jumps() {
        const JumpDistanceClustering adaptive(1, 0.6);
        const std::array<Beam, 2> depth_jump{point_at(1.0, 0.0), point_at(3.0, 0.6)};
        expect_sizes("threshold uses nearer return", adaptive.cluster(depth_jump), {1, 1});

        const JumpDistanceClustering fixed(1, 0.1, /*full_turn=*/false, 0.25, /*angular_spacing_multiplier=*/0.0);
        const std::array<Beam, 3> jumps{Point2D{1.0, 0.0}, Point2D{1.25, 0.0}, Point2D{1.75, 0.0}};
        expect_sizes("threshold is inclusive", fixed.cluster(jumps), {2, 1});
    }

    void check_missing_beams() {
        const JumpDistanceClustering adaptive(1, 0.1);
        const std::array<Beam, 6> beams{
            point_at(10.0, 0.0), Beam{}, point_at(10.0, 0.2), Beam{}, Beam{}, point_at(10.0, 0.5)
        };
        expect_sizes("bridge one beam with the actual angular separation", adaptive.cluster(beams), {2, 1});

        const JumpDistanceClustering no_skips(1, 0.1, /*full_turn=*/false, 0.10, 1.5, /*max_skipped_beams=*/0);
        expect_sizes("zero skipped beams forces a split", no_skips.cluster(beams), {1, 1, 1});

        const JumpDistanceClustering min_size(3, 0.1);
        expect_sizes("missing beams do not count toward minimum size", min_size.cluster(beams), {});

        const double nan = std::numeric_limits<double>::quiet_NaN();
        const std::array<Beam, 3> invalid{point_at(10.0, 0.0), Point2D{nan, 0.0}, point_at(10.0, 0.2)};
        expect_sizes("non-finite point counts as a missing beam", adaptive.cluster(invalid), {2});
    }

    void check_full_turn() {
        constexpr double step = std::numbers::pi / 4.0;
        const JumpDistanceClustering jdc(2, step);
        const JumpDistanceClustering partial_scan(2, step, /*full_turn=*/false);
        std::array<Beam, 8> beams{};
        expect_sizes("all beams missing", jdc.cluster(beams), {});
        expect_sizes("empty scan", jdc.cluster({}), {});
        beams[1] = point_at(1.0, step);
        beams[4] = point_at(4.0, 4 * step);
        beams[7] = point_at(1.0, 7 * step);

        const auto clusters = jdc.cluster(beams);
        expect_sizes("merge across a missing seam beam before size filtering", clusters, {2});
        if (clusters.front().front().y >= 0.0 || clusters.front().back().y <= 0.0) {
            throw std::runtime_error("merged cluster must follow circular scan order");
        }
        expect_sizes("partial scan keeps its endpoints separate", partial_scan.cluster(beams), {});

        beams[1].reset();
        beams[2] = point_at(1.0, 2 * step);
        expect_sizes("too many missing beams across the seam", jdc.cluster(beams), {});
    }
}

int main() {
    try {
        check_scan_projection();
        check_jumps();
        check_missing_beams();
        check_full_turn();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
