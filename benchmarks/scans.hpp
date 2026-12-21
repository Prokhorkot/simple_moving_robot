#pragma once

#include <iomanip>
#include <limits>
#include <numbers>
#include <ostream>
#include <stdexcept>
#include <utility>
#include <vector>

#include "moving_robot/common/snapshots.hpp"
#include "moving_robot/perception/jump_distance_clustering/scan_projection.hpp"
#include "moving_robot/sensors/lidar.hpp"
#include "moving_robot/simulation/environment_generator.hpp"

namespace moving_robot::benchmarks {

struct Scan {
    int rays;
    int id;
    float increment;
    std::vector<perception::Point2D> points;
};

inline std::vector<Scan> generate_scans(std::ostream* csv = nullptr) {
    constexpr int size = 100;
    constexpr int seed = 1337;
    constexpr common::Position poses[] = {
        {1, 10}, {12, 1}, {8, 3}, {21, 9}, {32, 10},
        {23, 16}, {30, 20}, {45, 12}, {9, 21}, {43, 21}
    };
    std::vector<std::int8_t> cells(size * size);
    for (auto p : simulation::EnvironmentGenerator(size, size, seed).generate()) {
        cells[p.y * size + p.x] = 100;
    }
    const common::ObsticleSnapshot grid{size, size, cells};
    if (csv) {
        *csv << "scan_id,x,y,ray_count,angle_min,angle_increment,range_min,range_max,beam_index,range\n"
             << std::setprecision(std::numeric_limits<float>::max_digits10);
    }

    std::vector<Scan> scans;
    for (int rays : {90, 180, 360, 720, 1080, 1440, 2880, 5760}) {
        const sensors::Lidar lidar({rays, 20, 1});
        const float increment = static_cast<float>(2.0 * std::numbers::pi / rays);
        int id = 0;
        for (auto pose : poses) {
            if (grid.is_occupied(pose)) {
                throw std::runtime_error("Benchmark pose intersects terrain");
            }
            const auto ranges = lidar.scan(grid, pose, 1.0);
            if (csv) {
                for (int i = 0; i < rays; ++i) {
                    *csv << rays << '-' << id << ',' << pose.x << ',' << pose.y << ',' << rays
                         << ",0," << increment << ",0.5,20," << i << ',' << ranges[i] << '\n';
                }
            }
            Scan scan{rays, id++, increment, {}};
            for (const auto& beam : perception::project_scan(ranges, 0, increment, 0.5, 20)) {
                if (beam) {
                    scan.points.push_back(*beam);
                }
            }
            if (scan.points.empty()) {
                throw std::runtime_error("Empty benchmark scan");
            }
            scans.push_back(std::move(scan));
        }
    }
    return scans;
}

}  // namespace moving_robot::benchmarks
