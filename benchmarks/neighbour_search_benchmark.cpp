#include <benchmark/benchmark.h>

#include <iostream>
#include <memory>
#include <string>
#include <string_view>

#include "moving_robot/perception/euclidean_clustering/euclidean_clustering.hpp"
#include "moving_robot/perception/neighbours_algorithms/brute_force_neighbour_search.hpp"
#include "moving_robot/perception/neighbours_algorithms/kd_tree_neighbour_search.hpp"
#include "scans.hpp"

namespace {
    using namespace moving_robot::perception;
    using moving_robot::benchmarks::Scan;
    using Backend = EuclideanClustering::SearchBackend;

    enum class Stage { prepare, query, total, cluster };

    struct Workload {
        const Scan& scan;
        EuclideanClustering clustering;
        std::vector<Radius> radii;
        double mean_neighbours = 0;

        // Only validate cases selected by the benchmark filter, once across repetitions.
        void validate(int radius_cm) {
            if (!radii.empty()) {
                return;
            }
            BruteForceNeighbourSearch brute;
            KdTreeNeighbourSearch tree;
            brute.prepare(scan.points);
            tree.prepare(scan.points);
            std::size_t count = 0;
            for (std::size_t i = 0; i < scan.points.size(); ++i) {
                Radius radius{radius_cm ? radius_cm / 100.0 : clustering.search_radius(scan.points[i])};
                radii.push_back(radius);
                const auto expected = brute.find_neighbours(i, radius);
                if (tree.find_neighbours(i, radius) != expected) {
                    throw std::runtime_error("Neighbour mismatch at point " + std::to_string(i));
                }
                count += expected.size();
            }
            mean_neighbours = static_cast<double>(count) / scan.points.size();
        }
    };

    void measure(benchmark::State& state, const Workload& work, Backend backend, Stage stage) {
        const auto& points = work.scan.points;
        BruteForceNeighbourSearch brute;
        KdTreeNeighbourSearch tree;
        NeighbourSearch& search = backend == Backend::kd_tree ? static_cast<NeighbourSearch&>(tree) : brute;
        if (stage == Stage::query) {
            search.prepare(points);
        }
        for (auto _ : state) {
            if (stage == Stage::cluster) {
                auto clusters = work.clustering.cluster(points, backend);
                benchmark::DoNotOptimize(clusters);
                continue;
            }
            if (stage != Stage::query) {
                search.prepare(points);
                benchmark::ClobberMemory();
            }
            if (stage != Stage::prepare) {
                for (std::size_t i = 0; i < points.size(); ++i) {
                    auto neighbours = search.find_neighbours(i, work.radii[i]);
                    benchmark::DoNotOptimize(neighbours);
                }
            }
        }
        state.counters["points"] = points.size();
        state.counters["rays"] = work.scan.rays;
        state.counters["mean_neighbours"] = work.mean_neighbours;
        if (stage == Stage::query) {
            state.SetItemsProcessed(state.iterations() * points.size());
        }
    }
}

int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--export-scans") {
        moving_robot::benchmarks::generate_scans(&std::cout);
        return std::cout.flush() ? 0 : 1;
    }
    benchmark::Initialize(&argc, argv);
    if (benchmark::ReportUnrecognizedArguments(argc, argv)) {
        return 1;
    }
    const auto scans = moving_robot::benchmarks::generate_scans();
    for (const auto& scan : scans) {
        for (int cm : {0, 10, 20, 50, 100, 200}) {
            auto work = std::make_shared<Workload>(Workload{scan, EuclideanClustering(0.20, 2, scan.increment), {}});
            const std::string prefix = std::to_string(scan.rays) + "/" + std::to_string(scan.id)
                + "/" + (cm ? std::to_string(cm) + "cm" : "adaptive");
            for (auto backend : {Backend::brute_force, Backend::kd_tree}) {
                auto add = [&](Stage stage, const std::string& label) {
                    const auto name = prefix + "/" + label + (backend == Backend::kd_tree ? "/kd" : "/bf");
                    benchmark::RegisterBenchmark(name.c_str(), [=](benchmark::State& state) {
                        work->validate(cm);
                        measure(state, *work, backend, stage);
                    });
                };
                if (cm == 0) {
                    add(Stage::prepare, "prepare");
                    add(Stage::cluster, "cluster");
                }
                add(Stage::query, "query");
                add(Stage::total, "total");
            }
        }
    }
    benchmark::RunSpecifiedBenchmarks();
    benchmark::Shutdown();
}
