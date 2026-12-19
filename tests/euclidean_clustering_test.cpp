#include "moving_robot/perception/euclidean_clustering/euclidean_clustering.hpp"

#include <array>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
    using moving_robot::perception::EuclideanClustering;
    using moving_robot::perception::Point2D;

    void expect_clusters(
        const char* label, const std::vector<EuclideanClustering::Cluster>& actual,
        std::initializer_list<EuclideanClustering::Cluster> expected
    ) {
        if (actual.size() != expected.size()) {
            throw std::runtime_error(label);
        }
        std::size_t cluster_index = 0;
        for (const auto& expected_cluster : expected) {
            const auto& actual_cluster = actual[cluster_index++];
            if (actual_cluster.size() != expected_cluster.size()) {
                throw std::runtime_error(label);
            }
            for (std::size_t i = 0; i < actual_cluster.size(); ++i) {
                if (actual_cluster[i].x != expected_cluster[i].x || actual_cluster[i].y != expected_cluster[i].y) {
                    throw std::runtime_error(label);
                }
            }
        }
    }

    void check_connectivity_and_order() {
        const EuclideanClustering model(1.0, 1);
        const std::array points{Point2D{0.0, 0.0}, Point2D{2.0, 0.0}, Point2D{10.0, 0.0}, Point2D{1.0, 0.0}};
        expect_clusters("transitive connectivity at the tolerance in BFS order", model.cluster(points),
            {{points[0], points[3], points[1]}, {points[2]}});

        const std::array diagonal{Point2D{0.0, 0.0}, Point2D{0.8, 0.8}};
        expect_clusters("diagonal distance exceeds tolerance", model.cluster(diagonal), {{diagonal[0]}, {diagonal[1]}});

        const std::array shared_neighbor{Point2D{0.0, 0.0}, Point2D{0.0, 0.6}, Point2D{0.6, 0.0}, Point2D{0.6, 0.6}};
        expect_clusters("multiple paths discover each point once", model.cluster(shared_neighbor),
            {{shared_neighbor[0], shared_neighbor[1], shared_neighbor[2], shared_neighbor[3]}});
    }

    void check_adaptive_tolerance() {
        const std::array near{Point2D{1.0, 0.0}, Point2D{2.0, 0.0}};
        const std::array far{Point2D{4.0, 0.0}, Point2D{5.0, 0.0}};
        const EuclideanClustering adaptive(0.5, 1, 0.125, 1.0);
        expect_clusters("near points split at the same gap", adaptive.cluster(near), {{near[0]}, {near[1]}});
        expect_clusters("far points join exactly at the adaptive threshold", adaptive.cluster(far), {{far[0], far[1]}});

        const EuclideanClustering smaller_increment(0.5, 1, 0.0625, 1.0);
        expect_clusters("smaller increment reduces the tolerance", smaller_increment.cluster(far), {{far[0]}, {far[1]}});
        const EuclideanClustering clockwise(0.5, 1, -0.125, 1.0);
        expect_clusters("increment sign does not change tolerance", clockwise.cluster(far), {{far[0], far[1]}});

        const EuclideanClustering zero_increment(0.5, 1, 0.0, 1.0);
        expect_clusters("zero increment uses the base tolerance", zero_increment.cluster(far), {{far[0]}, {far[1]}});
        const EuclideanClustering zero_alpha(0.5, 1, 0.125, 0.0);
        expect_clusters("zero alpha uses the base tolerance", zero_alpha.cluster(far), {{far[0]}, {far[1]}});
    }

    void check_nearer_range() {
        const Point2D near{1.0, 0.0};
        const Point2D far{5.0, 0.0};
        const EuclideanClustering model(0.5, 1, 1.0, 1.0);
        expect_clusters("nearer radius splits the pair from the near seed", model.cluster(std::array{near, far}),
            {{near}, {far}});
        expect_clusters("nearer radius splits the pair from the far seed", model.cluster(std::array{far, near}),
            {{far}, {near}});
    }

    void check_search_backend_parity() {
        const std::array points{
            Point2D{4.0, 0.0}, Point2D{2.0, 0.0}, Point2D{3.0, 0.0},
            Point2D{20.0, 0.0}, Point2D{21.0, 0.0}, Point2D{60.0, 0.0}
        };
        using Backend = EuclideanClustering::SearchBackend;
        for (const Backend backend : {Backend::brute_force, Backend::kd_tree}) {
            const EuclideanClustering fixed(1.0, 2);
            expect_clusters("both searches follow chains beyond the seed radius", fixed.cluster(points, backend),
                {{points[0], points[2], points[1]}, {points[3], points[4]}});

            const EuclideanClustering adaptive(0.25, 2, 0.5, 1.0);
            expect_clusters("both searches reach a rejected candidate through another member",
                adaptive.cluster(points, backend), {{points[0], points[2], points[1]}, {points[3], points[4]}});
            expect_clusters("empty input with either search", adaptive.cluster({}, backend), {});
        }
    }

    void check_filtering() {
        constexpr double infinity = std::numeric_limits<double>::infinity();
        constexpr double nan = std::numeric_limits<double>::quiet_NaN();
        const EuclideanClustering model(1.0, 2);
        const std::array points{Point2D{0.0, 0.0}, Point2D{nan, 0.0}, Point2D{10.0, 0.0}, Point2D{0.0, 1.0}};
        expect_clusters("skip non-finite points and undersized components", model.cluster(points),
            {{points[0], points[3]}});
        expect_clusters("empty input", model.cluster({}), {});
        const std::array non_finite{Point2D{nan, 0.0}, Point2D{0.0, infinity}};
        expect_clusters("all points are non-finite", EuclideanClustering(1.0, 1).cluster(non_finite), {});
    }

    void expect_invalid_settings(
        double cluster_tolerance, std::size_t minimum_size, double delta_theta = 0.0,
        double alpha = 1.5
    ) {
        try {
            const EuclideanClustering model(
                cluster_tolerance, minimum_size, delta_theta, alpha);
        } catch (const std::invalid_argument&) {
            return;
        }
        throw std::runtime_error("invalid clustering settings were accepted");
    }
}

int main() {
    try {
        check_connectivity_and_order();
        check_adaptive_tolerance();
        check_nearer_range();
        check_search_backend_parity();
        check_filtering();
        expect_invalid_settings(0.0, 1);
        expect_invalid_settings(-1.0, 1);
        expect_invalid_settings(std::numeric_limits<double>::infinity(), 1);
        expect_invalid_settings(std::numeric_limits<double>::quiet_NaN(), 1);
        expect_invalid_settings(1.0, 0);
        expect_invalid_settings(1.0, 1, std::numeric_limits<double>::infinity());
        expect_invalid_settings(1.0, 1, std::numeric_limits<double>::quiet_NaN());
        expect_invalid_settings(1.0, 1, 0.125, -1.0);
        expect_invalid_settings(1.0, 1, 0.125, std::numeric_limits<double>::infinity());
        expect_invalid_settings(1.0, 1, 0.125, std::numeric_limits<double>::quiet_NaN());
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
