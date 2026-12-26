#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <sophus/se3.hpp>
#include <vector>

#include "kiss_icp/core/Registration.hpp"
#include "kiss_icp/core/VoxelHashMap.hpp"

#ifdef USE_RATTLE_FFI
#include "kiss_icp_rattle.h"
#endif

namespace {

struct Rng {
    uint64_t state;
    explicit Rng(uint64_t seed) : state(seed) {}
    uint64_t next_u64() {
        uint64_t z = (state += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    double uniform(double lo, double hi) {
        const double u = static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);
        return lo + (hi - lo) * u;
    }
};

std::vector<Eigen::Vector3d> make_lidar_cloud(uint64_t seed, size_t n_pts, double radius) {
    Rng rng(seed);
    std::vector<Eigen::Vector3d> cloud;
    cloud.reserve(n_pts);
    for (size_t i = 0; i < n_pts; ++i) {
        const double az = rng.uniform(-3.14159265358979323846, 3.14159265358979323846);
        const double el = rng.uniform(-0.35, 0.25);
        const double r = rng.uniform(2.0, radius);
        const double cr = r * std::cos(el);
        cloud.emplace_back(cr * std::cos(az), cr * std::sin(az), r * std::sin(el));
    }
    return cloud;
}

// Surface-structured LiDAR scene (road plane + roadside walls): voxels fill to ~12-20 pts/voxel,
// matching real urban autonomous-driving LiDAR scans (KITTI/Ouster).
std::vector<Eigen::Vector3d> make_urban_surface_cloud(uint64_t seed, size_t n_pts) {
    Rng rng(seed);
    std::vector<Eigen::Vector3d> cloud;
    cloud.reserve(n_pts);
    for (size_t i = 0; i < n_pts; ++i) {
        if ((i & 1u) == 0u) {
            // Ground road surface: x in [-25, 25], y in [-12, 12], z ~ 0 +- 0.05
            const double x = rng.uniform(-25.0, 25.0);
            const double y = rng.uniform(-12.0, 12.0);
            const double z = rng.uniform(-0.05, 0.05);
            cloud.emplace_back(x, y, z);
        } else {
            // Left/right building facades: y = +-12 +- 0.05, z in [0, 6]
            const double side = ((i & 2u) == 0u) ? 12.0 : -12.0;
            const double x = rng.uniform(-25.0, 25.0);
            const double y = side + rng.uniform(-0.05, 0.05);
            const double z = rng.uniform(0.0, 6.0);
            cloud.emplace_back(x, y, z);
        }
    }
    return cloud;
}

template <typename Fn>
double bench_median_us(int warmup, int rounds, Fn &&fn) {
    for (int w = 0; w < warmup; ++w) fn();
    std::vector<double> samples;
    samples.reserve(static_cast<size_t>(rounds));
    for (int r = 0; r < rounds; ++r) {
        const auto t0 = std::chrono::steady_clock::now();
        fn();
        const auto t1 = std::chrono::steady_clock::now();
        samples.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(samples.begin(), samples.end());
    return samples[samples.size() / 2];
}

static volatile double g_sink = 0.0;

}  // namespace

int main(int argc, char **argv) {
    const char *label = (argc > 1) ? argv[1] : "arm";
    const int rounds = 25;
    const int warmup = 5;

    // 1. Default KISSConfig (voxel_size=1.0, max_points_per_voxel=20), dense LiDAR map
    {
        kiss_icp::VoxelHashMap vmap(1.0, 100.0, 20);
        const auto map_pts = make_lidar_cloud(42, 60000, 40.0);
        vmap.AddPoints(map_pts);
        const auto queries_large = make_lidar_cloud(43, 15000, 42.0);
        const auto queries_small = make_lidar_cloud(44, 1500, 25.0);

        const double med_large = bench_median_us(warmup, rounds, [&]() {
            double acc = 0.0;
            for (const auto &q : queries_large) {
                const auto &[nn, d] = vmap.GetClosestNeighbor(q);
                acc += d + nn.x() * 1e-9;
            }
            g_sink = acc;
        });
        const double med_small = bench_median_us(warmup, rounds, [&]() {
            double acc = 0.0;
            for (int rep = 0; rep < 10; ++rep) {
                for (const auto &q : queries_small) {
                    const auto &[nn, d] = vmap.GetClosestNeighbor(q);
                    acc += d + nn.x() * 1e-9;
                }
            }
            g_sink = acc;
        });
        std::printf("BENCH %-18s GetClosestNeighbor_default_large_15k   median_us=%.1f ns_per_query=%.1f voxels=%zu\n",
                    label, med_large, med_large * 1000.0 / static_cast<double>(queries_large.size()), vmap.map_.size());
        std::printf("BENCH %-18s GetClosestNeighbor_default_small_15k   median_us=%.1f ns_per_query=%.1f\n",
                    label, med_small, med_small * 1000.0 / 15000.0);
    }

    // 1b. Urban surface LiDAR scene (default voxel_size=1.0, max_points_per_voxel=20; ~15-20 pts/voxel)
    {
        kiss_icp::VoxelHashMap vmap(1.0, 100.0, 20);
        vmap.AddPoints(make_urban_surface_cloud(501, 120000));
        const auto queries = make_urban_surface_cloud(502, 15000);
        const size_t total_pts = vmap.Pointcloud().size();
        const double med_urban = bench_median_us(warmup, rounds, [&]() {
            double acc = 0.0;
            for (const auto &q : queries) {
                const auto &[nn, d] = vmap.GetClosestNeighbor(q);
                acc += d + nn.x() * 1e-9;
            }
            g_sink = acc;
        });
        std::printf("BENCH %-18s GetClosestNeighbor_urban_15k           median_us=%.1f ns_per_query=%.1f voxels=%zu pts=%zu\n",
                    label, med_urban, med_urban * 1000.0 / static_cast<double>(queries.size()),
                    vmap.map_.size(), total_pts);

        const auto incoming = make_urban_surface_cloud(503, 25000);
        const double med_add_urban = bench_median_us(warmup, rounds, [&]() {
            vmap.AddPoints(incoming);
            g_sink = static_cast<double>(vmap.map_.size());
        });
        std::printf("BENCH %-18s AddPoints_urban_steady_25k             median_us=%.1f ns_per_pt=%.1f\n",
                    label, med_add_urban, med_add_urban * 1000.0 / static_cast<double>(incoming.size()));
    }

    // 2. Varied voxel_size=0.5, max_points_per_voxel=50 (denser inner voxel loops)
    {
        kiss_icp::VoxelHashMap vmap(0.5, 100.0, 50);
        const auto map_pts = make_lidar_cloud(142, 60000, 25.0);
        vmap.AddPoints(map_pts);
        const auto queries = make_lidar_cloud(143, 10000, 27.0);
        const double med = bench_median_us(warmup, rounds, [&]() {
            double acc = 0.0;
            for (const auto &q : queries) {
                const auto &[nn, d] = vmap.GetClosestNeighbor(q);
                acc += d + nn.x() * 1e-9;
            }
            g_sink = acc;
        });
        std::printf("BENCH %-18s GetClosestNeighbor_dense_k50_10k       median_us=%.1f ns_per_query=%.1f voxels=%zu\n",
                    label, med, med * 1000.0 / static_cast<double>(queries.size()), vmap.map_.size());
    }

    // 3. AddPoints workload (inserting 25,000 points into pre-populated map, default config)
    {
        kiss_icp::VoxelHashMap base_map(1.0, 100.0, 20);
        base_map.AddPoints(make_lidar_cloud(242, 40000, 35.0));
        const auto incoming = make_lidar_cloud(243, 25000, 35.0);

        const double med_add = bench_median_us(warmup, rounds, [&]() {
            kiss_icp::VoxelHashMap m = base_map;
            m.AddPoints(incoming);
            g_sink = static_cast<double>(m.map_.size());
        });
        // Also measure pure AddPoints into existing map (steady-state overlap where voxel already exists)
        const double med_add_steady = bench_median_us(warmup, rounds, [&]() {
            base_map.AddPoints(incoming);
            g_sink = static_cast<double>(base_map.map_.size());
        });
        std::printf("BENCH %-18s AddPoints_default_copy_25k             median_us=%.1f\n", label, med_add);
        std::printf("BENCH %-18s AddPoints_default_steady_25k           median_us=%.1f ns_per_pt=%.1f\n",
                    label, med_add_steady, med_add_steady * 1000.0 / static_cast<double>(incoming.size()));
    }

    // 4. End-to-end Registration::AlignPointsToMap (1-thread deterministic pinned CPU-0)
    {
        kiss_icp::VoxelHashMap vmap(1.0, 100.0, 20);
        const auto map_pts = make_lidar_cloud(342, 50000, 40.0);
        vmap.AddPoints(map_pts);
        const auto scan = make_lidar_cloud(343, 6000, 38.0);
        Eigen::Matrix<double, 6, 1> twist;
        twist << 0.12, -0.05, 0.02, 0.005, -0.008, 0.01;
        const Sophus::SE3d T_guess = Sophus::SE3d::exp(twist);
        kiss_icp::Registration reg(15, 1e-4, 1);

        const double med_icp = bench_median_us(3, 20, [&]() {
            const auto pose = reg.AlignPointsToMap(scan, vmap, T_guess, 2.0, 0.5);
            g_sink = pose.translation().x();
        });
        std::printf("BENCH %-18s AlignPointsToMap_1thr_6k               median_us=%.1f\n", label, med_icp);
    }

#ifdef USE_RATTLE_FFI
    // 5. Direct Rattle FFI micro-kernel ceiling (K=20 default max_points_per_voxel, and K=200)
    for (size_t K : {size_t(20), size_t(200)}) {
        Rng rng(777 + K);
        const size_t n_queries = 20000;
        std::vector<double> aos(3 * K);
        std::vector<double> px(K), py(K), pz(K);
        for (size_t i = 0; i < K; ++i) {
            px[i] = rng.uniform(-1.0, 1.0);
            py[i] = rng.uniform(-1.0, 1.0);
            pz[i] = rng.uniform(-1.0, 1.0);
            aos[3 * i + 0] = px[i];
            aos[3 * i + 1] = py[i];
            aos[3 * i + 2] = pz[i];
        }
        std::vector<double> qx(n_queries), qy(n_queries), qz(n_queries);
        for (size_t i = 0; i < n_queries; ++i) {
            qx[i] = rng.uniform(-1.0, 1.0);
            qy[i] = rng.uniform(-1.0, 1.0);
            qz[i] = rng.uniform(-1.0, 1.0);
        }

        const double med_rbase = bench_median_us(warmup, rounds, [&]() {
            double acc = 0.0, d = 0.0;
            for (size_t i = 0; i < n_queries; ++i) {
                acc += static_cast<double>(kiss_icp_rattle_voxel_nearest_aos_base(
                    aos.data(), aos.size(), K, qx[i], qy[i], qz[i], &d, 1)) * 1e-9 + d;
            }
            g_sink = acc;
        });
        const double med_ropt = bench_median_us(warmup, rounds, [&]() {
            double acc = 0.0, d = 0.0;
            for (size_t i = 0; i < n_queries; ++i) {
                acc += static_cast<double>(kiss_icp_rattle_voxel_nearest_aos_opt(
                    aos.data(), aos.size(), K, qx[i], qy[i], qz[i], &d, 1)) * 1e-9 + d;
            }
            g_sink = acc;
        });
        const double med_rsoa = bench_median_us(warmup, rounds, [&]() {
            double acc = 0.0, d = 0.0;
            for (size_t i = 0; i < n_queries; ++i) {
                acc += static_cast<double>(kiss_icp_rattle_voxel_nearest_soa_avx2_opt(
                    px.data(), px.size(), py.data(), py.size(), pz.data(), pz.size(),
                    K, qx[i], qy[i], qz[i], &d, 1)) * 1e-9 + d;
            }
            g_sink = acc;
        });
        std::printf("BENCH rattle-base        voxel_nearest_K%-3zu_20k                median_us=%.1f ns_per_call=%.1f\n",
                    K, med_rbase, med_rbase * 1000.0 / static_cast<double>(n_queries));
        std::printf("BENCH rattle-opt-aos     voxel_nearest_K%-3zu_20k                median_us=%.1f ns_per_call=%.1f speedup=%.2fx\n",
                    K, med_ropt, med_ropt * 1000.0 / static_cast<double>(n_queries), med_rbase / med_ropt);
        std::printf("BENCH rattle-opt-avx2    voxel_nearest_K%-3zu_20k                median_us=%.1f ns_per_call=%.1f speedup=%.2fx\n",
                    K, med_rsoa, med_rsoa * 1000.0 / static_cast<double>(n_queries), med_rbase / med_rsoa);
    }
#endif

    return 0;
}
