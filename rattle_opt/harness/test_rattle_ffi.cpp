#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <sophus/se3.hpp>
#include <string>
#include <vector>

#include "kiss_icp/core/Registration.hpp"
#include "kiss_icp/core/VoxelHashMap.hpp"
#include "kiss_icp/core/VoxelUtils.hpp"

#ifdef USE_RATTLE_FFI
#include "kiss_icp_rattle.h"
#endif

namespace {

// Deterministic SplitMix64 PRNG so all platforms/compilers get bit-identical inputs.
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

// Generate a synthetic LiDAR-like 3D point cloud (concentric rings + buildings/planes).
std::vector<Eigen::Vector3d> make_lidar_cloud(uint64_t seed, size_t n_pts, double radius) {
    Rng rng(seed);
    std::vector<Eigen::Vector3d> cloud;
    cloud.reserve(n_pts);
    for (size_t i = 0; i < n_pts; ++i) {
        const double az = rng.uniform(-3.14159265358979323846, 3.14159265358979323846);
        const double el = rng.uniform(-0.35, 0.25);
        const double r = rng.uniform(2.0, radius);
        const double cr = r * std::cos(el);
        const double x = cr * std::cos(az);
        const double y = cr * std::sin(az);
        const double z = r * std::sin(el);
        cloud.emplace_back(x, y, z);
    }
    return cloud;
}

// Independent extended-precision (`long double`) reference for 27-voxel nearest neighbor.
std::tuple<Eigen::Vector3d, long double> independent_nearest_ref(
    const kiss_icp::VoxelHashMap &vmap,
    const Eigen::Vector3d &query) {
    static const kiss_icp::Voxel shifts[27] = {
        {0, 0, 0},   {1, 0, 0},   {-1, 0, 0},  {0, 1, 0},   {0, -1, 0},  {0, 0, 1},   {0, 0, -1},
        {1, 1, 0},   {1, -1, 0},  {-1, 1, 0},  {-1, -1, 0}, {1, 0, 1},   {1, 0, -1},  {-1, 0, 1},
        {-1, 0, -1}, {0, 1, 1},   {0, 1, -1},  {0, -1, 1},  {0, -1, -1}, {1, 1, 1},   {1, 1, -1},
        {1, -1, 1},  {1, -1, -1}, {-1, 1, 1},  {-1, 1, -1}, {-1, -1, 1}, {-1, -1, -1}};
    const auto voxel = kiss_icp::PointToVoxel(query, vmap.voxel_size_);
    Eigen::Vector3d best = Eigen::Vector3d::Zero();
    long double best_d2 = std::numeric_limits<long double>::infinity();
    bool found = false;
    for (const auto &sh : shifts) {
        const auto it = vmap.map_.find(voxel + sh);
        if (it == vmap.map_.end()) continue;
        for (const auto &p : it.value()) {
            const long double dx = static_cast<long double>(p.x()) - static_cast<long double>(query.x());
            const long double dy = static_cast<long double>(p.y()) - static_cast<long double>(query.y());
            const long double dz = static_cast<long double>(p.z()) - static_cast<long double>(query.z());
            const long double d2 = dx * dx + dy * dy + dz * dz;
            if (d2 < best_d2 && std::isfinite(static_cast<double>(d2))) {
                best_d2 = d2;
                best = p;
                found = true;
            }
        }
    }
    return {best, found ? std::sqrt(best_d2) : static_cast<long double>(std::numeric_limits<double>::max())};
}

// Compute SHA-256-like FNV1a-64 digest + store raw double records for exact oracle diffing.
struct OracleRecord {
    double nx, ny, nz, dist;
};

uint64_t hash_doubles(const double *data, size_t count) {
    uint64_t h = 14695981039346656037ULL;
    const auto *bytes = reinterpret_cast<const uint8_t *>(data);
    for (size_t i = 0; i < count * sizeof(double); ++i) {
        h ^= static_cast<uint64_t>(bytes[i]);
        h *= 1099511628211ULL;
    }
    return h;
}

uint64_t ulp_diff(double a, double b) {
    if (std::isnan(a) && std::isnan(b)) return 0;
    if (std::isnan(a) || std::isnan(b)) return UINT64_MAX;
    if (a == b) return 0;
    uint64_t ua = 0, ub = 0;
    std::memcpy(&ua, &a, sizeof(double));
    std::memcpy(&ub, &b, sizeof(double));
    auto ordered = [](uint64_t u) -> uint64_t {
        return (u & (1ULL << 63)) ? (~u) : (u | (1ULL << 63));
    };
    const uint64_t oa = ordered(ua);
    const uint64_t ob = ordered(ub);
    return oa > ob ? (oa - ob) : (ob - oa);
}

std::vector<OracleRecord> run_core_suite(double *out_max_indep_err, size_t *out_map_points) {
    std::vector<OracleRecord> records;
    double max_indep_err = 0.0;
    size_t total_map_pts = 0;

    // 1. Edge-case tests: empty map, single point, exact ties, zero distance, extreme values.
    {
        kiss_icp::VoxelHashMap empty_map(1.0, 100.0, 20);
        const auto [pt, d] = empty_map.GetClosestNeighbor(Eigen::Vector3d(1.2, -3.4, 5.6));
        if (pt != Eigen::Vector3d::Zero() || d != std::numeric_limits<double>::max()) {
            std::fprintf(stderr, "FAIL: empty map returned (%.6g,%.6g,%.6g, %.17g)\n",
                         pt.x(), pt.y(), pt.z(), d);
            std::exit(1);
        }
        records.push_back({pt.x(), pt.y(), pt.z(), d});
    }

    {
        // Exact tie-breaking: two points equidistant from query; first must win.
        kiss_icp::VoxelHashMap tie_map(2.0, 100.0, 20);
        tie_map.AddPoints({Eigen::Vector3d(0.5, 0.0, 0.0), Eigen::Vector3d(-0.5, 0.0, 0.0)});
        const auto [pt, d] = tie_map.GetClosestNeighbor(Eigen::Vector3d(0.0, 0.0, 0.0));
        if (pt != Eigen::Vector3d(0.5, 0.0, 0.0) || d != 0.5) {
            std::fprintf(stderr, "FAIL: tie breaking expected (0.5,0,0) d=0.5, got (%.6g,%.6g,%.6g) d=%.17g\n",
                         pt.x(), pt.y(), pt.z(), d);
            std::exit(1);
        }
        records.push_back({pt.x(), pt.y(), pt.z(), d});

        // Zero-distance coincidence.
        const auto [pt0, d0] = tie_map.GetClosestNeighbor(Eigen::Vector3d(-0.5, 0.0, 0.0));
        if (pt0 != Eigen::Vector3d(-0.5, 0.0, 0.0) || d0 != 0.0) {
            std::fprintf(stderr, "FAIL: zero distance failed\n");
            std::exit(1);
        }
        records.push_back({pt0.x(), pt0.y(), pt0.z(), d0});
    }

    {
        // Overflow & NaN rejection inside a populated voxel.
        kiss_icp::VoxelHashMap ext_map(1.0, 1e300, 20);
        const auto v0 = kiss_icp::Voxel(0, 0, 0);
        ext_map.map_[v0] = {
            Eigen::Vector3d(1e200, 0.0, 0.0),
            Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0),
        };
        const auto [pt, d] = ext_map.GetClosestNeighbor(Eigen::Vector3d(0.1, 0.1, 0.1));
        if (pt != Eigen::Vector3d::Zero() || d != std::numeric_limits<double>::max()) {
            std::fprintf(stderr, "FAIL: overflow/NaN voxel should return (Zero, DBL_MAX)\n");
            std::exit(1);
        }
        records.push_back({pt.x(), pt.y(), pt.z(), d});

        // Valid finite point after overflow/NaN must still be found.
        ext_map.map_[v0].emplace_back(0.2, 0.3, 0.4);
        const auto [pt2, d2] = ext_map.GetClosestNeighbor(Eigen::Vector3d(0.1, 0.1, 0.1));
        const double exp_d = std::sqrt(0.1 * 0.1 + 0.2 * 0.2 + 0.3 * 0.3);
        if (pt2 != Eigen::Vector3d(0.2, 0.3, 0.4) || ulp_diff(d2, exp_d) > 1) {
            std::fprintf(stderr, "FAIL: valid point after overflow/NaN missed\n");
            std::exit(1);
        }
        records.push_back({pt2.x(), pt2.y(), pt2.z(), d2});
    }

    // 2. Multi-config LiDAR clouds (default config first: voxel_size=1.0, max_pts=20).
    struct Cfg {
        double voxel_size;
        unsigned int max_pts;
    };
    const Cfg cfgs[] = {
        {1.0, 20},  // Default KISSConfig
        {0.5, 20},
        {0.7, 15},
        {1.5, 5},
        {2.0, 50},
        {0.3, 1},
    };

    for (size_t ci = 0; ci < sizeof(cfgs) / sizeof(cfgs[0]); ++ci) {
        const auto &cfg = cfgs[ci];
        kiss_icp::VoxelHashMap vmap(cfg.voxel_size, 100.0, cfg.max_pts);
        const auto map_pts = make_lidar_cloud(1000 + ci * 17, 4000, 45.0);
        const auto queries = make_lidar_cloud(2000 + ci * 31, 600, 50.0);
        vmap.AddPoints(map_pts);
        total_map_pts += vmap.Pointcloud().size();

        for (const auto &q : queries) {
            const auto [nn, dist] = vmap.GetClosestNeighbor(q);
            const auto [ref_nn, ref_d] = independent_nearest_ref(vmap, q);
            if (dist < std::numeric_limits<double>::max()) {
                const double err = std::fabs(dist - static_cast<double>(ref_d));
                if (err > max_indep_err) max_indep_err = err;
                if (nn != ref_nn && std::fabs(dist - static_cast<double>(ref_d)) > 1e-12) {
                    std::fprintf(stderr, "FAIL: independent ref mismatch cfg=%zu\n", ci);
                    std::exit(1);
                }
            } else if (ref_d < static_cast<long double>(std::numeric_limits<double>::max())) {
                std::fprintf(stderr, "FAIL: missed neighbor found by independent ref\n");
                std::exit(1);
            }
            records.push_back({nn.x(), nn.y(), nn.z(), dist});
        }
    }

    // 3. End-to-end Registration::AlignPointsToMap check (deterministic single-thread).
    {
        kiss_icp::VoxelHashMap vmap(1.0, 100.0, 20);
        const auto base_scan = make_lidar_cloud(9001, 2500, 30.0);
        vmap.AddPoints(base_scan);

        // Apply a small known rigid transform to create frame 1.
        Eigen::Matrix<double, 6, 1> twist;
        twist << 0.15, -0.08, 0.04, 0.01, -0.015, 0.02;
        const Sophus::SE3d T_true = Sophus::SE3d::exp(twist);
        const Sophus::SE3d T_inv = T_true.inverse();
        std::vector<Eigen::Vector3d> moved_scan;
        moved_scan.reserve(base_scan.size());
        for (const auto &p : base_scan) moved_scan.push_back(T_inv * p);

        kiss_icp::Registration reg(50, 1e-4, 1);
        const Sophus::SE3d T_est = reg.AlignPointsToMap(moved_scan, vmap, Sophus::SE3d(), 2.0, 0.5);
        const double pose_err = (T_est.inverse() * T_true).log().norm();
        if (pose_err > 1e-3) {
            std::fprintf(stderr, "FAIL: ICP registration pose error %.6g > 1e-3\n", pose_err);
            std::exit(1);
        }
        const Eigen::Vector3d t = T_est.translation();
        const double rot_angle = T_est.so3().log().norm();
        records.push_back({t.x(), t.y(), t.z(), rot_angle});
    }

    *out_max_indep_err = max_indep_err;
    *out_map_points = total_map_pts;
    return records;
}

#ifdef USE_RATTLE_FFI
void run_rattle_ffi_parity() {
    Rng rng(0xCAFEBABE12345678ULL);
    const size_t sizes[] = {0, 1, 2, 3, 4, 5, 7, 19, 20, 21, 50, 200};
    double max_soa_diff = 0.0;
    size_t total_checks = 0;

    for (size_t n : sizes) {
        std::vector<double> aos(3 * n);
        std::vector<double> px(n), py(n), pz(n);
        for (size_t i = 0; i < n; ++i) {
            px[i] = rng.uniform(-50.0, 50.0);
            py[i] = rng.uniform(-50.0, 50.0);
            pz[i] = rng.uniform(-50.0, 50.0);
            aos[3 * i + 0] = px[i];
            aos[3 * i + 1] = py[i];
            aos[3 * i + 2] = pz[i];
        }

        // Put all points in one VoxelHashMap voxel so we also compare against C++ GetClosestNeighbor.
        kiss_icp::VoxelHashMap vmap(1000.0, 10000.0, static_cast<unsigned int>(n + 1));
        if (n > 0) {
            auto &vec = vmap.map_[kiss_icp::Voxel(0, 0, 0)];
            vec.reserve(n);
            for (size_t i = 0; i < n; ++i) vec.emplace_back(px[i], py[i], pz[i]);
        }

        for (int trial = 0; trial < 20; ++trial) {
            const double qx = rng.uniform(0.0, 10.0);
            const double qy = rng.uniform(0.0, 10.0);
            const double qz = rng.uniform(0.0, 10.0);

            double d_base = 0.0, d_opt = 0.0, d_soa = 0.0;
            const size_t i_base = kiss_icp_rattle_voxel_nearest_aos_base(
                aos.data(), aos.size(), n, qx, qy, qz, &d_base, 1);
            const size_t i_opt = kiss_icp_rattle_voxel_nearest_aos_opt(
                aos.data(), aos.size(), n, qx, qy, qz, &d_opt, 1);
            const size_t i_soa = kiss_icp_rattle_voxel_nearest_soa_avx2_opt(
                px.data(), px.size(), py.data(), py.size(), pz.data(), pz.size(),
                n, qx, qy, qz, &d_soa, 1);

            const auto [cpp_nn, cpp_d] = vmap.GetClosestNeighbor(Eigen::Vector3d(qx, qy, qz));

            // Strict 0 ULP parity between rattle-base, rattle-opt-aos, and C++ GetClosestNeighbor!
            if (i_base != i_opt || ulp_diff(d_base, d_opt) != 0) {
                std::fprintf(stderr, "FAIL: rattle_base vs rattle_opt mismatch n=%zu: (%zu, %.17g) vs (%zu, %.17g)\n",
                             n, i_base, d_base, i_opt, d_opt);
                std::exit(1);
            }
            if (ulp_diff(d_opt, cpp_d) != 0) {
                std::fprintf(stderr, "FAIL: rattle_opt vs C++ GetClosestNeighbor mismatch n=%zu: %.17g vs %.17g (ulp=%lu)\n",
                             n, d_opt, cpp_d, static_cast<unsigned long>(ulp_diff(d_opt, cpp_d)));
                std::exit(1);
            }
            if (n > 0 && i_opt < n) {
                const Eigen::Vector3d exp_nn(px[i_opt], py[i_opt], pz[i_opt]);
                if (cpp_nn != exp_nn) {
                    std::fprintf(stderr, "FAIL: C++ neighbor point mismatch n=%zu\n", n);
                    std::exit(1);
                }
            }
            // AVX2 FMA SoA differs by at most 1 ULP due to FMA single rounding.
            if (i_soa != i_opt || ulp_diff(d_soa, d_opt) > 1) {
                std::fprintf(stderr, "FAIL: rattle_soa_avx2 mismatch n=%zu: (%zu, %.17g) vs (%zu, %.17g)\n",
                             n, i_soa, d_soa, i_opt, d_opt);
                std::exit(1);
            }
            const double soa_diff = std::fabs(d_soa - d_opt);
            if (soa_diff > max_soa_diff) max_soa_diff = soa_diff;

            // Check any_within parity at threshold around d_opt.
            const double res = (n > 0) ? (d_opt * 1.05 + 1e-6) : 1.0;
            const double res2 = res * res;
            const uint32_t w_base = kiss_icp_rattle_voxel_any_within_aos_base(
                aos.data(), aos.size(), n, qx, qy, qz, res);
            const uint32_t w_opt = kiss_icp_rattle_voxel_any_within_aos_opt(
                aos.data(), aos.size(), n, qx, qy, qz, res2);
            if (w_base != w_opt) {
                std::fprintf(stderr, "FAIL: any_within mismatch n=%zu: base=%u opt=%u\n", n, w_base, w_opt);
                std::exit(1);
            }
            ++total_checks;
        }
    }
    std::printf("RATTLE_FFI_PARITY: PASS (%zu trials, rattle_base==rattle_opt==cpp 0 ULP, soa_fma max_abs=%.3e <= 1 ULP)\n",
                total_checks, max_soa_diff);
}
#endif

}  // namespace

int main(int argc, char **argv) {
    std::string dump_path;
    std::string compare_path;
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], "--dump") == 0) dump_path = argv[++i];
        else if (std::strcmp(argv[i], "--compare") == 0) compare_path = argv[++i];
    }

    double max_indep_err = 0.0;
    size_t total_map_pts = 0;
    const auto records = run_core_suite(&max_indep_err, &total_map_pts);
    const uint64_t digest = hash_doubles(reinterpret_cast<const double *>(records.data()), records.size() * 4);

    if (!dump_path.empty()) {
        std::ofstream ofs(dump_path, std::ios::binary);
        if (!ofs) {
            std::fprintf(stderr, "FAIL: cannot open %s for writing\n", dump_path.c_str());
            return 1;
        }
        const uint64_t count = records.size();
        ofs.write(reinterpret_cast<const char *>(&count), sizeof(count));
        ofs.write(reinterpret_cast<const char *>(&total_map_pts), sizeof(total_map_pts));
        ofs.write(reinterpret_cast<const char *>(records.data()),
                  static_cast<std::streamsize>(records.size() * sizeof(OracleRecord)));
    }

    if (!compare_path.empty()) {
        std::ifstream ifs(compare_path, std::ios::binary);
        if (!ifs) {
            std::fprintf(stderr, "FAIL: cannot open %s for reading\n", compare_path.c_str());
            return 1;
        }
        uint64_t ref_count = 0;
        size_t ref_map_pts = 0;
        ifs.read(reinterpret_cast<char *>(&ref_count), sizeof(ref_count));
        ifs.read(reinterpret_cast<char *>(&ref_map_pts), sizeof(ref_map_pts));
        if (ref_count != records.size()) {
            std::fprintf(stderr, "FAIL: record count mismatch %zu vs %lu\n",
                         records.size(), static_cast<unsigned long>(ref_count));
            return 1;
        }
        std::vector<OracleRecord> ref(ref_count);
        ifs.read(reinterpret_cast<char *>(ref.data()),
                 static_cast<std::streamsize>(ref.size() * sizeof(OracleRecord)));

        size_t diff_records = 0;
        uint64_t max_ulp = 0;
        double max_abs = 0.0;
        for (size_t i = 0; i < records.size(); ++i) {
            const double a[4] = {records[i].nx, records[i].ny, records[i].nz, records[i].dist};
            const double b[4] = {ref[i].nx, ref[i].ny, ref[i].nz, ref[i].dist};
            bool row_diff = false;
            for (int k = 0; k < 4; ++k) {
                const uint64_t u = ulp_diff(a[k], b[k]);
                if (u > 0) {
                    row_diff = true;
                    if (u > max_ulp) max_ulp = u;
                    const double d = std::fabs(a[k] - b[k]);
                    if (d > max_abs) max_abs = d;
                }
            }
            if (row_diff) ++diff_records;
        }
        std::printf("ORACLE_COMPARE: records=%zu diff_records=%zu map_pts=%zu (ref=%zu) max_ulp=%lu max_abs=%.3e\n",
                    records.size(), diff_records, total_map_pts, ref_map_pts,
                    static_cast<unsigned long>(max_ulp), max_abs);
        if (diff_records != 0 || total_map_pts != ref_map_pts) {
            std::fprintf(stderr, "FAIL: non-zero diff against frozen oracle\n");
            return 1;
        }
    }

#ifdef USE_RATTLE_FFI
    run_rattle_ffi_parity();
#endif

    std::printf("CORE_SUITE: PASS records=%zu map_pts=%zu max_indep_err=%.3e digest=0x%016lx\n",
                records.size(), total_map_pts, max_indep_err, static_cast<unsigned long>(digest));
    return 0;
}
