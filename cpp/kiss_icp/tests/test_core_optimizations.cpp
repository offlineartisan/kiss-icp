// MIT License
//
// Copyright (c) 2022 Ignacio Vizzo, Tiziano Guadagnino, Benedikt Mersch, Cyrill
// Stachniss.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <sophus/se3.hpp>
#include <vector>

#include "kiss_icp/core/Preprocessing.hpp"
#include "kiss_icp/core/Registration.hpp"
#include "kiss_icp/core/VoxelHashMap.hpp"
#include "kiss_icp/core/VoxelUtils.hpp"
#include "kiss_icp/pipeline/KissICP.hpp"

namespace {

int g_failures = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                        \
        }                                                                        \
    } while (0)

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
        return lo + (hi - lo) * static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);
    }
};

std::tuple<Eigen::Vector3d, double> BruteForceClosestNeighbor(const kiss_icp::VoxelHashMap &vmap,
                                                              const Eigen::Vector3d &query) {
    static const std::array<kiss_icp::Voxel, 27> shifts{
        {kiss_icp::Voxel{0, 0, 0},   kiss_icp::Voxel{1, 0, 0},   kiss_icp::Voxel{-1, 0, 0},
         kiss_icp::Voxel{0, 1, 0},   kiss_icp::Voxel{0, -1, 0},  kiss_icp::Voxel{0, 0, 1},
         kiss_icp::Voxel{0, 0, -1},  kiss_icp::Voxel{1, 1, 0},   kiss_icp::Voxel{1, -1, 0},
         kiss_icp::Voxel{-1, 1, 0},  kiss_icp::Voxel{-1, -1, 0}, kiss_icp::Voxel{1, 0, 1},
         kiss_icp::Voxel{1, 0, -1},  kiss_icp::Voxel{-1, 0, 1},  kiss_icp::Voxel{-1, 0, -1},
         kiss_icp::Voxel{0, 1, 1},   kiss_icp::Voxel{0, 1, -1},  kiss_icp::Voxel{0, -1, 1},
         kiss_icp::Voxel{0, -1, -1}, kiss_icp::Voxel{1, 1, 1},   kiss_icp::Voxel{1, 1, -1},
         kiss_icp::Voxel{1, -1, 1},  kiss_icp::Voxel{1, -1, -1}, kiss_icp::Voxel{-1, 1, 1},
         kiss_icp::Voxel{-1, 1, -1}, kiss_icp::Voxel{-1, -1, 1}, kiss_icp::Voxel{-1, -1, -1}}};
    const auto voxel = kiss_icp::PointToVoxel(query, vmap.voxel_size_);
    Eigen::Vector3d best = Eigen::Vector3d::Zero();
    double best_d = std::numeric_limits<double>::max();
    for (const auto &s : shifts) {
        auto it = vmap.map_.find(voxel + s);
        if (it != vmap.map_.end()) {
            for (const auto &p : it.value()) {
                const double d = (p - query).norm();
                if (d < best_d) {
                    best_d = d;
                    best = p;
                }
            }
        }
    }
    return {best, best_d};
}

void TestVoxelHashMapEdgeCases() {
    // 1. Empty map returns (Zero, DBL_MAX)
    kiss_icp::VoxelHashMap empty_map(1.0, 100.0, 20);
    const auto &[pt0, d0] = empty_map.GetClosestNeighbor(Eigen::Vector3d(1.0, 2.0, 3.0));
    CHECK(pt0 == Eigen::Vector3d::Zero());
    CHECK(d0 == std::numeric_limits<double>::max());

    // 2. All 27 stencil shifts reachable when home voxel is empty or holds a farther point
    for (int sx = -1; sx <= 1; ++sx) {
        for (int sy = -1; sy <= 1; ++sy) {
            for (int sz = -1; sz <= 1; ++sz) {
                kiss_icp::VoxelHashMap m(1.0, 100.0, 20);
                // Place a closer neighbor in the shifted voxel near the shared face/edge/corner
                const Eigen::Vector3d near_pt(sx == 0 ? 0.5 : (sx > 0 ? 1.01 : -0.01),
                                              sy == 0 ? 0.5 : (sy > 0 ? 1.01 : -0.01),
                                              sz == 0 ? 0.5 : (sz > 0 ? 1.01 : -0.01));
                // Place a farther point in the home voxel to trigger pruning bounds
                const Eigen::Vector3d far_home(sx == 0 ? 0.5 : (sx > 0 ? 0.05 : 0.95),
                                               sy == 0 ? 0.5 : (sy > 0 ? 0.05 : 0.95),
                                               sz == 0 ? 0.5 : (sz > 0 ? 0.05 : 0.95));
                m.AddPoints({far_home, near_pt});

                const Eigen::Vector3d query(sx == 0 ? 0.5 : (sx > 0 ? 0.99 : 0.01),
                                            sy == 0 ? 0.5 : (sy > 0 ? 0.99 : 0.01),
                                            sz == 0 ? 0.5 : (sz > 0 ? 0.99 : 0.01));
                const auto &[got_p, got_d] = m.GetClosestNeighbor(query);
                const auto &[ref_p, ref_d] = BruteForceClosestNeighbor(m, query);
                CHECK((got_p - ref_p).norm() == 0.0);
                CHECK(std::abs(got_d - ref_d) <= 1e-15);
            }
        }
    }

    // 3. Query sitting 1e-13 m inside a voxel boundary (exercises 1e-12 slack margin)
    {
        kiss_icp::VoxelHashMap m(0.7, 100.0, 20);
        const double b = 7.0;  // 10 * 0.7 exact boundary
        const Eigen::Vector3d p_home(b + 0.05, 0.35, 0.35);
        const Eigen::Vector3d p_adj(std::nextafter(b, 0.0), 0.35, 0.35);
        m.AddPoints({p_home, p_adj});
        const Eigen::Vector3d q(b + 1e-13, 0.35, 0.35);
        const auto &[got_p, got_d] = m.GetClosestNeighbor(q);
        const auto &[ref_p, ref_d] = BruteForceClosestNeighbor(m, q);
        CHECK((got_p - ref_p).norm() == 0.0);
        CHECK(std::abs(got_d - ref_d) <= 1e-15);
    }

    // 4. NaN query does not crash and returns sentinel
    {
        kiss_icp::VoxelHashMap m(1.0, 100.0, 20);
        m.AddPoints({Eigen::Vector3d(0.5, 0.5, 0.5)});
        const double qnan = std::numeric_limits<double>::quiet_NaN();
        const auto &[got_p, got_d] = m.GetClosestNeighbor(Eigen::Vector3d(qnan, 0.5, 0.5));
        CHECK(got_p == Eigen::Vector3d::Zero());
        CHECK(got_d == std::numeric_limits<double>::max());
    }
}

void TestVoxelHashMapRandomAndAddPoints() {
    Rng rng(0xABCD123456789ULL);
    for (double vs : {0.3, 0.7, 1.0, 2.0}) {
        for (unsigned int cap : {1U, 5U, 20U}) {
            kiss_icp::VoxelHashMap m(vs, 100.0, cap);
            std::vector<Eigen::Vector3d> pts;
            pts.reserve(800);
            for (int i = 0; i < 800; ++i) {
                pts.emplace_back(rng.uniform(-6.0, 6.0), rng.uniform(-6.0, 6.0),
                                 rng.uniform(-3.0, 3.0));
            }
            m.AddPoints(pts);

            // Verify cap and minimum intra-voxel spacing
            const double min_res = std::sqrt(vs * vs / static_cast<double>(cap));
            for (const auto &kv : m.map_) {
                const auto &vp = kv.second;
                CHECK(vp.size() <= cap);
                for (size_t a = 0; a < vp.size(); ++a) {
                    for (size_t b = a + 1; b < vp.size(); ++b) {
                        CHECK((vp[a] - vp[b]).norm() >= min_res - 1e-14);
                    }
                }
            }

            // Compare 200 queries against brute-force reference
            for (int i = 0; i < 200; ++i) {
                const Eigen::Vector3d q(rng.uniform(-6.5, 6.5), rng.uniform(-6.5, 6.5),
                                        rng.uniform(-3.5, 3.5));
                const auto &[got_p, got_d] = m.GetClosestNeighbor(q);
                const auto &[ref_p, ref_d] = BruteForceClosestNeighbor(m, q);
                CHECK(std::abs(got_d - ref_d) <= 1e-14);
                if (ref_d < std::numeric_limits<double>::max()) {
                    CHECK(std::abs((got_p - q).norm() - ref_d) <= 1e-14);
                }
            }
        }
    }
}

void TestPreprocessorDeskewAndRange() {
    Rng rng(0xDE5CE987654321ULL);
    std::vector<Eigen::Vector3d> pts;
    std::vector<double> stamps;
    pts.reserve(512);
    stamps.reserve(512);
    for (int i = 0; i < 512; ++i) {
        const double r = (i % 8 == 0)
                             ? rng.uniform(100.5, 130.0)
                             : ((i % 13 == 0) ? rng.uniform(0.1, 1.5) : rng.uniform(2.5, 95.0));
        const double az = rng.uniform(-M_PI, M_PI);
        const double el = rng.uniform(-0.4, 0.4);
        pts.emplace_back(r * std::cos(el) * std::cos(az), r * std::cos(el) * std::sin(az),
                         r * std::sin(el));
        stamps.push_back(static_cast<double>(i) / 511.0);
    }

    auto stock_preprocess = [](const std::vector<Eigen::Vector3d> &frame,
                               const std::vector<double> &ts, const Sophus::SE3d &rel, double max_r,
                               double min_r, bool deskew) {
        std::vector<Eigen::Vector3d> deskewed = frame;
        if (deskew && !ts.empty()) {
            const auto &[mn, mx] = std::minmax_element(ts.cbegin(), ts.cend());
            const double min_t = *mn;
            const double max_t = *mx;
            const auto omega = rel.log();
            for (size_t i = 0; i < frame.size(); ++i) {
                const double stamp = (ts[i] - min_t) / (max_t - min_t);
                deskewed[i] = Sophus::SE3d::exp((stamp - 1.0) * omega) * frame[i];
            }
        }
        std::vector<Eigen::Vector3d> out;
        for (const auto &p : deskewed) {
            const double r = p.norm();
            if (r < max_r && r > min_r) out.push_back(p);
        }
        return out;
    };

    // Motions covering: general 6-DOF, large rotation, pure translation (theta=0),
    // tiny rotation (< Sophus eps), rotation just above eps
    std::vector<Eigen::Matrix<double, 6, 1>> twists(5);
    twists[0] << 1.4, -0.3, 0.08, 0.02, -0.015, 0.06;
    twists[1] << 0.5, 0.8, -0.4, 0.4, -0.6, 1.1;
    twists[2] << 2.5, -1.2, 0.3, 0.0, 0.0, 0.0;
    twists[3] << 1.5, -0.5, 0.2, 3e-11, -2e-11, 4e-11;
    twists[4] << 1.5, -0.5, 0.2, 2e-10, -1e-10, 3e-10;

    for (size_t ti = 0; ti < twists.size(); ++ti) {
        const auto &tw = twists[ti];
        const Sophus::SE3d rel = Sophus::SE3d::exp(tw);
        // At theta0 in [1e-10, 1e-7], Sophus's (1 - cos(theta)) / theta^2 suffers catastrophic
        // cancellation (~2e-10 m), whereas 2*sin^2(theta/2) stays accurate to ~1e-15 m.
        const double sophus_tol = (ti == 4) ? 1e-9 : 1e-12;
        for (double min_r : {-1.0, 0.0, 2.0}) {
            kiss_icp::Preprocessor prep(100.0, min_r, true, 1);
            const auto got = prep.Preprocess(pts, stamps, rel);
            const auto ref = stock_preprocess(pts, stamps, rel, 100.0, min_r, true);
            CHECK(got.size() == ref.size());
            if (got.size() == ref.size()) {
                double max_err = 0.0;
                for (size_t i = 0; i < got.size(); ++i) {
                    max_err = std::max(max_err, (got[i] - ref[i]).cwiseAbs().maxCoeff());
                }
                CHECK(max_err < sophus_tol);
            }
        }
    }

    // Verify independent long-double accuracy specifically in the near-epsilon band (twists[4])
    {
        const Sophus::SE3d rel = Sophus::SE3d::exp(twists[4]);
        const auto omega = rel.log();
        kiss_icp::Preprocessor prep(100.0, 0.0, true, 1);
        const auto got = prep.Preprocess(pts, stamps, rel);
        long double max_ld_err = 0.0L;
        size_t out_i = 0;
        for (size_t i = 0; i < pts.size(); ++i) {
            const long double alpha = static_cast<long double>(stamps[i]) - 1.0L;
            const Eigen::Matrix<long double, 3, 1> v = alpha * omega.head<3>().cast<long double>();
            const Eigen::Matrix<long double, 3, 1> w = alpha * omega.tail<3>().cast<long double>();
            const Eigen::Matrix<long double, 3, 1> p = pts[i].cast<long double>();
            const long double th2 = w.squaredNorm();
            const long double A = 1.0L - th2 / 6.0L;
            const long double B = 0.5L - th2 / 24.0L;
            const long double C = (1.0L / 6.0L) - th2 / 120.0L;
            const Eigen::Matrix<long double, 3, 1> wxp = w.cross(p);
            const Eigen::Matrix<long double, 3, 1> wxv = w.cross(v);
            const Eigen::Matrix<long double, 3, 1> res =
                p + A * wxp + B * w.cross(wxp) + v + B * wxv + C * w.cross(wxv);
            const long double r = res.norm();
            if (r < 100.0L && r > 0.0L) {
                CHECK(out_i < got.size());
                if (out_i < got.size()) {
                    const long double e =
                        (got[out_i].cast<long double>() - res).cwiseAbs().maxCoeff();
                    if (e > max_ld_err) max_ld_err = e;
                }
                ++out_i;
            }
        }
        CHECK(out_i == got.size());
        CHECK(max_ld_err < 1e-13L);
    }

    // Verify small-angle quadratic translation term 0.5 * alpha^2 * (phi x v) explicitly:
    // Use large |v| = 1e6 and |phi| = 5e-11 (< eps = 1e-10), so 0.5 * (phi x v) ~ 2.5e-5 m!
    {
        Eigen::Matrix<double, 6, 1> tw;
        tw << 1.0e6, 0.0, 0.0, 0.0, 0.0, 5.0e-11;
        const Sophus::SE3d rel = Sophus::SE3d::exp(tw);
        std::vector<Eigen::Vector3d> one_pt = {Eigen::Vector3d(10.0, 2.0, 0.0)};
        std::vector<double> two_ts = {0.0, 1.0};
        std::vector<Eigen::Vector3d> two_pts = {Eigen::Vector3d(10.0, 2.0, 0.0),
                                                Eigen::Vector3d(10.0, 2.0, 0.0)};
        kiss_icp::Preprocessor prep(2.0e6, 0.0, true, 1);
        const auto got = prep.Preprocess(two_pts, two_ts, rel);
        const auto ref = stock_preprocess(two_pts, two_ts, rel, 2.0e6, 0.0, true);
        CHECK(got.size() == 2 && ref.size() == 2);
        if (got.size() == 2 && ref.size() == 2) {
            CHECK((got[0] - ref[0]).norm() < 1e-10);
        }
    }

    // deskew=false, empty timestamps, max_range <= 0, NaN points, empty frame
    {
        kiss_icp::Preprocessor prep_off(100.0, 2.0, false, 1);
        const auto got = prep_off.Preprocess(pts, stamps, Sophus::SE3d());
        const auto ref = stock_preprocess(pts, stamps, Sophus::SE3d(), 100.0, 2.0, false);
        CHECK(got.size() == ref.size());
        for (size_t i = 0; i < std::min(got.size(), ref.size()); ++i) {
            CHECK(got[i] == ref[i]);
        }

        kiss_icp::Preprocessor prep_zero(0.0, 0.0, true, 1);
        CHECK(prep_zero.Preprocess(pts, stamps, Sophus::SE3d()).empty());

        std::vector<Eigen::Vector3d> nan_pts = {
            Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 1.0, 1.0),
            Eigen::Vector3d(5.0, 0.0, 0.0)};
        kiss_icp::Preprocessor prep_nan(100.0, -5.0, false, 1);
        const auto out_nan = prep_nan.Preprocess(nan_pts, {}, Sophus::SE3d());
        CHECK(out_nan.size() == 1);
        CHECK(out_nan[0] == Eigen::Vector3d(5.0, 0.0, 0.0));
    }
}

void TestRegistrationPoseRecovery() {
    Rng rng(0x1C97E570001ULL);
    // Build a textured 3D map with ground, walls, and pillars
    std::vector<Eigen::Vector3d> map_pts;
    map_pts.reserve(4000);
    for (int i = 0; i < 4000; ++i) {
        int face = i % 4;
        if (face == 0) {
            map_pts.emplace_back(rng.uniform(-15.0, 15.0), rng.uniform(-15.0, 15.0), -1.5);
        } else if (face == 1) {
            map_pts.emplace_back(rng.uniform(-15.0, 15.0), 10.0, rng.uniform(-1.5, 8.0));
        } else if (face == 2) {
            map_pts.emplace_back(12.0, rng.uniform(-15.0, 15.0), rng.uniform(-1.5, 8.0));
        } else {
            map_pts.emplace_back(rng.uniform(-15.0, 15.0), -10.0, rng.uniform(-1.5, 8.0));
        }
    }

    kiss_icp::VoxelHashMap vmap(1.0, 100.0, 20);
    vmap.AddPoints(map_pts);

    Eigen::Matrix<double, 6, 1> gt_twist;
    gt_twist << 0.35, -0.25, 0.12, 0.04, -0.03, 0.07;
    const Sophus::SE3d T_gt = Sophus::SE3d::exp(gt_twist);
    const Sophus::SE3d T_inv = T_gt.inverse();

    std::vector<Eigen::Vector3d> scan;
    scan.reserve(map_pts.size());
    for (const auto &p : map_pts) {
        scan.emplace_back(T_inv * p);
    }

    // Also test empty map and zero-correspondence guard
    kiss_icp::Registration reg(500, 1e-4, 1);
    kiss_icp::VoxelHashMap empty_map(1.0, 100.0, 20);
    const Sophus::SE3d guess = Sophus::SE3d::trans(0.1, 0.0, 0.0);
    CHECK((reg.AlignPointsToMap(scan, empty_map, guess, 2.0, 1.0).matrix() - guess.matrix())
              .cwiseAbs()
              .maxCoeff() == 0.0);

    // Zero correspondences (max_distance = 0.0) should leave pose at initial_guess
    const Sophus::SE3d zero_corr = reg.AlignPointsToMap(scan, vmap, guess, 0.0, 1.0);
    CHECK((zero_corr.matrix() - guess.matrix()).cwiseAbs().maxCoeff() < 1e-12);

    // Accurate 6-DOF pose recovery from perturbed initial guess
    const Sophus::SE3d est = reg.AlignPointsToMap(scan, vmap, Sophus::SE3d(), 2.0, 0.5);
    const double trans_err = (est.translation() - T_gt.translation()).norm();
    const double rot_err = (est.so3().inverse() * T_gt.so3()).log().norm();
    CHECK(trans_err < 1e-3);
    CHECK(rot_err < 1e-3);
}

void TestEndToEndPipeline() {
    kiss_icp::pipeline::KISSConfig cfg;
    cfg.max_num_threads = 1;
    kiss_icp::pipeline::KissICP icp(cfg);

    // Structured 3D scene with varied transverse/longitudinal features for tight ICP convergence
    std::vector<Eigen::Vector3d> world_pts;
    world_pts.reserve(6000);
    for (int ix = -8; ix <= 18; ++ix) {
        for (int iy = -8; iy <= 8; ++iy) {
            const double x = static_cast<double>(ix) * 0.7;
            const double y = static_cast<double>(iy) * 0.7;
            const double z = -1.7 + 0.6 * std::sin(0.5 * x) * std::cos(0.5 * y);
            world_pts.emplace_back(x, y, z);
        }
    }
    for (int k = -4; k <= 12; ++k) {
        for (int iz = 0; iz <= 8; ++iz) {
            const double x = static_cast<double>(k) * 1.5;
            const double z = -1.5 + static_cast<double>(iz) * 0.5;
            world_pts.emplace_back(x, 6.0 + 1.2 * std::sin(x), z);
            world_pts.emplace_back(x, -6.0 - 1.2 * std::cos(x), z);
        }
    }

    Sophus::SE3d gt_pose;
    Eigen::Matrix<double, 6, 1> step_twist;
    step_twist << 0.6, 0.05, -0.02, 0.005, -0.004, 0.02;
    const Sophus::SE3d step = Sophus::SE3d::exp(step_twist);

    for (int f = 0; f < 5; ++f) {
        if (f > 0) gt_pose = gt_pose * step;
        // Frame 1 has no prior velocity estimate in KISS-ICP (last_delta_ == I), so apply
        // intra-scan motion distortion once constant-velocity prediction is active (f >= 2).
        const auto omega = (f < 2 ? Sophus::SE3d() : step).log();
        std::vector<Eigen::Vector3d> frame;
        std::vector<double> stamps;
        frame.reserve(world_pts.size());
        stamps.reserve(world_pts.size());
        for (size_t i = 0; i < world_pts.size(); ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(world_pts.size() - 1);
            const Sophus::SE3d sensor_pose = gt_pose * Sophus::SE3d::exp((t - 1.0) * omega);
            frame.emplace_back(sensor_pose.inverse() * world_pts[i]);
            stamps.push_back(t);
        }
        icp.RegisterFrame(frame, stamps);
    }

    const double final_err = (icp.pose().translation() - gt_pose.translation()).norm();
    CHECK(final_err < 0.05);
}

}  // namespace

int main() {
    TestVoxelHashMapEdgeCases();
    TestVoxelHashMapRandomAndAddPoints();
    TestPreprocessorDeskewAndRange();
    TestRegistrationPoseRecovery();
    TestEndToEndPipeline();

    if (g_failures > 0) {
        std::fprintf(stderr, "TOTAL FAILURES: %d\n", g_failures);
        return 1;
    }
    std::printf("ALL KISS-ICP CORE OPTIMIZATION TESTS PASSED\n");
    return 0;
}
