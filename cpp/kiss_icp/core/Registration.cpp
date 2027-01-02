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
#include "Registration.hpp"

#include <tbb/blocked_range.h>
#include <tbb/global_control.h>
#include <tbb/parallel_reduce.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>
#include <utility>

#include "VoxelHashMap.hpp"

namespace Eigen {
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;
}  // namespace Eigen

using LinearSystem = std::pair<Eigen::Matrix6d, Eigen::Vector6d>;

namespace {
inline double square(double x) { return x * x; }

void TransformPoints(const Sophus::SE3d &T, std::vector<Eigen::Vector3d> &points) {
    std::transform(points.cbegin(), points.cend(), points.begin(),
                   [&](const auto &point) { return T * point; });
}

LinearSystem BuildLinearSystem(const std::vector<Eigen::Vector3d> &points,
                               const kiss_icp::VoxelHashMap &voxel_map,
                               const double max_correspondence_distance,
                               const double kernel_scale) {
    const double kernel_scale2 = square(kernel_scale);
    using points_iterator = std::vector<Eigen::Vector3d>::const_iterator;

    auto sum_linear_systems = [](const LinearSystem &a, const LinearSystem &b) {
        return LinearSystem(a.first + b.first, a.second + b.second);
    };

    auto [JTJ, JTr] = tbb::parallel_reduce(
        // Range
        tbb::blocked_range<points_iterator>{points.cbegin(), points.cend()},
        // Identity
        LinearSystem(Eigen::Matrix6d::Zero(), Eigen::Vector6d::Zero()),
        // 1st Lambda: Fused data association and closed-form symmetric 6x6 normal equations
        [&](const tbb::blocked_range<points_iterator> &r, LinearSystem J) -> LinearSystem {
            auto &[H, b] = J;
            for (auto it = r.begin(); it != r.end(); ++it) {
                const Eigen::Vector3d &source = *it;
                const auto &[target, distance] = voxel_map.GetClosestNeighbor(source);
                if (distance >= max_correspondence_distance) continue;

                const Eigen::Vector3d residual = source - target;
                const double w = kernel_scale2 / square(kernel_scale + residual.squaredNorm());

                const double sx = source.x();
                const double sy = source.y();
                const double sz = source.z();
                const double wx = w * sx;
                const double wy = w * sy;
                const double wz = w * sz;

                // J_r = [I_3, -[s]_x]: accumulate upper triangle of J_r^T * w * J_r
                H(0, 0) += w;
                H(1, 1) += w;
                H(2, 2) += w;

                H(0, 4) += wz;
                H(0, 5) -= wy;
                H(1, 3) -= wz;
                H(1, 5) += wx;
                H(2, 3) += wy;
                H(2, 4) -= wx;

                const double wxx = wx * sx;
                const double wyy = wy * sy;
                const double wzz = wz * sz;
                H(3, 3) += wyy + wzz;
                H(4, 4) += wxx + wzz;
                H(5, 5) += wxx + wyy;
                H(3, 4) -= wx * sy;
                H(3, 5) -= wx * sz;
                H(4, 5) -= wy * sz;

                // J_r^T * w * residual = [w * residual; w * (s x residual)]
                const double wrx = w * residual.x();
                const double wry = w * residual.y();
                const double wrz = w * residual.z();
                b(0) += wrx;
                b(1) += wry;
                b(2) += wrz;
                b(3) += sy * wrz - sz * wry;
                b(4) += sz * wrx - sx * wrz;
                b(5) += sx * wry - sy * wrx;
            }
            return J;
        },
        // 2nd Lambda: Parallel reduction of the private Jacobians
        sum_linear_systems);

    JTJ.triangularView<Eigen::StrictlyLower>() = JTJ.transpose();
    return {JTJ, JTr};
}
}  // namespace

namespace kiss_icp {

Registration::Registration(int max_num_iteration, double convergence_criterion, int max_num_threads)
    : max_num_iterations_(max_num_iteration),
      convergence_criterion_(convergence_criterion),
      // Only manipulate the number of threads if the user specifies something greater than 0
      max_num_threads_(max_num_threads > 0 ? max_num_threads
                                           : tbb::this_task_arena::max_concurrency()) {
    // This global variable requires static duration storage to be able to manipulate the max
    // concurrency from TBB across the entire class
    static const auto tbb_control_settings = tbb::global_control(
        tbb::global_control::max_allowed_parallelism, static_cast<size_t>(max_num_threads_));
}

Sophus::SE3d Registration::AlignPointsToMap(const std::vector<Eigen::Vector3d> &frame,
                                            const VoxelHashMap &voxel_map,
                                            const Sophus::SE3d &initial_guess,
                                            const double max_distance,
                                            const double kernel_scale) {
    if (voxel_map.Empty()) return initial_guess;

    // Equation (9)
    std::vector<Eigen::Vector3d> source = frame;
    TransformPoints(initial_guess, source);

    // ICP-loop
    Sophus::SE3d T_icp = Sophus::SE3d();
    for (int j = 0; j < max_num_iterations_; ++j) {
        // Equations (10) & (11)
        const auto &[JTJ, JTr] = BuildLinearSystem(source, voxel_map, max_distance, kernel_scale);
        const Eigen::Vector6d dx = JTJ.ldlt().solve(-JTr);
        const Sophus::SE3d estimation = Sophus::SE3d::exp(dx);
        // Equation (12)
        TransformPoints(estimation, source);
        // Update iterations
        T_icp = estimation * T_icp;
        // Termination criteria
        if (dx.norm() < convergence_criterion_) break;
    }
    // Spit the final transformation
    return T_icp * initial_guess;
}

}  // namespace kiss_icp
