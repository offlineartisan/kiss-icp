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
#include "Preprocessing.hpp"

#include <tbb/blocked_range.h>
#include <tbb/global_control.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <sophus/se3.hpp>
#include <vector>

namespace kiss_icp {

Preprocessor::Preprocessor(const double max_range,
                           const double min_range,
                           const bool deskew,
                           const int max_num_threads)
    : max_range_(max_range),
      min_range_(min_range),
      deskew_(deskew),
      max_num_threads_(max_num_threads > 0 ? max_num_threads
                                           : tbb::this_task_arena::max_concurrency()) {
    // This global variable requires static duration storage to be able to manipulate the max
    // concurrency from TBB across the entire class
    static const auto tbb_control_settings = tbb::global_control(
        tbb::global_control::max_allowed_parallelism, static_cast<size_t>(max_num_threads_));
}

std::vector<Eigen::Vector3d> Preprocessor::Preprocess(const std::vector<Eigen::Vector3d> &frame,
                                                      const std::vector<double> &timestamps,
                                                      const Sophus::SE3d &relative_motion) const {
    if (max_range_ <= 0.0 || frame.empty()) {
        return {};
    }

    const double max_range2 = max_range_ * max_range_;
    const bool check_min_range = (min_range_ >= 0.0);
    const double min_range2 = check_min_range ? (min_range_ * min_range_) : 0.0;
    const auto in_range = [&](const Eigen::Vector3d &point) {
        const double range2 = point.squaredNorm();
        return range2 < max_range2 && (!check_min_range || range2 > min_range2);
    };

    if (!deskew_ || timestamps.empty()) {
        std::vector<Eigen::Vector3d> preprocessed_frame;
        preprocessed_frame.reserve(frame.size());
        for (const auto &point : frame) {
            if (in_range(point)) {
                preprocessed_frame.emplace_back(point);
            }
        }
        preprocessed_frame.shrink_to_fit();
        return preprocessed_frame;
    }

    const auto &[min_it, max_it] = std::minmax_element(timestamps.cbegin(), timestamps.cend());
    const double min_time = *min_it;
    const double dt = *max_it - min_time;
    const auto omega = relative_motion.log();
    const Eigen::Vector3d v = omega.head<3>();
    const Eigen::Vector3d phi = omega.tail<3>();
    const double theta0_sq = phi.squaredNorm();
    const double eps = Sophus::Constants<double>::epsilon();

    std::vector<Eigen::Vector3d> deskewed_frame(frame.size());
    if (theta0_sq < eps * eps) {
        // Small-angle / pure-translation branch matching Sophus::SO3::leftJacobian (V = I +
        // 0.5[w]_x)
        const Eigen::Vector3d half_phi_x_v = 0.5 * phi.cross(v);
        tbb::parallel_for(tbb::blocked_range<size_t>{0, deskewed_frame.size()},
                          [&](const tbb::blocked_range<size_t> &r) {
                              for (size_t idx = r.begin(); idx < r.end(); ++idx) {
                                  const auto &point = frame.at(idx);
                                  const double alpha = (timestamps.at(idx) - min_time) / dt - 1.0;
                                  deskewed_frame[idx] = point + alpha * (phi.cross(point) + v) +
                                                        (alpha * alpha) * half_phi_x_v;
                              }
                          });
    } else {
        // Hoist scan-invariant twist decomposition: for theta = alpha * theta0 and u = phi /
        // theta0, R(theta)*p = p + sin(theta)*(u x p) + (1 - cos(theta))*(u x (u x p)),
        // V(theta)*(alpha*v) = alpha*v_par + (sin(theta)/theta0)*v_perp + ((1 -
        // cos(theta))/theta0)*(u x v).
        const double theta0 = std::sqrt(theta0_sq);
        const double inv_theta0 = 1.0 / theta0;
        const Eigen::Vector3d u = phi * inv_theta0;
        const Eigen::Vector3d v_par = u.dot(v) * u;
        const Eigen::Vector3d v_perp_scaled = (v - v_par) * inv_theta0;
        const Eigen::Vector3d u_x_v_scaled = u.cross(v) * inv_theta0;

        tbb::parallel_for(tbb::blocked_range<size_t>{0, deskewed_frame.size()},
                          [&](const tbb::blocked_range<size_t> &r) {
                              for (size_t idx = r.begin(); idx < r.end(); ++idx) {
                                  const auto &point = frame.at(idx);
                                  const double alpha = (timestamps.at(idx) - min_time) / dt - 1.0;
                                  const double half_theta = 0.5 * alpha * theta0;
                                  const double sh = std::sin(half_theta);
                                  const double ch = std::cos(half_theta);
                                  const double s = 2.0 * sh * ch;
                                  const double omc = 2.0 * sh * sh;

                                  const Eigen::Vector3d u_x_p = u.cross(point);
                                  const Eigen::Vector3d u_x_u_x_p = u.cross(u_x_p);
                                  const Eigen::Vector3d rot_p = point + s * u_x_p + omc * u_x_u_x_p;
                                  const Eigen::Vector3d trans =
                                      alpha * v_par + s * v_perp_scaled + omc * u_x_v_scaled;
                                  deskewed_frame[idx] = rot_p + trans;
                              }
                          });
    }

    std::vector<Eigen::Vector3d> preprocessed_frame;
    preprocessed_frame.reserve(deskewed_frame.size());
    for (const auto &point : deskewed_frame) {
        if (in_range(point)) {
            preprocessed_frame.emplace_back(point);
        }
    }
    preprocessed_frame.shrink_to_fit();
    return preprocessed_frame;
}
}  // namespace kiss_icp
