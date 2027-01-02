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
#include "VoxelHashMap.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sophus/se3.hpp>
#include <vector>

#include "VoxelUtils.hpp"

namespace kiss_icp {

std::tuple<Eigen::Vector3d, double> VoxelHashMap::GetClosestNeighbor(
    const Eigen::Vector3d &query) const {
    if (!query.allFinite()) {
        return std::make_tuple(Eigen::Vector3d::Zero(), std::numeric_limits<double>::max());
    }
    // Convert the point to voxel coordinates
    const auto voxel = PointToVoxel(query, voxel_size_);
    // Find the nearest neighbor using squared distances and hierarchical voxel-box lower bounds
    Eigen::Vector3d closest_neighbor = Eigen::Vector3d::Zero();
    double closest_distance2 = std::numeric_limits<double>::infinity();

    const auto scan_voxel = [&](const Voxel &query_voxel) {
        const auto search = map_.find(query_voxel);
        if (search != map_.end()) {
            const auto &points = search.value();
            for (const auto &point : points) {
                const double dist2 = (point - query).squaredNorm();
                if (dist2 < closest_distance2) {
                    closest_neighbor = point;
                    closest_distance2 = dist2;
                }
            }
        }
    };

    // Inspect the query's own voxel first so the upper bound tightens before neighbor probes.
    scan_voxel(voxel);

    // Precompute lower-bound squared axis distances to adjacent voxel planes (-1, 0, +1).
    // A conservative 1e-12 relative slack guards against 1-ULP rounding in PointToVoxel.
    const bool can_prune = (voxel_size_ > 0.0);
    double gx[3] = {0.0, 0.0, 0.0};
    double gy[3] = {0.0, 0.0, 0.0};
    double gz[3] = {0.0, 0.0, 0.0};
    if (can_prune) {
        const auto fill_axis = [&](double q, int v, double (&g)[3]) {
            const double lo = static_cast<double>(v) * voxel_size_;
            const double hi = static_cast<double>(static_cast<int64_t>(v) + 1) * voxel_size_;
            const double slack = (std::abs(q) + voxel_size_) * 1e-12;
            const double gn = std::max(0.0, (q - lo) - slack);
            const double gp = std::max(0.0, (hi - q) - slack);
            g[0] = 0.0;      // shift 0
            g[1] = gp * gp;  // shift +1
            g[2] = gn * gn;  // shift -1
        };
        fill_axis(query.x(), voxel.x(), gx);
        fill_axis(query.y(), voxel.y(), gy);
        fill_axis(query.z(), voxel.z(), gz);
    }

    static constexpr int shifts[3] = {0, 1, -1};
    for (int ix = 0; ix < 3; ++ix) {
        const double lbx = gx[ix];
        if (lbx > closest_distance2) continue;
        const int vx = voxel.x() + shifts[ix];
        for (int iy = 0; iy < 3; ++iy) {
            const double lbxy = lbx + gy[iy];
            if (lbxy > closest_distance2) continue;
            const int vy = voxel.y() + shifts[iy];
            for (int iz = 0; iz < 3; ++iz) {
                if (ix == 0 && iy == 0 && iz == 0) continue;
                if (lbxy + gz[iz] > closest_distance2) continue;
                scan_voxel(Voxel{vx, vy, voxel.z() + shifts[iz]});
            }
        }
    }

    const double closest_distance = std::isinf(closest_distance2)
                                        ? std::numeric_limits<double>::max()
                                        : std::sqrt(closest_distance2);
    return std::make_tuple(closest_neighbor, closest_distance);
}

std::vector<Eigen::Vector3d> VoxelHashMap::Pointcloud() const {
    std::vector<Eigen::Vector3d> points;
    points.reserve(map_.size() * static_cast<size_t>(max_points_per_voxel_));
    std::for_each(map_.cbegin(), map_.cend(), [&](const auto &map_element) {
        const auto &voxel_points = map_element.second;
        points.insert(points.end(), voxel_points.cbegin(), voxel_points.cend());
    });
    points.shrink_to_fit();
    return points;
}

void VoxelHashMap::Update(const std::vector<Eigen::Vector3d> &points,
                          const Eigen::Vector3d &origin) {
    AddPoints(points);
    RemovePointsFarFromLocation(origin);
}

void VoxelHashMap::Update(const std::vector<Eigen::Vector3d> &points, const Sophus::SE3d &pose) {
    std::vector<Eigen::Vector3d> points_transformed(points.size());
    std::transform(points.cbegin(), points.cend(), points_transformed.begin(),
                   [&](const auto &point) { return pose * point; });
    const Eigen::Vector3d &origin = pose.translation();
    Update(points_transformed, origin);
}

void VoxelHashMap::AddPoints(const std::vector<Eigen::Vector3d> &points) {
    const double map_resolution2 = voxel_size_ * voxel_size_ / max_points_per_voxel_;
    std::for_each(points.cbegin(), points.cend(), [&](const auto &point) {
        const auto voxel = PointToVoxel(point, voxel_size_);
        auto search = map_.find(voxel);
        if (search != map_.end()) {
            auto &voxel_points = search.value();
            if (voxel_points.size() == max_points_per_voxel_ ||
                std::any_of(voxel_points.cbegin(), voxel_points.cend(),
                            [&](const auto &voxel_point) {
                                return (voxel_point - point).squaredNorm() < map_resolution2;
                            })) {
                return;
            }
            voxel_points.emplace_back(point);
        } else {
            std::vector<Eigen::Vector3d> voxel_points;
            voxel_points.reserve(max_points_per_voxel_);
            voxel_points.emplace_back(point);
            map_.insert({voxel, std::move(voxel_points)});
        }
    });
}

void VoxelHashMap::RemovePointsFarFromLocation(const Eigen::Vector3d &origin) {
    const auto max_distance2 = max_distance_ * max_distance_;
    for (auto it = map_.begin(); it != map_.end();) {
        const auto &[voxel, voxel_points] = *it;
        const auto &pt = voxel_points.front();
        if ((pt - origin).squaredNorm() >= (max_distance2)) {
            it = map_.erase(it);
        } else {
            ++it;
        }
    }
}
}  // namespace kiss_icp
