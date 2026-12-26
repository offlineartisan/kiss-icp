#ifndef KISS_ICP_RATTLE_H
#define KISS_ICP_RATTLE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Baseline AoS nearest-neighbor search (models upstream std::min_element with
 * per-comparison sqrt on both sides + final sqrt).
 *
 * Preconditions:
 *   - pts_ptr != NULL if pts_len > 0, and pts_len >= 3 * n, n <= 1_000_000
 *   - out_dist_ptr != NULL, out_dist_len >= 1, non-aliasing with pts_ptr
 * Returns:
 *   - best index in [0, n) and writes best Euclidean distance to out_dist_ptr[0],
 *     or n and writes DBL_MAX to out_dist_ptr[0] when no finite neighbor < DBL_MAX exists.
 */
size_t kiss_icp_rattle_voxel_nearest_aos_base(const double *pts_ptr,
                                              size_t pts_len,
                                              size_t n,
                                              double qx,
                                              double qy,
                                              double qz,
                                              double *out_dist_ptr,
                                              size_t out_dist_len);

/*
 * Baseline AoS proximity predicate (models upstream VoxelHashMap::AddPoints
 * std::any_of comparing norm() < map_resolution).
 *
 * Preconditions:
 *   - pts_ptr != NULL if pts_len > 0, and pts_len >= 3 * n, n <= 1_000_000
 * Returns:
 *   - 1 if any point has Euclidean distance < map_resolution, else 0.
 */
uint32_t kiss_icp_rattle_voxel_any_within_aos_base(const double *pts_ptr,
                                                   size_t pts_len,
                                                   size_t n,
                                                   double qx,
                                                   double qy,
                                                   double qz,
                                                   double map_resolution);

/*
 * Optimized AoS single-pass squared-norm nearest-neighbor search + single final sqrt.
 *
 * Preconditions:
 *   - pts_ptr != NULL if pts_len > 0, and pts_len >= 3 * n, n <= 1_000_000
 *   - out_dist_ptr != NULL, out_dist_len >= 1, non-aliasing with pts_ptr
 * Returns:
 *   - best index in [0, n) and writes sqrt(best_d2) to out_dist_ptr[0],
 *     or n and writes DBL_MAX to out_dist_ptr[0] when no finite neighbor exists.
 */
size_t kiss_icp_rattle_voxel_nearest_aos_opt(const double *pts_ptr,
                                             size_t pts_len,
                                             size_t n,
                                             double qx,
                                             double qy,
                                             double qz,
                                             double *out_dist_ptr,
                                             size_t out_dist_len);

/*
 * Optimized AoS proximity predicate (zero sqrt calls, compares d2 < map_resolution2).
 *
 * Preconditions:
 *   - pts_ptr != NULL if pts_len > 0, and pts_len >= 3 * n, n <= 1_000_000
 * Returns:
 *   - 1 if any point has squared Euclidean distance < map_resolution2, else 0.
 */
uint32_t kiss_icp_rattle_voxel_any_within_aos_opt(const double *pts_ptr,
                                                  size_t pts_len,
                                                  size_t n,
                                                  double qx,
                                                  double qy,
                                                  double qz,
                                                  double map_resolution2);

/*
 * Optimized AVX2 f64x4 FMA SoA nearest-neighbor search + single final sqrt.
 *
 * Preconditions:
 *   - px_len >= n, py_len >= n, pz_len >= n, n <= 1_000_000
 *   - out_dist_ptr != NULL, out_dist_len >= 1, non-aliasing with px/py/pz
 * Returns:
 *   - best index in [0, n) and writes sqrt(best_d2) to out_dist_ptr[0],
 *     or n and writes DBL_MAX to out_dist_ptr[0] when no finite neighbor exists.
 */
size_t kiss_icp_rattle_voxel_nearest_soa_avx2_opt(const double *px_ptr,
                                                  size_t px_len,
                                                  const double *py_ptr,
                                                  size_t py_len,
                                                  const double *pz_ptr,
                                                  size_t pz_len,
                                                  size_t n,
                                                  double qx,
                                                  double qy,
                                                  double qz,
                                                  double *out_dist_ptr,
                                                  size_t out_dist_len);

#ifdef __cplusplus
}
#endif

#endif /* KISS_ICP_RATTLE_H */
