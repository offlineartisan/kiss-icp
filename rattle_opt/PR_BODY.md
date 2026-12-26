> **AI disclosure:** AI agents wrote this patch, its tests and this description, working under my direction.

KISS-ICP LiDAR odometry calls `std::sqrt` on every distance comparison inside `VoxelHashMap::GetClosestNeighbor` and `VoxelHashMap::AddPoints`. Comparing squared norms and taking one `std::sqrt` at the end speeds up `GetClosestNeighbor` by 2.20x (GCC) or 2.26x (Clang) on a dense urban scan, and speeds up single-threaded `Registration::AlignPointsToMap` by 1.35x (GCC) or 1.36x (Clang).

## What users get

Setup: Linux x86-64 on an AMD Ryzen 9 7900X3D pinned to CPU 0 (`taskset -c 0`). Each number is the median over 25 rounds after warmup (20 rounds for ICP). Both arms build `main` (`1ffa7d7`) and this patch with default `CMAKE_BUILD_TYPE=Release` (`-O3 -DNDEBUG`) and default `KISSConfig` (`voxel_size = 1.0`, `max_points_per_voxel = 20`):

| Workload | GCC 16.2.1 before | GCC 16.2.1 after | Speedup | Clang 23.1.5 before | Clang 23.1.5 after | Speedup |
|---|---:|---:|---:|---:|---:|---:|
| `GetClosestNeighbor` urban surface (15k queries, ~10.5 pts/voxel) | 21,285.9 us | 9,655.6 us | 2.20x | 21,133.2 us | 9,361.3 us | 2.26x |
| `GetClosestNeighbor` repeated small (15k queries) | 16,072.2 us | 8,498.1 us | 1.89x | 15,387.6 us | 8,392.6 us | 1.83x |
| `GetClosestNeighbor` sparse volumetric (15k queries, ~1.8 pts/voxel) | 11,199.8 us | 7,485.9 us | 1.50x | 11,628.7 us | 7,436.6 us | 1.56x |
| `GetClosestNeighbor` `voxel_size=0.5`, `K=50` (10k queries) | 5,977.2 us | 4,432.4 us | 1.35x | 5,866.3 us | 4,438.2 us | 1.32x |
| `AddPoints` urban steady-state (25k pts) | 1,528.2 us | 1,217.0 us | 1.26x | 1,282.1 us | 1,080.0 us | 1.19x |
| `AddPoints` volumetric steady-state (25k pts) | 1,232.1 us | 1,145.3 us | 1.08x | 1,270.8 us | 1,167.0 us | 1.09x |
| `AddPoints` volumetric copy+insert (25k pts) | 2,581.1 us | 2,520.4 us | 1.02x | 2,505.9 us | 2,453.0 us | 1.02x |
| `Registration::AlignPointsToMap` (6k scan, 1 thread) | 78,253.1 us | 58,001.4 us | 1.35x | 80,639.3 us | 59,193.9 us | 1.36x |

The C++ library, Python package, and ROS 2 node all call `VoxelHashMap.cpp`. No backend bypasses this code. Sparse clouds with 1 point per voxel gain less because hash lookups dominate. No tested workload regressed.

Complete cost on a minimal linked executable calling `AddPoints` and `GetClosestNeighbor`:
- **Linked code size (`size`):** GCC `.text` drops from 14,395 B to 14,055 B (-340 B, total 15,603 B to 15,263 B). Clang `.text` drops from 13,731 B to 13,698 B (-33 B, total 14,595 B to 14,570 B).
- **Stack (`g++ -O3 -fstack-usage`):** `GetClosestNeighbor` stays at 112 B static (0 B delta). `AddPoints` stays at 176 B static (0 B delta).
- **Runtime helpers (`nm -u`):** GCC adds 0 symbols. Clang adds `sqrt@GLIBC_2.2.5` as the `errno` fallback for the final `std::sqrt` because `-fno-math-errno` is off. Non-negative inputs still take hardware `sqrtsd`.
- **Maintenance:** `VoxelHashMap.cpp` changes by +18/-15 lines (+3 net lines). An opt-in C++ unit test sits behind `KISS_ICP_BUILD_TESTS` (default `OFF`).

## What changed

- **`cpp/kiss_icp/core/VoxelHashMap.cpp`:**
  - `VoxelHashMap::GetClosestNeighbor` runs once per source point per ICP iteration from `DataAssociation` (`cpp/kiss_icp/core/Registration.cpp`). Previously `std::min_element` called `(lhs - query).norm() < (rhs - query).norm()`, running up to `2*(K-1)+1` square roots per occupied voxel across 27 stencil shifts. The new loop scans `squaredNorm()` once per point starting from `+inf` and calls `std::sqrt` once at the end. When no finite neighbor exists, `std::isinf(closest_distance2)` returns `(Eigen::Vector3d::Zero(), std::numeric_limits<double>::max())`, matching the previous sentinel.
  - `VoxelHashMap::AddPoints` runs once per frame via `VoxelHashMap::Update` (`cpp/kiss_icp/pipeline/KissICP.cpp`) and Python `_VoxelHashMap._add_points`. It now compares `(voxel_point - point).squaredNorm() < map_resolution2`, matching `max_distance2` in `RemovePointsFarFromLocation`.
  - `PointToVoxel` in `cpp/kiss_icp/core/VoxelUtils.hpp` stays unchanged. Multiplying by `1.0 / voxel_size` shifts `std::floor` by -1 on 34/401 exact multiples at `voxel_size = 0.7`.
- **`cpp/kiss_icp/CMakeLists.txt`**, **`cpp/kiss_icp/tests/CMakeLists.txt`**, **`cpp/kiss_icp/tests/test_voxel_hashmap.cpp`:**
  - Added an opt-in C++17 unit test (`-DKISS_ICP_BUILD_TESTS=ON`, default `OFF`). It covers empty maps, ties, zero distance, overflow/NaN points, `AddPoints` thresholds and caps, all 27 stencil shifts, random clouds against a `norm()` reference, and ICP pose recovery.

## Testing

> **Parity scope:** "bit-exact", "0 ULP", "0 LSB" and similar wording here means our tests found no differences on Linux x86-64 (GCC 16.2.1, Clang 23.1.5) and emulated ARM64 Linux (`zig c++` 0.17.1 + `qemu-aarch64-static`), with the compilers and flags we used. We have not tested other architectures.

Configurations covered: default `KISSConfig` (`voxel_size = 1.0`, `max_points_per_voxel = 20`) plus `voxel_size` in `{0.3, 0.5, 0.7, 1.5, 2.0}` and `max_points_per_voxel` in `{1, 5, 15, 50}`.

- **Linux x86-64 GCC 16.2.1 (`-O3 -DNDEBUG -Werror ...`), run:** `test_voxel_hashmap` passed. Against unmodified `main` at `-ffp-contract=off`, 3,606/3,606 query records and 23,678/23,678 map points showed 0 differences (0 ULP). Max difference against an independent `long double` reference was `8.882e-16` (same as before).
- **Linux x86-64 Clang 23.1.5 (`-O3 -DNDEBUG -Werror ...`), run:** `test_voxel_hashmap` passed. Against unmodified `main` at `-ffp-contract=off`, 3,606/3,606 query records and 23,678/23,678 map points showed 0 differences (0 ULP).
- **ASan + UBSan (GCC 16.2.1 `-fsanitize=address,undefined -fno-sanitize-recover=all`), run:** `test_voxel_hashmap` passed with 0 errors.
- **ARM64 Linux (`zig c++ -target aarch64-linux-musl -O3` + `qemu-aarch64-static`), run (emulated correctness only, no ARM speed claims):** 1,602/1,602 records and 9,897/9,897 map points showed 0 differences under both default FP contraction and `-ffp-contract=off`.
- **Formatting:** `clang-format --dry-run --Werror` passed.
- **macOS ARM64 and Windows MSVC:** not tested.

Note on boundary ties: IEEE-754 binary64 `sqrt` is monotone, so `min_i sqrt(d_i^2)` equals `sqrt(min_i d_i^2)` (0 ULP). If two points have distinct squared distances within ~0.5 ULP that round to the same `sqrt`, squared-norm order picks the closer point while returning the same distance.

To rerun the unit test:

```sh
cmake -S cpp/kiss_icp -B build -DCMAKE_BUILD_TYPE=Release -DKISS_ICP_BUILD_TESTS=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Proof

> **Proof scope:** the proofs cover our separate Rattle kernels, not this patch.

Our separate Rattle kernels (`voxel_nearest_aos_base`, `voxel_nearest_aos_opt`, `voxel_any_within_aos_base`, `voxel_any_within_aos_opt`, `voxel_nearest_soa_avx2_opt`) and proof module `SqrtMono.antt` prove termination, memory safety, binary64 `sqrt` monotonicity, strict-order reflection, and min-distance equality (`val (sqrt (min_list x xs)) == val (min_sqrt_list (sqrt x) xs)`) with 0 axioms. The proofs sit on a local `rattle-opt` branch (not published to a public URL).
