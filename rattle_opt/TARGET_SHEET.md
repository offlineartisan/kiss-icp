# PRBonn/kiss-icp Target Sheet (Rattle DSP)

Complete execution-environment, numerical-contract, and upstream-policy specification for `PRBonn/kiss-icp`.
Every target claim, exactness claim, and benchmark traces directly to the build configurations recorded here and executed by `rattle_opt/scripts/check.sh`.

## 1. Repository & Upstream Policy

| Field | Value | Source |
|---|---|---|
| **Upstream repository** | `https://github.com/PRBonn/kiss-icp` | `README.md`, `git remote -v` |
| **Scratchpad fork** | `https://github.com/offlineartisan/kiss-icp` (`origin`) | Local clone |
| **Root license** | MIT (`LICENSE`, `cpp/kiss_icp/LICENSE`) | `LICENSE` |
| **Target-file licenses** | MIT header in `cpp/kiss_icp/core/VoxelHashMap.cpp`, `cpp/kiss_icp/core/VoxelHashMap.hpp`, `cpp/kiss_icp/core/VoxelUtils.hpp`, `cpp/kiss_icp/core/Registration.cpp`, `cpp/kiss_icp/pipeline/KissICP.cpp` (all MIT; zero copyleft code or flags) | File headers |
| **PR base branch** | `main` | `.github/workflows/cpp.yml`, `git branch -r` |
| **Branch convention** | Topic branches (e.g., `perf/voxel-hashmap-squared-norm`); keep `rattle_opt/` isolated on local `rattle-opt` | Repository & rattlecage policy |
| **AI policy** | None stated; disclose AI authorship explicitly per `rattlecage-pr` | Repo inspection |
| **Issue-first rule** | None stated (`README.md`: "just open a Pull Request!") | `README.md` |
| **Formatter** | `clang-format` (`.clang-format`: Google style, 4-space indent, 100-col limit, `Standard: c++17`, `SortIncludes: true`, `PointerAlignment: Right`, `BinPackParameters: false`; `.pre-commit-config.yaml` pins `mirrors-clang-format` v14.0.0) | `.clang-format`, `.pre-commit-config.yaml` |
| **Compiler warning gates** | GNU: `-Werror -Wall -Wextra -pedantic -Wcast-align -Wcast-qual -Wconversion -Wdisabled-optimization -Woverloaded-virtual`; Clang/AppleClang: `-Werror -Wall -Wextra -Wconversion -Wno-sign-conversion`; MSVC: `/W4 /WX` | `cpp/kiss_icp/cmake/CompilerOptions.cmake` |
| **C++ standard** | C++17 (`cxx_std_17`) | `cpp/kiss_icp/cmake/CompilerOptions.cmake` |
| **Sanitizer presets** | None in CMake; local verification adds `-fsanitize=address,undefined -fno-sanitize-recover=all` | Local gate |
| **Upstream test suite** | No C++ test target in `cpp/kiss_icp/`; `python/tests/test_kiss_icp.py` only tests `from kiss_icp.kiss_icp import KissICP` | Repo inspection |
| **Coding conventions** | `namespace kiss_icp`, PascalCase methods (`GetClosestNeighbor`, `AddPoints`), `snake_case_` struct members (`voxel_size_`, `max_distance_`), suffix `2` for squared quantities (`max_distance2` in `RemovePointsFarFromLocation`), `const auto &`, Eigen `Eigen::Vector3d` / `.squaredNorm()` | `cpp/kiss_icp/core/VoxelHashMap.cpp` |

### Work in Flight

Checked via `gh pr list --repo PRBonn/kiss-icp --state all --limit 25` and `remotes/upstream/*`:

- **PR #505 (OPEN):** *"Optimize local variable usage with std::move"* (`remotes/upstream/gupta/move_optims`). Touches `VoxelHashMap.cpp:116` (`map_.insert({voxel, std::move(voxel_points)})` -> `map_.emplace(voxel, std::move(voxel_points))`). Non-overlapping with our changes in `GetClosestNeighbor` (lines 46–70) and `AddPoints` (lines 98, 107).
- **PR #516 (OPEN):** *"Add an opt-in sparse LiDAR mode"*. Proposes `cpp/tests/` and sparse mode options; orthogonal to `VoxelHashMap` distance evaluation.
- **PR #510 (CLOSED):** *"Move hash function in kiss_icp namespace"*. Closed; `std::hash<kiss_icp::Voxel>` remains in `VoxelUtils.hpp`.
- **PR #494 (CLOSED):** *"Optimize by removing extra loop and using emplace"*. Closed.

## 2. Intended Execution Environments & Build Matrix

| Target / Preset | Hot-Path Backend | Compiler / Arch | Default FP Contraction | Stack Constraints | Verification Method |
|---|---|---|---|---|---|
| **Linux x86-64 Release (default)** | `kiss_icp_core` (`VoxelHashMap.cpp` + Eigen 3.4.0 + `tsl::robin_map` + TBB) | GCC 16.2.1 / x86-64 (`-O3 -DNDEBUG`) | OFF (`-O3` on x86-64 without `-mfma`) | TBB worker threads (default 8 MB Linux stack) | **Run (native)** — CMake build, parity/edge suite, ASan+UBSan, `-fstack-usage`, pinned CPU-0 benchmark |
| **Linux x86-64 Clang Release** | `kiss_icp_core` | Clang 23.1.5 / x86-64 (`-O3 -DNDEBUG`) | OFF without `-mfma` (or fast when FMA enabled) | TBB worker threads | **Run (native)** — CMake build, parity/edge suite, pinned CPU-0 benchmark |
| **Linux ARM64 (`ubuntu-24.04-arm`)** | `kiss_icp_core` | Clang / GCC / aarch64 | **ON by default** on Clang aarch64 (`fmadd`) | 8 MB Linux stack | **Run (emulated correctness only)** via `zig c++ -target aarch64-linux-musl -O3` (default FP contraction + `-ffp-contract=off`) under `qemu-aarch64-static`; no ARM speed claims |
| **macOS ARM64 (`macos-14`, `macos-15`)** | `kiss_icp_core` | Apple Clang / arm64 | **ON by default** | 8 MB main / 512 KB pthread | **Not tested on real macOS hardware** (covered for aarch64 Clang FP contraction semantics via `zig c++` + QEMU above) |
| **Windows x86-64 (`windows-2022`)** | `kiss_icp_core` | MSVC (`/W4 /WX`) | OFF (`/fp:precise`) | 1 MB default stack | **Not tested** (portable standard C++17, zero GNU extensions, `<cmath>` + `<limits>`) |

## 3. Configuration Options

| Option | Default | Effect on output | Effect on speed or memory | Upstream tests that build it |
|---|---|---|---|---|
| `CMAKE_BUILD_TYPE` | `Release` (forced in `cpp/kiss_icp/CMakeLists.txt:44`) | None (`-O3 -DNDEBUG`) | Full optimization | `.github/workflows/cpp.yml` |
| `USE_SYSTEM_EIGEN3` | `ON` (falls back to FetchContent Eigen 3.4.0) | None | Header-only Eigen vector ops | `cpp_api` (FetchContent) & `cpp_api_dev` (system) |
| `USE_SYSTEM_SOPHUS` | `ON` (falls back to FetchContent Sophus) | None | Header-only SE(3) transforms | `cpp_api` & `cpp_api_dev` |
| `USE_SYSTEM_TSL-ROBIN-MAP` | `ON` (falls back to FetchContent `tsl::robin_map`) | None | Hash table storage | `cpp_api` & `cpp_api_dev` |
| `USE_SYSTEM_TBB` | `ON` (falls back to FetchContent oneTBB) | None (parallel execution order in `DataAssociation`) | Multi-threaded ICP correspondence search | `cpp_api` & `cpp_api_dev` |
| `KISSConfig::voxel_size` | `1.0` | Sets voxel grid spacing & `map_resolution` | Controls map density & voxel occupancy | Runtime parameter |
| `KISSConfig::max_points_per_voxel` | `20` | Caps points per voxel & sets `map_resolution = sqrt(voxel_size^2 / max_points_per_voxel)` | Controls inner loop bound `K <= 20` | Runtime parameter |

Default configuration (`Release`, FetchContent/system Eigen 3.4.0 + `tsl::robin_map` + Sophus + TBB, `voxel_size = 1.0`, `max_points_per_voxel = 20`) is tested and benchmarked first, plus varied `voxel_size` (`0.3`, `0.5`, `0.7`, `1.0`, `1.5`, `2.0`) and `max_points_per_voxel` (`1`, `5`, `20`, `50`).

## 4. Shipped-Build Impact Truth Table

- **`cpp/kiss_icp/core/VoxelHashMap.cpp` (`GetClosestNeighbor`, `AddPoints`):**
  - **Executed by:** **All shipped targets** — C++ library (`libkiss_icp_core.a`), Python package (`kiss_icp_pybind` via `Registration::AlignPointsToMap` and `_VoxelHashMap`), and ROS 2 node (`kiss_icp::pipeline::KissICP::RegisterFrame`).
  - **Callers:**
    - `VoxelHashMap::GetClosestNeighbor` is called once per source point per ICP iteration inside `DataAssociation()` (`cpp/kiss_icp/core/Registration.cpp:71`).
    - `VoxelHashMap::AddPoints` is called once per frame via `VoxelHashMap::Update()` (`cpp/kiss_icp/core/VoxelHashMap.cpp:85` <- `KissICP::RegisterFrame` `cpp/kiss_icp/pipeline/KissICP.cpp:61`) and via Python `_VoxelHashMap._add_points`.
  - **Bypassed by:** None (there is no alternate BLAS/SIMD/GPU backend for `VoxelHashMap`).
- **`cpp/kiss_icp/core/VoxelUtils.hpp` (`PointToVoxel`):**
  - **Audit result:** Replacing `point.x() / voxel_size` with `point.x() * (1.0 / voxel_size)` changes voxel bin assignments on exact multiples for non-power-of-two `voxel_size` (e.g., `34/401` integer multiples `k * 0.7` shift `std::floor` by `-1`). Therefore, `PointToVoxel` is kept **unchanged** with exact IEEE-754 division to guarantee zero voxel-bin regressions.

## 5. Numerical & Cross-Backend API Contract

- **Two references:**
  1. **Previous implementation (compatibility oracle):** Unmodified upstream `VoxelHashMap::GetClosestNeighbor`, `VoxelHashMap::AddPoints`, and `Registration::AlignPointsToMap` at commit `1ffa7d7`, compiled with identical compiler and flags.
  2. **Independent reference (accuracy):** Independent high-precision (`long double` / exact rational `Python fractions.Fraction` / `mpmath`) 3D Euclidean nearest-neighbor search over the exact same 27-voxel neighborhood, verifying both chosen neighbor and returned distance.
- **Precision regime (Regime B with scoped tie-breaking semantics):**
  - **Returned distance in `GetClosestNeighbor`:** Bit-exact (**0 ULP**) against unmodified upstream on all non-contracted builds (`-ffp-contract=off`, and default GCC x86-64 without `-mfma`) across all finite non-overflowing point clouds, because IEEE-754 binary64 `sqrt` is monotonically non-decreasing (`a <= b => fl(sqrt(a)) <= fl(sqrt(b))`), so `min_i fl(sqrt(d_i^2)) == fl(sqrt(min_i d_i^2))` holds identically.
  - **Empty-neighborhood sentinel:** When no finite-squared-distance neighbor exists in the 27-voxel stencil, returns `(Eigen::Vector3d::Zero(), std::numeric_limits<double>::max())`, matching upstream bit-for-bit.
  - **Degenerate `sqrt`-rounding tie behavior:** If two points have distinct squared distances `d_1^2 < d_2^2` that collapse to the same rounded `fl(sqrt(d_1^2)) == fl(sqrt(d_2^2))` (within ~0.5 ULP of `d^2`, ~10^-16 relative) and `p_2` precedes `p_1`, upstream keeps `p_2` while squared-norm comparison selects the strictly closer `p_1` (returning the identical distance `fl(sqrt(d_1^2)) == fl(sqrt(d_2^2))`).
  - **`AddPoints` threshold:** Comparing `d2 < voxel_size^2 / max_points_per_voxel` avoids double-rounding `sqrt` on both sides of `<`. On exact `sqrt`-rounding boundary values where `d2 < r2` yet `fl(sqrt(d2)) == fl(sqrt(r2))`, `d2 < r2` strictly matches the exact mathematical inequality `||p - q||_2 < sqrt(v^2 / K)` (closer to the independent exact reference).
  - **FP contraction scope:** Under ARM64 Clang default `-ffp-contract=on`, Eigen's `(neighbor - query).squaredNorm()` may contract multiply-adds identically in both baseline and candidate; we verify both `-ffp-contract=off` and default ARM64 contraction under `zig c++` + `qemu-aarch64-static`.

## 6. Stack Frame Budget

Baseline (`g++ 16.2.1 -std=c++17 -O3 -DNDEBUG -fPIC -fstack-usage` on unmodified `VoxelHashMap.cpp`):
- `VoxelHashMap::GetClosestNeighbor`: **112 B** (static)
- `VoxelHashMap::AddPoints`: **176 B** (static)
- `VoxelHashMap::RemovePointsFarFromLocation`: **80 B** (static)
- `VoxelHashMap::Update`: **32 B** / **80 B** (static)

Budget gates:
- Hard fail: any function frame delta `> 32 KB` (or any wrapper frame `> 4 KB`).
- Review warning: any function frame delta `> 8 KB`.
- Target: zero stack growth (expected <= 0 B delta on both `GetClosestNeighbor` and `AddPoints`).

## 7. Role of Rattle on Each Target

- **x86-64 Linux (`rattle_opt/` on local branch `rattle-opt`):**
  - `rattle_opt/base/` (`kiss_icp_base`): `#![total]`, `proved = True`, 0 axioms. Models upstream's per-comparison `sqrt64_total(dx^2 + dy^2 + dz^2)` nearest-neighbor reduction and `AddPoints` distance predicate, reusing `@rattle_dsp_proofs//dsp_core::{sub64, mul64, add64, sqrt64_total}`.
  - `rattle_opt/opt/` (`kiss_icp_opt`): `#![total]`, `proved = True`, 0 axioms. Models the single-pass squared-norm min scan + single final `sqrt64_total`, plus 4-wide AVX2 `f64x4` SoA squared-distance kernel reusing `@rattle_dsp_proofs//dsp_core::{load_f64x4, dot3_fma64, dot3_fma_f64x4, sqrt64_total}`, together with zero-axiom AnTT proof of IEEE-754 binary64 `sqrt` monotonicity (`0 <= val a <= val b -> le (sqrt a) (sqrt b)` and `lt (sqrt a) (sqrt b) -> lt a b`) and min-distance preservation.
  - Direct C++ FFI (`rattle_opt/include/kiss_icp_rattle.h` + `libkiss_icp_rattle.so`): linked by `rattle_opt/harness/` to cross-check upstream C++, native backport, `rattle-base`, and `rattle-opt`.
- **All shipped targets (Linux x86-64/ARM64, macOS, Windows):** The clean C++17 patch on topic branch `perf/voxel-hashmap-squared-norm` ships with zero Rattle dependencies. Rattle proofs cover only the x86-64 Linux kernels in `rattle_opt/`, never the C++ patch.
