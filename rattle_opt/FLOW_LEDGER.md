# PRBonn/kiss-icp Flow Ledger (Rattle DSP)

Complete audit trail of decisions, upstream policy gates, frozen oracle digests, proved Rattle crates, planted-bug checks, native backport verification, complete cost, and pinned CPU-0 benchmarks.

## 1. Upstream Rules & PR Gate Checklist (`rattlecage-pr` §1)

- **Effective license:** MIT (repo root `LICENSE`, `cpp/kiss_icp/LICENSE`, and every touched file header). Permissive; `rattle-opt` is not copyleft-restricted (kept local-only per workflow policy).
- **AI policy:** None stated in `README.md` or `.github/`. Explicit AI disclosure is included in `PR_BODY.md`.
- **Issue-first rule:** None (`README.md` §Contributing: "just open a Pull Request!").
- **Base branch & template:** `main` (upstream commit `1ffa7d7512f10bfc8b1185095011fa31184019e3`); no PR template under `.github/`.
- **Required tests / formatting / hardware:** `.pre-commit-config.yaml` checks `clang-format` (`.clang-format`, Google style, 4-space indent, 100-col limit); `.github/workflows/cpp.yml` builds `cpp/kiss_icp` with `-Werror` on GCC/Clang/MSVC. No upstream C++ test suite exists; we add opt-in `KISS_ICP_BUILD_TESTS` (`cpp/kiss_icp/tests/test_voxel_hashmap.cpp`).
- **Overlapping open PRs:**
  - PR #505 (`gupta/move_optims`) changes only `VoxelHashMap.cpp:116` (`map_.insert(...)` -> `map_.emplace(...)`). Zero conflict with our hunks (lines 25–75, 98–112).
  - PR #516 proposes sparse LiDAR mode and tests; orthogonal.

## 2. Step 1 — Oracle Freeze & `PointToVoxel` Boundary Audit

- **Host:** Linux x86-64, AMD Ryzen 9 7900X3D 12-Core Processor (24 threads, AVX2/AVX-512), GCC 16.2.1, Clang 23.1.5, Zig 0.17.1, `qemu-aarch64-static`.
- **Frozen oracle (`upstream/main` @ `1ffa7d7`, `-ffp-contract=off`, `test_rattle_ffi.cpp`):**
  - Records: `3606` (`GetClosestNeighbor` edge cases + 6 multi-config LiDAR clouds + 1-thread `Registration::AlignPointsToMap` SE(3) recovery).
  - Total map points across 6 configs: `23678`.
  - Independent `long double` reference max abs error: `8.882e-16`.
  - FNV1a-64 digest: `0xb132481ea1737ad0` (bit-identical on both GCC 16.2.1 and Clang 23.1.5).
- **`PointToVoxel` `inv_voxel_size` decision:**
  - Tested `floor(x / vs)` vs `floor(x * (1.0 / vs))` across `vs ∈ {0.3, 0.5, 0.7, 1.0, 1.2, 1.5, 2.0}` on exact integer multiples `k * vs` (`k ∈ [-200, 200]`) and 100k random points:
  - At `voxel_size = 0.7`, `34 / 401` exact boundary multiples shifted `std::floor` by `-1` into the wrong voxel.
  - **Decision:** Keep exact `point.x() / voxel_size` in `PointToVoxel` (zero ABI change, zero voxel-bin regressions).

## 3. Step 2 & 3 — Proved Rattle Crates (`rattle_opt/`)

- **Jev `dsp_core` match check:** `jev_proof_match.py` errored locally (`failed to locate body for pub fn load_f64x4`); inspected `$RATTLE_DSP/proofs/dsp_core/src/lib.rt` directly per `rattlecage/SKILL.md` §2.2.
- **Reused `@rattle_dsp_proofs//dsp_core` primitives (0 duplicates verified by `dup_scan.py --min 2 --extra rattle_opt`):**
  - `sub64`, `mul64`, `add64`, `sqrt64_total`, `dot3_fma64`, `dot3_fma_f64x4`, `load_f64x4`, `Canon` (`canon`), `SimdLanes64` (`simd_op64`), `Dot` (`dot3_fma64`), `Lanes` (`lane_f64`, `clane_f64`).
- **Proved crates (`#![total]`, `proved = True`, 0 axioms):**
  - `//base:kiss_icp_base` + `//base:kiss_icp_base_test`: `sq_dist3_scalar`, `dist3_scalar`, `voxel_nearest_aos_base` (models upstream `std::min_element` 2 `sqrt`s/comparison + 1 final `sqrt`), `voxel_any_within_aos_base`.
  - `//opt:kiss_icp_opt` + `//opt:kiss_icp_opt_test`: `voxel_nearest_aos_opt` (single-pass squared-norm scan + single final `sqrt64_total`), `voxel_any_within_aos_opt` (0 `sqrt`s), `sq_dist3_fma64`, `sq_dist3_fma_f64x4`, `voxel_nearest_soa_avx2_opt` (4-wide `f64x4` FMA SoA ceiling kernel).
  - `rattle_opt/opt/proofs/SqrtMono.antt` (0 axioms): mechanized proofs of `root_twice_mono`, `root_to_round_mono`, `sqrt_val_mono`, `sqrt64_mono_le`, `sqrt64_lt_implies_lt`, and `min_sqrt_val_eq_sqrt_min_val` (`val (sqrt (min_list x xs)) ≡ val (min_sqrt_list (sqrt x) xs)` over finite non-negative binary64 squared distances).
  - `//:kiss_icp_bridge` + `//:libkiss_icp_rattle.so`: C ABI shared library (`rattle_opt/include/kiss_icp_rattle.h`), 0 `ud2` traps in all 5 exported kernels (`objdump -d -j .rattle.text`).
- **Rattle planted-bug checks:**
  1. `base/src/lib.rt`: `mul64(dz, dz)` -> `mul64(dx, dz)` => **REJECTED** by Rattle verifier.
  2. `opt/src/lib.rt`: `dot3_fma_f64x4(dx, dy, dz, dx, dy, dz)` -> `dot3_fma_f64x4(dx, dy, dz, dx, dy, dy)` => **REJECTED** by Rattle verifier.
- **Reusable proof candidate for `$RATTLE_DSP/proofs/dsp_core/`:** `SqrtMono.antt` (`sqrt64_mono_le`, `sqrt64_lt_implies_lt`, `min_sqrt_val_eq_sqrt_min_val`) is general math (original proof built on `RattleFloats`) and a clean candidate for future promotion to `dsp_core` (not touched here per hard rule).

## 4. Step 4 — Optimization Triage & Native C++ Backport (`perf/voxel-hashmap-squared-norm`)

- **Bucket A (ported to C++17 in `cpp/kiss_icp/core/VoxelHashMap.cpp`, commit `7e304b0`):**
  - Replace `std::min_element` calling `(lhs - query).norm() < (rhs - query).norm()` (`2*(K-1)+1` `sqrt` calls per non-empty voxel × up to 27 stencil voxels, plus re-evaluating current best on every step) with a single-pass `squaredNorm()` scan (`closest_distance2 = +inf` sentinel) and one final `std::sqrt(closest_distance2)` (preserving exact `(Zero, DBL_MAX)` when no finite neighbor exists).
  - Replace `map_resolution = std::sqrt(...)` and `(voxel_point - point).norm() < map_resolution` in `AddPoints` with `map_resolution2 = voxel_size_ * voxel_size_ / max_points_per_voxel_` and `(voxel_point - point).squaredNorm() < map_resolution2`.
- **Bucket B (Rattle-only, kept on `rattle-opt`):**
  - SoA `f64x4` AVX2 FMA kernel (`voxel_nearest_soa_avx2_opt`), which requires changing `tsl::robin_map<Voxel, std::vector<Eigen::Vector3d>>` public AoS storage layout (breaking public `VoxelHashMap::map_` member API).
  - Rattle formal verification verdicts (`#![total]`, `SqrtMono.antt`).

### Verification Matrix Results

| Gate | Toolchain / Target | Status | Result |
|---|---|---|---|
| **GCC Release + CTest** | GCC 16.2.1 `-O3 -Werror -Wall -Wextra -pedantic ...` (x86-64) | **Run (native)** | PASS (1/1 `test_voxel_hashmap`) |
| **Clang Release + CTest** | Clang 23.1.5 `-O3 -Werror -Wall -Wextra -Wconversion` (x86-64) | **Run (native)** | PASS (1/1 `test_voxel_hashmap`) |
| **ASan + UBSan + CTest** | GCC 16.2.1 `-fsanitize=address,undefined -fno-sanitize-recover=all` | **Run (native)** | PASS (0 sanitizer errors) |
| **Formatter** | `clang-format --dry-run --Werror` | **Run (native)** | PASS |
| **Oracle & Direct FFI Parity (GCC)** | GCC 16.2.1 `-ffp-contract=off` vs frozen oracle + `libkiss_icp_rattle.so` | **Run (native)** | PASS: `3606/3606` records, `0` diffs, `0 ULP`, `map_pts=23678/23678`, `digest=0xb132481ea1737ad0`; FFI `240/240` `0 ULP` (`soa_fma <= 1 ULP`, `max_abs=7.105e-15`) |
| **Oracle & Direct FFI Parity (Clang)** | Clang 23.1.5 `-ffp-contract=off` vs frozen oracle + `libkiss_icp_rattle.so` | **Run (native)** | PASS: `3606/3606` records, `0` diffs, `0 ULP`, `map_pts=23678/23678`, `digest=0xb132481ea1737ad0` |
| **Independent Reference (`long double`)** | 6 multi-config LiDAR clouds + edge cases | **Run (native)** | PASS: `0` neighbor mismatches, `max_abs = 8.882e-16` (identical to baseline) |
| **ARM64 Default FP Contraction** | `zig c++ 0.17.1 -target aarch64-linux-musl -O3` + `qemu-aarch64-static` | **Run (emulated correctness only)** | PASS: `1602/1602` records, `0` diffs, `0 ULP`, `map_pts=9897/9897` |
| **ARM64 `-ffp-contract=off`** | `zig c++ 0.17.1 -target aarch64-linux-musl -O3 -ffp-contract=off` + `qemu-aarch64-static` | **Run (emulated correctness only)** | PASS: `1602/1602` records, `0` diffs, `0 ULP`, `map_pts=9897/9897` |
| **macOS ARM64 / Windows MSVC** | — | **Not tested** | Portable C++17 (`<cmath>`, `<limits>`, zero GNU extensions) |

### Native Planted-Bug Checks (`test_voxel_hashmap` on GCC 16.2.1)

| Mutation in `VoxelHashMap.cpp` | Outcome | Catching test |
|---|---|---|
| M1: Replace `std::isinf(closest_distance2)` with `false` | **RED (caught)** | `test_empty_and_sentinel` |
| M2: Replace `distance2 < closest_distance2` with `<=` | **RED (caught)** | `test_ties_and_extreme_values` |
| M3: Omit final `std::sqrt` (`closest_distance2`) | **RED (caught)** | `test_ties_and_extreme_values` / `test_stencil_and_random_clouds` |
| M4: Corrupt `map_resolution2` (`voxel_size_ / max_points_per_voxel_`) | **RED (caught)** | `test_add_points_resolution_and_cap` |

### Complete Cost Audit

| Cost Metric | Baseline (`upstream/main`) | Backport (`perf/voxel-hashmap-squared-norm`) | Delta |
|---|---|---|---|
| Stack: `GetClosestNeighbor` (`g++ -O3 -fstack-usage`) | 112 B static | 112 B static | **0 B** |
| Stack: `AddPoints` (`g++ -O3 -fstack-usage`) | 176 B static | 176 B static | **0 B** |
| Linked `.text` / total (`size`, GCC 16.2.1 `-O3`) | 14,395 B / 15,603 B | 14,055 B / 15,263 B | **-340 B** |
| Linked `.text` / total (`size`, Clang 23.1.5 `-O3`) | 13,731 B / 14,595 B | 13,698 B / 14,570 B | **-33 B / -25 B** |
| Runtime helpers (`nm -u`, GCC 16.2.1) | — | — | **0 new symbols** |
| Runtime helpers (`nm -u`, Clang 23.1.5) | — | `+ sqrt@GLIBC_2.2.5` (libc errno fallback for final `std::sqrt` without `-fno-math-errno`; hardware `sqrtsd` on fast path) | +1 symbol (0 calls on non-negative `d2`) |
| Maintenance (`VoxelHashMap.cpp`) | 133 lines | 136 lines (+18/-15) | **+3 net lines** (+ opt-in unit test) |

## 5. Pinned CPU-0 Multi-Arm Benchmarks

Machine: Linux x86-64, **AMD Ryzen 9 7900X3D**, pinned via `taskset -c 0`, median over 25 rounds (20 rounds for ICP) after warmup, default `CMAKE_BUILD_TYPE=Release` (`-O3 -DNDEBUG`), default `KISSConfig` (`voxel_size = 1.0`, `max_points_per_voxel = 20`) unless noted.

### Full `VoxelHashMap` & ICP Workloads (GCC 16.2.1 & Clang 23.1.5)

| Workload | GCC Upstream (µs) | GCC Backport (µs) | GCC Speedup | Clang Upstream (µs) | Clang Backport (µs) | Clang Speedup |
|---|---:|---:|---:|---:|---:|---:|
| `GetClosestNeighbor` — urban surface LiDAR (15k queries, 3.5k voxels, ~10.5 pts/voxel) | 21,285.9 | 9,655.6 | **2.20×** | 21,133.2 | 9,361.3 | **2.26×** |
| `GetClosestNeighbor` — repeated small L1/L2 hot (15k queries) | 16,072.2 | 8,498.1 | **1.89×** | 15,387.6 | 8,392.6 | **1.83×** |
| `GetClosestNeighbor` — sparse volumetric large (15k queries, 33.5k voxels, ~1.8 pts/voxel) | 11,199.8 | 7,485.9 | **1.50×** | 11,628.7 | 7,436.6 | **1.56×** |
| `GetClosestNeighbor` — dense config (`voxel_size=0.5`, `K=50`, 10k queries) | 5,977.2 | 4,432.4 | **1.35×** | 5,866.3 | 4,438.2 | **1.32×** |
| `AddPoints` — urban surface steady-state (25k pts) | 1,528.2 | 1,217.0 | **1.26×** | 1,282.1 | 1,080.0 | **1.19×** |
| `AddPoints` — volumetric steady-state (25k pts) | 1,232.1 | 1,145.3 | **1.08×** | 1,270.8 | 1,167.0 | **1.09×** |
| `AddPoints` — volumetric copy+insert (25k pts) | 2,581.1 | 2,520.4 | **1.02×** | 2,505.9 | 2,453.0 | **1.02×** |
| **End-to-end `Registration::AlignPointsToMap` (6k scan, 1 thread)** | **78,253.1** | **58,001.4** | **1.35×** | **80,639.3** | **59,193.9** | **1.36×** |

### Direct Rattle FFI Per-Voxel Micro-Kernel Ceiling (20,000 queries, pinned CPU-0)

| Kernel / Arm | `K = 20` (ns/call) | `K = 20` Speedup | `K = 200` (ns/call) | `K = 200` Speedup |
|---|---:|---:|---:|---:|
| `rattle-base` (`voxel_nearest_aos_base`) | 167.3 | 1.00× | 2,005.3 | 1.00× |
| `rattle-opt-aos` (`voxel_nearest_aos_opt`, Bucket A) | 48.1 | **3.48×** | 196.7 | **10.20×** |
| `rattle-opt-avx2` (`voxel_nearest_soa_avx2_opt`, Bucket B ceiling) | 41.6 | **4.02×** | 128.4 | **15.61×** |

Gap attribution: On full `VoxelHashMap::GetClosestNeighbor`, 27 `tsl::robin_map::find` lookups per query dominate after `sqrt` is removed (~644 ns/query total vs ~48 ns for a single K=20 voxel scan). The remaining ~14% per-voxel gap between `rattle-opt-aos` (48.1 ns) and `rattle-opt-avx2` (41.6 ns) at `K = 20` is SoA `f64x4` AVX2 vectorization (Bucket B, requires changing public `VoxelHashMap::map_` AoS layout).
