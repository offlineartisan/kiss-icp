#!/usr/bin/env bash
set -euo pipefail

# Portable multi-arm pinned CPU-0 benchmark for PRBonn/kiss-icp.
# Compares upstream/main vs perf/voxel-hashmap-squared-norm (GCC & Clang)
# plus direct Rattle FFI kernels (rattle-base, rattle-opt-aos, rattle-opt-avx2).
#
# Environment variables (optional):
#   REPO_ROOT                - path to kiss-icp checkout (auto-detected)
#   RATTLE_DSP               - path to rattlecage checkout (default: "$HOME/rattle")
#   RATTLE_BAZEL_DISK_CACHE  - Bazel disk cache (default: "$HOME/.cache/rattle-bazel-disk-cache")
#   BASE_REF                 - baseline git ref (default: "upstream/main")
#   CAND_REF                 - candidate git ref (default: "perf/voxel-hashmap-squared-norm")
#   WORK_DIR                 - scratch build dir (default: "$HOME/scratch/kiss-icp-bench")

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="${REPO_ROOT:-$(cd "$SCRIPT_DIR/../.." && pwd)}"
RATTLE_DSP="${RATTLE_DSP:-$HOME/rattle}"
RATTLE_BAZEL_DISK_CACHE="${RATTLE_BAZEL_DISK_CACHE:-$HOME/.cache/rattle-bazel-disk-cache}"
BASE_REF="${BASE_REF:-upstream/main}"
CAND_REF="${CAND_REF:-perf/voxel-hashmap-squared-norm}"
WORK_DIR="${WORK_DIR:-$HOME/scratch/kiss-icp-bench}"

mkdir -p "$WORK_DIR"
cleanup() { rm -rf "$WORK_DIR"; }
trap cleanup EXIT

BAZEL_OVERRIDES=()
if [[ -d "$RATTLE_DSP/rattle" && -d "$RATTLE_DSP/proofs" ]]; then
    BAZEL_OVERRIDES+=(
        "--override_module=rattle=$RATTLE_DSP/rattle"
        "--override_module=rattle_dsp_proofs=$RATTLE_DSP/proofs"
    )
fi

echo "=== Building Rattle FFI shared library ==="
(
    cd "$REPO_ROOT/rattle_opt"
    bazel build \
        --disk_cache="$RATTLE_BAZEL_DISK_CACHE" \
        "${BAZEL_OVERRIDES[@]}" \
        //:kiss_icp_bridge //:libkiss_icp_rattle.so
    mkdir -p "$WORK_DIR/rattle_lib"
    cp bazel-bin/libkiss_icp_rattle.so "$WORK_DIR/rattle_lib/"
)

extract_and_build() {
    local ref="$1"
    local tag="$2"
    local cc="$3"
    local cxx="$4"
    local src_dir="$WORK_DIR/src_$tag"
    local bld_dir="$WORK_DIR/bld_${tag}_${cxx}"
    if [[ ! -d "$src_dir" ]]; then
        mkdir -p "$src_dir"
        git -C "$REPO_ROOT" archive "$ref" cpp/kiss_icp | tar -x -C "$src_dir"
    fi
    cmake -S "$src_dir/cpp/kiss_icp" -B "$bld_dir" \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_C_COMPILER="$cc" \
        -DCMAKE_CXX_COMPILER="$cxx" >/dev/null
    cmake --build "$bld_dir" -j"$(nproc)" >/dev/null
}

echo "=== Building GCC & Clang baseline and candidate libraries ==="
extract_and_build "$BASE_REF" base gcc g++
extract_and_build "$CAND_REF" cand gcc g++
extract_and_build "$BASE_REF" base clang clang++
extract_and_build "$CAND_REF" cand clang clang++

mapfile -t DEP_INC < <(python3 - "$WORK_DIR/bld_base_g++/compile_commands.json" <<'PY'
import json, shlex, sys
for entry in json.load(open(sys.argv[1])):
    if entry["file"].endswith("VoxelHashMap.cpp"):
        toks = shlex.split(entry["command"])
        i = 0
        while i < len(toks):
            t = toks[i]
            if t == "-isystem" and i + 1 < len(toks):
                print("-isystem"); print(toks[i + 1]); i += 2
            elif t.startswith("-isystem"):
                print(t); i += 1
            else:
                i += 1
        break
PY
)
COMMON_INC=(
    "-I$WORK_DIR/src_base/cpp/kiss_icp/core"
    "-I$WORK_DIR/src_base/cpp"
    "-I$REPO_ROOT/rattle_opt/include"
    "${DEP_INC[@]}"
)

g++ -std=c++17 -O3 -DNDEBUG -Wall -Wextra -DUSE_RATTLE_FFI \
    "${COMMON_INC[@]}" "$REPO_ROOT/rattle_opt/harness/bench_rattle_ffi.cpp" \
    "$WORK_DIR/bld_base_g++/core/libkiss_icp_core.a" \
    -L"$WORK_DIR/rattle_lib" -Wl,-rpath,"$WORK_DIR/rattle_lib" -lkiss_icp_rattle -ltbb -lm \
    -o "$WORK_DIR/bench_gcc_base"

g++ -std=c++17 -O3 -DNDEBUG -Wall -Wextra \
    "${COMMON_INC[@]}" "$REPO_ROOT/rattle_opt/harness/bench_rattle_ffi.cpp" \
    "$WORK_DIR/bld_cand_g++/core/libkiss_icp_core.a" \
    -ltbb -lm -o "$WORK_DIR/bench_gcc_cand"

clang++ -std=c++17 -O3 -DNDEBUG -Wall -Wextra \
    "${COMMON_INC[@]}" "$REPO_ROOT/rattle_opt/harness/bench_rattle_ffi.cpp" \
    "$WORK_DIR/bld_base_clang++/core/libkiss_icp_core.a" \
    -ltbb -lm -o "$WORK_DIR/bench_clang_base"

clang++ -std=c++17 -O3 -DNDEBUG -Wall -Wextra \
    "${COMMON_INC[@]}" "$REPO_ROOT/rattle_opt/harness/bench_rattle_ffi.cpp" \
    "$WORK_DIR/bld_cand_clang++/core/libkiss_icp_core.a" \
    -ltbb -lm -o "$WORK_DIR/bench_clang_cand"

echo "=== Pinned CPU-0 Multi-Arm Benchmark ==="
taskset -c 0 "$WORK_DIR/bench_gcc_base" upstream-gcc
taskset -c 0 "$WORK_DIR/bench_gcc_cand" backport-gcc
taskset -c 0 "$WORK_DIR/bench_clang_base" upstream-clang
taskset -c 0 "$WORK_DIR/bench_clang_cand" backport-clang
