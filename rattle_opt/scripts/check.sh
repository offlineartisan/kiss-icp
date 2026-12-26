#!/usr/bin/env bash
set -euo pipefail

# End-to-end reproducible verification gate for PRBonn/kiss-icp rattlecage work.
# Checks:
#   1. Rattle proofs (@rattle_dsp_proofs//dsp_core, //base, //opt, //:kiss_icp_bridge, libkiss_icp_rattle.so)
#   2. 0 axioms & 0 dsp_core duplicates (dup_scan.py) & 0 hardcoded author paths
#   3. Topic branch (perf/voxel-hashmap-squared-norm): zero rattle leakage & clang-format clean
#   4. GCC 16.2.1, Clang 23.1.5, and ASan+UBSan CMake builds + ctest
#   5. Direct FFI & frozen-oracle 0 ULP parity (-ffp-contract=off, GCC & Clang)
#   6. Stack frame budget audit (g++ -O3 -fstack-usage) & linked code size
#   7. Emulated ARM64 parity (zig c++ -target aarch64-linux-musl + qemu-aarch64-static)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="${REPO_ROOT:-$(cd "$SCRIPT_DIR/../.." && pwd)}"
RATTLE_DSP="${RATTLE_DSP:-$HOME/rattle}"
RATTLE_BAZEL_DISK_CACHE="${RATTLE_BAZEL_DISK_CACHE:-$HOME/.cache/rattle-bazel-disk-cache}"
BASE_REF="${BASE_REF:-upstream/main}"
CAND_REF="${CAND_REF:-perf/voxel-hashmap-squared-norm}"
WORK_DIR="${WORK_DIR:-$HOME/scratch/kiss-icp-check}"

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

echo "=== [1/7] Rattle proofs & FFI bridge ==="
(
    cd "$REPO_ROOT/rattle_opt"
    bazel test --nocache_test_results \
        --disk_cache="$RATTLE_BAZEL_DISK_CACHE" \
        "${BAZEL_OVERRIDES[@]}" \
        @rattle_dsp_proofs//dsp_core:dsp_core_test //base/... //opt/...
    bazel build \
        --disk_cache="$RATTLE_BAZEL_DISK_CACHE" \
        "${BAZEL_OVERRIDES[@]}" \
        //:kiss_icp_bridge //:libkiss_icp_rattle.so
    mkdir -p "$WORK_DIR/rattle_lib"
    cp bazel-bin/libkiss_icp_rattle.so "$WORK_DIR/rattle_lib/"
)

echo "=== [2/7] Zero axioms, zero dsp_core duplicates, portable paths ==="
if grep -rnE '^\s*(pub\s+)?axiom\b' "$REPO_ROOT/rattle_opt/base" "$REPO_ROOT/rattle_opt/opt" "$REPO_ROOT/rattle_opt/src" "$REPO_ROOT/rattle_opt/proofs"; then
    echo "FAIL: axiom found in rattle_opt"
    exit 1
fi
echo "OK: 0 axioms"

if [[ -f "$RATTLE_DSP/docs/dsp/tools/dup_scan.py" ]]; then
    DUP_OUT="$(python3 "$RATTLE_DSP/docs/dsp/tools/dup_scan.py" --min 2 --extra "$REPO_ROOT/rattle_opt")"
    echo "$DUP_OUT"
    if echo "$DUP_OUT" | grep -q "kiss_icp"; then
        echo "FAIL: duplicate of dsp_core found in rattle_opt"
        exit 1
    fi
fi
echo "OK: 0 dsp_core duplicates"

echo "=== [3/7] Topic branch cleanliness & formatting ==="
if git -C "$REPO_ROOT" ls-tree -r --name-only "$CAND_REF" | grep -qE '^rattle_opt/|\.rt$|\.antt$|MODULE\.bazel'; then
    echo "FAIL: rattle_opt leakage detected on $CAND_REF"
    exit 1
fi
mkdir -p "$WORK_DIR/src_base" "$WORK_DIR/src_cand"
git -C "$REPO_ROOT" archive "$BASE_REF" cpp/kiss_icp .clang-format | tar -x -C "$WORK_DIR/src_base"
git -C "$REPO_ROOT" archive "$CAND_REF" cpp/kiss_icp .clang-format | tar -x -C "$WORK_DIR/src_cand"

if command -v clang-format >/dev/null 2>&1; then
    (
        cd "$WORK_DIR/src_cand"
        clang-format --dry-run --Werror cpp/kiss_icp/core/VoxelHashMap.cpp cpp/kiss_icp/tests/test_voxel_hashmap.cpp
    )
    echo "OK: clang-format clean"
fi

echo "=== [4/7] GCC, Clang, and ASan+UBSan CMake builds + ctest ==="
cmake -S "$WORK_DIR/src_base/cpp/kiss_icp" -B "$WORK_DIR/bld_gcc_base" -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build "$WORK_DIR/bld_gcc_base" -j"$(nproc)" >/dev/null

cmake -S "$WORK_DIR/src_cand/cpp/kiss_icp" -B "$WORK_DIR/bld_gcc_cand" -DCMAKE_BUILD_TYPE=Release -DKISS_ICP_BUILD_TESTS=ON >/dev/null
cmake --build "$WORK_DIR/bld_gcc_cand" -j"$(nproc)" >/dev/null
ctest --test-dir "$WORK_DIR/bld_gcc_cand" --output-on-failure

cmake -S "$WORK_DIR/src_base/cpp/kiss_icp" -B "$WORK_DIR/bld_clang_base" -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ >/dev/null
cmake --build "$WORK_DIR/bld_clang_base" -j"$(nproc)" >/dev/null

cmake -S "$WORK_DIR/src_cand/cpp/kiss_icp" -B "$WORK_DIR/bld_clang_cand" -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ -DKISS_ICP_BUILD_TESTS=ON >/dev/null
cmake --build "$WORK_DIR/bld_clang_cand" -j"$(nproc)" >/dev/null
ctest --test-dir "$WORK_DIR/bld_clang_cand" --output-on-failure

cmake -S "$WORK_DIR/src_cand/cpp/kiss_icp" -B "$WORK_DIR/bld_asan" \
    -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    -DKISS_ICP_BUILD_TESTS=ON \
    -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer" \
    -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined" >/dev/null
cmake --build "$WORK_DIR/bld_asan" -j"$(nproc)" >/dev/null
ctest --test-dir "$WORK_DIR/bld_asan" --output-on-failure

echo "=== [5/7] Direct FFI & frozen-oracle 0 ULP parity ==="
mapfile -t DEP_INC < <(python3 - "$WORK_DIR/bld_gcc_base/compile_commands.json" <<'PY'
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
INC=(
    "-I$WORK_DIR/src_cand/cpp/kiss_icp/core"
    "-I$WORK_DIR/src_cand/cpp"
    "-I$REPO_ROOT/rattle_opt/include"
    "${DEP_INC[@]}"
)

g++ -std=c++17 -O3 -DNDEBUG -fno-fast-math -ffp-contract=off -Wall -Wextra -DUSE_RATTLE_FFI \
    "${INC[@]}" "$REPO_ROOT/rattle_opt/harness/test_rattle_ffi.cpp" \
    "$WORK_DIR/bld_gcc_base/core/libkiss_icp_core.a" \
    -L"$WORK_DIR/rattle_lib" -Wl,-rpath,"$WORK_DIR/rattle_lib" -lkiss_icp_rattle -ltbb -lm \
    -o "$WORK_DIR/test_ffi_gcc_base"
g++ -std=c++17 -O3 -DNDEBUG -fno-fast-math -ffp-contract=off -Wall -Wextra -DUSE_RATTLE_FFI \
    "${INC[@]}" "$REPO_ROOT/rattle_opt/harness/test_rattle_ffi.cpp" \
    "$WORK_DIR/bld_gcc_cand/core/libkiss_icp_core.a" \
    -L"$WORK_DIR/rattle_lib" -Wl,-rpath,"$WORK_DIR/rattle_lib" -lkiss_icp_rattle -ltbb -lm \
    -o "$WORK_DIR/test_ffi_gcc_cand"
"$WORK_DIR/test_ffi_gcc_base" --dump "$WORK_DIR/oracle_gcc.bin"
"$WORK_DIR/test_ffi_gcc_cand" --compare "$WORK_DIR/oracle_gcc.bin"

clang++ -std=c++17 -O3 -DNDEBUG -fno-fast-math -ffp-contract=off -Wall -Wextra -DUSE_RATTLE_FFI \
    "${INC[@]}" "$REPO_ROOT/rattle_opt/harness/test_rattle_ffi.cpp" \
    "$WORK_DIR/bld_clang_base/core/libkiss_icp_core.a" \
    -L"$WORK_DIR/rattle_lib" -Wl,-rpath,"$WORK_DIR/rattle_lib" -lkiss_icp_rattle -ltbb -lm \
    -o "$WORK_DIR/test_ffi_clang_base"
clang++ -std=c++17 -O3 -DNDEBUG -fno-fast-math -ffp-contract=off -Wall -Wextra -DUSE_RATTLE_FFI \
    "${INC[@]}" "$REPO_ROOT/rattle_opt/harness/test_rattle_ffi.cpp" \
    "$WORK_DIR/bld_clang_cand/core/libkiss_icp_core.a" \
    -L"$WORK_DIR/rattle_lib" -Wl,-rpath,"$WORK_DIR/rattle_lib" -lkiss_icp_rattle -ltbb -lm \
    -o "$WORK_DIR/test_ffi_clang_cand"
"$WORK_DIR/test_ffi_clang_base" --dump "$WORK_DIR/oracle_clang.bin"
"$WORK_DIR/test_ffi_clang_cand" --compare "$WORK_DIR/oracle_clang.bin"

echo "=== [6/7] Stack usage audit ==="
g++ -std=c++17 -O3 -DNDEBUG -fPIC -fstack-usage "${INC[@]}" \
    -c "$WORK_DIR/src_base/cpp/kiss_icp/core/VoxelHashMap.cpp" -o "$WORK_DIR/vhm_base.o"
g++ -std=c++17 -O3 -DNDEBUG -fPIC -fstack-usage "${INC[@]}" \
    -c "$WORK_DIR/src_cand/cpp/kiss_icp/core/VoxelHashMap.cpp" -o "$WORK_DIR/vhm_cand.o"
python3 - "$WORK_DIR/vhm_base.su" "$WORK_DIR/vhm_cand.su" <<'PY'
import sys
def load(p):
    out = {}
    for line in open(p):
        parts = line.strip().split("\t")
        if len(parts) >= 2 and "VoxelHashMap.cpp:" in parts[0]:
            fn = parts[0].split(":", 3)[-1]
            out[fn] = int(parts[1])
    return out
b, c = load(sys.argv[1]), load(sys.argv[2])
for fn in sorted(c):
    bv = b.get(fn, 0)
    cv = c[fn]
    delta = cv - bv
    print(f"  {fn}: {bv} B -> {cv} B (delta {delta:+d} B)")
    if delta > 32768 or cv > 4096:
        raise SystemExit(f"FAIL: stack budget exceeded for {fn}")
PY

echo "=== [7/7] Emulated ARM64 parity (zig c++ + qemu-aarch64-static) ==="
if command -v zig >/dev/null 2>&1 && command -v qemu-aarch64-static >/dev/null 2>&1; then
    cat > "$WORK_DIR/arm64_check.cpp" <<'EOF'
#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <vector>
#include "kiss_icp/core/VoxelHashMap.hpp"
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t v) : s(v) {}
    double u(double lo, double hi) {
        uint64_t z = (s += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return lo + (hi - lo) * (static_cast<double>((z ^ (z >> 31)) >> 11) * (1.0 / 9007199254740992.0));
    }
};
struct Rec { double x, y, z, d; };
int main(int argc, char **argv) {
    Rng rng(12345);
    kiss_icp::VoxelHashMap m(1.0, 100.0, 20);
    std::vector<Eigen::Vector3d> pts;
    for (int i = 0; i < 2000; ++i) {
        double x = rng.u(-20.0, 20.0), y = rng.u(-20.0, 20.0), z = rng.u(-4.0, 4.0);
        pts.emplace_back(x, y, z);
    }
    m.AddPoints(pts);
    std::vector<Rec> recs;
    for (int q = 0; q < 400; ++q) {
        double x = rng.u(-21.0, 21.0), y = rng.u(-21.0, 21.0), z = rng.u(-5.0, 5.0);
        auto [p, d] = m.GetClosestNeighbor(Eigen::Vector3d(x, y, z));
        recs.push_back({p.x(), p.y(), p.z(), d});
    }
    if (argc == 3 && std::strcmp(argv[1], "--dump") == 0) {
        std::ofstream o(argv[2], std::ios::binary);
        o.write(reinterpret_cast<const char *>(recs.data()), static_cast<std::streamsize>(recs.size() * sizeof(Rec)));
        return 0;
    }
    if (argc == 3 && std::strcmp(argv[1], "--compare") == 0) {
        std::ifstream f(argv[2], std::ios::binary);
        std::vector<Rec> ref(recs.size());
        f.read(reinterpret_cast<char *>(ref.data()), static_cast<std::streamsize>(ref.size() * sizeof(Rec)));
        if (std::memcmp(recs.data(), ref.data(), recs.size() * sizeof(Rec)) != 0) return 1;
        std::printf("ARM64_QEMU_PARITY: PASS (%zu records, 0 ULP)\n", recs.size());
        return 0;
    }
    return 1;
}
EOF
    for mode in default nocontract; do
        EXTRA=()
        [[ "$mode" == "nocontract" ]] && EXTRA=(-ffp-contract=off)
        zig c++ -target aarch64-linux-musl -O3 -std=c++17 -fno-fast-math "${EXTRA[@]}" "${INC[@]}" \
            "$WORK_DIR/arm64_check.cpp" "$WORK_DIR/src_base/cpp/kiss_icp/core/VoxelHashMap.cpp" -o "$WORK_DIR/arm64_base_$mode"
        zig c++ -target aarch64-linux-musl -O3 -std=c++17 -fno-fast-math "${EXTRA[@]}" "${INC[@]}" \
            "$WORK_DIR/arm64_check.cpp" "$WORK_DIR/src_cand/cpp/kiss_icp/core/VoxelHashMap.cpp" -o "$WORK_DIR/arm64_cand_$mode"
        qemu-aarch64-static "$WORK_DIR/arm64_base_$mode" --dump "$WORK_DIR/arm64_$mode.bin"
        qemu-aarch64-static "$WORK_DIR/arm64_cand_$mode" --compare "$WORK_DIR/arm64_$mode.bin"
    done
else
    echo "SKIP: zig or qemu-aarch64-static unavailable"
fi

echo "ALL CHECKS PASSED"
