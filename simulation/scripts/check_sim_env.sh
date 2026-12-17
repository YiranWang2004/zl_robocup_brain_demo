#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root"
if (( $# > 1 )) || [[ -n ${1:-} && $1 != --live ]]; then
  echo "Usage: bash simulation/scripts/check_sim_env.sh [--live]" >&2
  exit 2
fi
source simulation/scripts/sim_env.sh
fail() { echo "$*  Run bash simulation/scripts/setup_sim.sh" >&2; exit 1; }
for tool in cmake ctest ninja c++ python3 git; do
  command -v "$tool" >/dev/null || fail "Missing $tool."
done
[[ -f "${ZL_RUNTIME:-}/manifest.json" ]] || fail "Missing ZL_RUNTIME/manifest.json."
sha256sum --check simulation/model/SHA256SUMS || fail "Check the simulation ONNX models."
python3 -B -c 'import numpy, scipy, cv2, onnxruntime, yaml' || fail "Check client Python dependencies."
python3 -B simulation/tests/policy_test.py "$ZL_RUNTIME" || fail "Check the Z01 runtime."
repo=${RCSSSERVERMJ_REPO:-"$root/../rcssservermj"}
server_python=${RCSSSERVERMJ_PYTHON:-${SPY:-"$sim_home/server-venv/bin/python"}}
[[ -f "$repo/src/rcsssmj/__main__.py" && -x "$server_python" ]] || fail "Check RCSSSERVERMJ_REPO and RCSSSERVERMJ_PYTHON."
branch=$(git -C "$repo" branch --show-current 2>/dev/null || true)
if [[ "$branch" != RCAP_Changsha ]]; then
  echo "Warning: expected server branch RCAP_Changsha, found ${branch:-unknown}." >&2
fi
PYTHONPATH="$repo/src" "$server_python" -B -c 'import glfw, mujoco, numpy, OpenGL, rcsssmj.__main__' || fail "Check server Python dependencies."
probe=$(mktemp -d)
trap 'rm -r -- "$probe"' EXIT
cmake -S simulation -B "$probe" -G Ninja -DCMAKE_BUILD_TYPE=Release -DZL_RUNTIME="$ZL_RUNTIME"
echo "Simulation dependency checks passed."
if [[ ${1:-} == --live ]]; then
  [[ -x build/rcss/z01_player ]] || { echo "Run bash simulation/scripts/build_sim.sh first." >&2; exit 1; }
  "$server_python" -B simulation/tests/live.py "$repo" build/rcss --match --teams --field large --players 3
fi
