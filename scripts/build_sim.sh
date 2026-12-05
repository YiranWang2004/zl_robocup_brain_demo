#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$root/.local/motion/librobot_common.a" ]]; then
  echo 'Run scripts/setup_sim.sh --runtime /path/to/zl_robot first.' >&2
  exit 1
fi
if ! "$root/.local/venv/bin/python" -c 'import cv2, onnxruntime, scipy' 2>/dev/null; then
  echo 'Run scripts/setup_sim.sh --runtime /path/to/zl_robot to install motion dependencies.' >&2
  exit 1
fi
cmake -S "$root/simulation" -B "$root/build_sim" -DCMAKE_BUILD_TYPE=Release
cmake --build "$root/build_sim" -j "${Z01_BUILD_JOBS:-4}"
ctest --test-dir "$root/build_sim" --output-on-failure
