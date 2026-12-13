#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ -f "$HOME/.local/share/zl-rcss/env.sh" ]]; then
  source "$HOME/.local/share/zl-rcss/env.sh"
fi
deps=${ZROOT:-"$HOME/.local/share/zl-rcss"}
trt=${TRT_ROOT:-"$deps/tensorrt-10.14.1"}
cuda=${CUDA_ROOT:-"$deps/cuda-12.9"}
build="$root/build/rcss-gpu"
if [[ ! -x "$trt/bin/trtexec" || ! -f "$cuda/include/cuda_runtime_api.h" ]]; then
  echo "Set TRT_ROOT and CUDA_ROOT to the TensorRT 10 and CUDA 12 SDKs. See simulation/README.md." >&2
  exit 1
fi
export LD_LIBRARY_PATH="$trt/lib:$cuda/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export CUDA_CACHE_PATH="${CUDA_CACHE_PATH:-$deps/cache/cuda}"
cmake -S "$root/simulation" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DZ01_TENSORRT=ON -DTRT_ROOT="$trt" -DCUDA_ROOT="$cuda"
cmake --build "$build" -j"${JOBS:-8}"
python3 -B "$root/simulation/engines.py" "$build" "$trt/bin/trtexec"
