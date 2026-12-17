#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root"
bash simulation/scripts/check_sim_env.sh
source simulation/scripts/sim_env.sh
cmake -S simulation -B build/rcss -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DZ01_TENSORRT=OFF -DBUILD_TESTING=ON -DZL_RUNTIME="$ZL_RUNTIME"
cmake --build build/rcss -j "${JOBS:-4}"
ctest --test-dir build/rcss --output-on-failure
build/rcss/z01_player --help >/dev/null
echo "CPU player ready. Start simulation/scripts/start_sim_server.sh and simulation/scripts/start_sim_game.sh in separate terminals."
