#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
source "$root/simulation/scripts/sim_env.sh"
exec python3 -B "$root/simulation/start_team.py" --match "$@"
