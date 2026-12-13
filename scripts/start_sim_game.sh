#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
runtime=${ZL_RUNTIME:-}
if [[ -f "$HOME/.local/share/zl-rcss/env.sh" ]]; then
  source "$HOME/.local/share/zl-rcss/env.sh"
fi
if [[ -n "$runtime" ]]; then export ZL_RUNTIME="$runtime"; fi
exec python3 -B "$root/simulation/start_team.py" --match "$@"
