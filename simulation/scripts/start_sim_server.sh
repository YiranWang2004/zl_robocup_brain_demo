#!/usr/bin/env bash
# Launch the sibling soccer server or send one kickoff command to its monitor.
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
field=large
players=3
render=--render
host=127.0.0.1
aport=60000
mport=60001
kickoff=

usage() {
  cat <<'HELP'
bash simulation/scripts/start_sim_server.sh [--field large|middle] [--players 3|5] [--no-render]
                                [--host HOST] [--aport 60000] [--mport 60001]
bash simulation/scripts/start_sim_server.sh --kickoff left|right [--host HOST] [--mport 60001]
Default: Large 3v3, RGB-D, synchronized, MuJoCo window (K left, J right).
Set RCSSSERVERMJ_REPO or RCSSSERVERMJ_PYTHON to override the server paths.
HELP
}

while (($#)); do
  case "$1" in
    --field|--players|--host|--aport|--mport|--kickoff)
      [[ $# -ge 2 && -n "$2" ]] || { echo "Missing value for $1" >&2; exit 2; }
      case "$1" in
        --field) field=$2 ;;
        --players) players=$2 ;;
        --host) host=$2 ;;
        --aport) aport=$2 ;;
        --mport) mport=$2 ;;
        --kickoff) kickoff=$2 ;;
      esac
      shift 2 ;;
    --render|--no-render) render=$1; shift ;;
    --help|-h) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

case "$field" in
  large) size=l ;;
  middle) size=m ;;
  *) echo 'Use --field large or --field middle' >&2; exit 2 ;;
esac
case "$players" in
  3) level=f ;;
  5) level=a ;;
  *) echo 'Use --players 3 or --players 5' >&2; exit 2 ;;
esac

if [[ -n "$kickoff" ]]; then
  [[ "$kickoff" == left || "$kickoff" == right ]] || { echo 'Use --kickoff left or right' >&2; exit 2; }
  exec python3 - "$host" "$mport" "$kickoff" <<'PY'
import socket, struct, sys
host, port, side = sys.argv[1:]
command = f"(kickOff {side})".encode()
try:
    with socket.create_connection((host, int(port)), timeout=5) as monitor:
        monitor.sendall(struct.pack("!I", len(command)) + command)
except (OSError, ValueError, OverflowError) as error:
    sys.exit(f"Kickoff failed: {error}")
print(f"Sent kickoff command ({side})")
PY
fi

source "$root/simulation/scripts/sim_env.sh"
repo=${RCSSSERVERMJ_REPO:-"$root/../rcssservermj"}
python=${RCSSSERVERMJ_PYTHON:-${SPY:-"$sim_home/server-venv/bin/python"}}
[[ -f "$repo/src/rcsssmj/__main__.py" ]] || { echo "Check RCSSSERVERMJ_REPO: $repo" >&2; exit 1; }
[[ -x "$python" ]] || { echo "Check RCSSSERVERMJ_PYTHON: $python" >&2; exit 1; }
repo=$(cd -- "$repo" && pwd)
# Preserve the interpreter's venv symlink when changing the working directory.
[[ "$python" == /* ]] || python="$PWD/$python"
export PYTHONPATH="$repo/src${PYTHONPATH:+:$PYTHONPATH}"
if [[ "$render" == --render ]]; then
  export MUJOCO_GL=glfw
else
  export MUJOCO_GL=egl
fi
mkdir -p "$root/build/rcss-server"
cd "$root/build/rcss-server"
echo "[Z01] $repo  $field ${players}v${players}  $render  agent=$aport monitor=$mport"
exec "$python" -B -u -m rcsssmj --host "$host" --aport "$aport" --mport "$mport" \
  --sync --sequential --no-realtime "$render" --rgbd --rgbd-interval 2 --rgbd-latency 2 \
  --field "hsl_${size}_26" --rules "${size}${level}_26"
