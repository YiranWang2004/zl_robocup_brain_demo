"""Start Z01 players and supervise their lifetime."""
import argparse
from contextlib import ExitStack
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time


ROOT = Path(__file__).resolve().parents[1]
TEAMS = {"a": ("Blue", 29), "b": ("Red", 30)}


def options(match, argv):
    parser = argparse.ArgumentParser(
        prog="bash scripts/start_sim_game.sh" if match else None,
        description=__doc__, allow_abbrev=False)
    binary = parser.add_mutually_exclusive_group()
    binary.add_argument("--binary", type=Path)
    binary.add_argument("--gpu", action="store_true", help="use build/rcss-gpu instead of build/rcss")
    if match:
        parser.add_argument("--only-team", choices=("a", "b", "both"), default="both",
                            help="a = Blue 29, b = Red 30 (default: both)")
    parser.add_argument("--team", help="override a single team's name")
    parser.add_argument("--team-id", type=int, help="override a single team's ID")
    parser.add_argument("--players", type=int, choices=(3, 5), default=3)
    parser.add_argument("--field", choices=("large", "middle"), default="large")
    parser.add_argument("--home-side", choices=("left", "right"), default="left")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=60000)
    parser.add_argument("--runtime", default=os.getenv("ZL_RUNTIME"))
    parser.add_argument("--cycles", type=int)
    parser.add_argument("--timeout", type=int)
    parser.add_argument("--role", action="append", default=[], metavar="NUMBER=ROLE")
    args = parser.parse_args(argv)
    if not args.runtime:
        parser.error("set ZL_RUNTIME or --runtime")
    if not (Path(args.runtime) / "manifest.json").is_file():
        parser.error(f"missing manifest.json in {args.runtime}")
    if match and args.only_team == "both":
        if args.team is not None or args.team_id is not None:
            parser.error("select --only-team a or b to use --team or --team-id")
        teams = list(TEAMS.values())
    else:
        name, team_id = TEAMS[args.only_team] if match else ("ZJUDancer", 29)
        name = name if args.team is None else args.team
        team_id = team_id if args.team_id is None else args.team_id
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", name) or not 1 <= team_id < 255:
            parser.error("use an alphanumeric team name with _ or - and team ID 1..254")
        teams = [(name, team_id)]
    roles = {}
    for item in args.role:
        n, _, role = item.partition("=")
        if not n.isdecimal() or not 1 <= int(n) <= args.players or role not in ("goal_keeper", "striker"):
            parser.error("use --role 1=goal_keeper or --role 2=striker")
        roles[int(n)] = role

    build = ROOT / "build" / ("rcss-gpu" if args.gpu else "rcss")
    player = args.binary or build / "z01_player"
    if not player.is_file() or not os.access(player, os.X_OK):
        parser.error(f"missing executable {player}, see simulation/README.md")
    if args.gpu:
        lib = Path(os.getenv("GPU_LIB", ROOT.parent / "B-Human/Build/Linux/SimServer/OnnxGpu"))
        if not (lib / "libonnxruntime_providers_cuda.so").is_file():
            parser.error(f"set GPU_LIB to the ONNX Runtime CUDA library directory (tried {lib})")
        os.environ["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, [str(lib), os.getenv("LD_LIBRARY_PATH")]))
        if "ZROOT" in os.environ:
            os.environ.setdefault("CUDA_CACHE_PATH", str(Path(os.environ["ZROOT"]) / "cache/cuda"))
    command = [player, "--players", str(args.players), "--field", args.field,
               "--home-side", args.home_side, "--host", args.host, "--port", str(args.port),
               "--runtime", args.runtime]
    if args.cycles is not None:
        command.extend(["--cycles", str(args.cycles)])
    if args.timeout is not None:
        command.extend(["--timeout", str(args.timeout)])
    return args, teams, roles, command


def supervise(args, teams, roles, command, logs):
    children = {}
    pending = {}
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        with ExitStack() as files:
            for team, team_id in teams:
                for n in range(1, args.players + 1):
                    name = f"{team}_{n}"
                    role = roles.get(n, "goal_keeper" if n == 1 else "striker")
                    cmd = [*command, "--team", team, "--team-id", str(team_id),
                           "--number", str(n), "--role", role]
                    if logs is None:
                        children[name] = subprocess.Popen(cmd)
                    else:
                        path = logs / f"{name}.log"
                        with path.open("wb") as out:
                            children[name] = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT)
                        pending[name] = files.enter_context(path.open("rb"))

            sides = {}
            while children:
                for name, process in list(children.items()):
                    code = process.poll()
                    if code:
                        detail = f"，请查看 {logs / (name + '.log')}" if logs else ""
                        print(f"{name} 异常退出 ({code}){detail}", file=sys.stderr)
                        return 1
                    if name in pending:
                        # The native client confirms its Initial beam with resets=1.
                        stream = pending[name]
                        for line in stream:
                            if b"[rcss]" in line and b" resets=1 " in line:
                                side = line.split(b" side=")[1].split()[0].decode()
                                sides[name.rsplit("_", 1)[0]] = "左" if side == "left" else "右"
                                pending.pop(name).close()
                                if not pending:
                                    roster = "、".join(f"{t}（{sides[t]}侧）" for t, _ in teams)
                                    print(f"{roster} 摆放完成，等双方就绪后按 K 或 J 开球。", flush=True)
                                break
                    if code == 0:
                        del children[name]
                if children:
                    time.sleep(.1)
            return 0
    except KeyboardInterrupt:
        return 130
    finally:
        for p in children.values():
            if p.poll() is None:
                p.terminate()
        for p in children.values():
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        if logs:
            print("本次启动的球员已退出。", flush=True)


def main(argv):
    # The original start_team.py interface keeps one team and inherited stdout.
    match = argv[:1] == ["--match"]
    args, teams, roles, command = options(match, argv[1:] if match else argv)
    logs = None
    if match:
        (ROOT / "build").mkdir(exist_ok=True)
        logs = Path(tempfile.mkdtemp(prefix="rcss-game.", dir=ROOT / "build"))
        roster = "、".join(f"{name} #{number}" for name, number in teams)
        print(f"[Z01] {args.field} {args.players}v{args.players}  {roster}  {args.host}:{args.port}", flush=True)
        print(f"球员日志保存在 {logs}。按 Ctrl+C 停止。", flush=True)
    return supervise(args, teams, roles, command, logs)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
