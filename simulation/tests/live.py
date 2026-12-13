"""Run a client against a disposable, synchronous local server."""
import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time


@contextmanager
def server(root, field, players, interval=2, latency=2):
    with socket.socket() as agent, socket.socket() as monitor:
        for listener in (agent, monitor):
            listener.bind(("127.0.0.1", 0))
        port, mport = (listener.getsockname()[1] for listener in (agent, monitor))
    rules = field[0] + ("f" if players == 3 else "a") + "_26"
    args = [sys.executable, "-B", "-u", "-m", "rcsssmj", "--host", "127.0.0.1",
            "--aport", str(port), "--mport", str(mport), "--no-realtime", "--sync",
            "--sequential", "--no-render", "--field", f"hsl_{field[0]}_26", "--rules", rules]
    if interval:
        args.extend(["--rgbd", "--rgbd-interval", str(interval), "--rgbd-latency", str(latency)])
    env = dict(os.environ, PYTHONPATH=str(root.resolve() / "src"), MUJOCO_GL="egl")
    with tempfile.TemporaryDirectory() as work:
        log = Path(work) / "server.log"
        with log.open("wb") as output:
            process = subprocess.Popen(args, env=env, cwd=work, stdout=output, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 25
            while b"Starting server... DONE!" not in log.read_bytes():
                if process.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("server startup failed")
                time.sleep(.05)
            yield port, mport, work
        except BaseException:
            print(log.read_text(errors="replace")[-2500:], file=sys.stderr)
            raise
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def check_trt(log, count=1):
    for model in ("Detection", "Segmentation"):
        if log.count(f"[{model}] TensorRT FP16 enabled:") != count:
            raise RuntimeError(f"expected {count} TensorRT FP16 {model} sessions")


def monitor_command(port, cmd):
    with socket.create_connection(("127.0.0.1", port), timeout=5) as sock:
        sock.sendall(struct.pack("!I", len(cmd)) + cmd)


def match(opts, port, monitor, work):
    """Exercise the actual player(s), including a referee-driven Initial -> Ready."""
    player = opts.build.resolve() / "z01_player"
    launcher = Path(__file__).resolve().parents[1] / "start_team.py"
    count = opts.players if opts.teams else 1
    cycles = 460 if opts.recovery else opts.cycles
    jobs = []
    try:
        for i, team in enumerate(("Blue", "Red") if opts.teams else ("Blue",)):
            command = ([sys.executable, launcher, "--binary", player] if opts.teams
                       else [player, "--number", "2"])
            command += ["--team", team, "--team-id", str(29+i), "--players", str(opts.players),
                        "--field", opts.field, "--port", str(port), "--cycles", str(cycles),
                        "--runtime", str(opts.runtime.resolve())]
            log = Path(work) / (team + ".log")
            with log.open("wb") as out:
                job = subprocess.Popen(command, cwd=work, env=dict(os.environ, HOME=work),
                                       stdout=out, stderr=subprocess.STDOUT)
                jobs.append((job, log))
        deadline = time.monotonic() + 360 + cycles
        events = [(50, b"(kickOff Left)")]
        if opts.recovery:
            # A forward fall in Ready. The agent learns about it via its own sensors.
            events.append((100, b"(agent (unum 2)(team Blue)(move3d -5.5 -6.8 .50 0.707107 0 0.707107 0))"))
        for when, cmd in events:
            while not all(log.read_bytes().count(f" cycles={when} ".encode()) >= count for _, log in jobs):
                if time.monotonic() > deadline or any(p.poll() is not None for p,_ in jobs):
                    raise RuntimeError(f"players did not reach cycle {when} together")
                time.sleep(.05)
            monitor_command(monitor, cmd)
        for job, log in jobs:
            code = job.wait(timeout=max(1, deadline-time.monotonic()))
            output = log.read_text(errors="replace")
            if code or "bind failed" in output:
                raise RuntimeError("player failure")
            if opts.gpu:
                check_trt(output, count)
            lines = [line for line in output.splitlines() if "[rcss]" in line]
            ready = [line for line in lines if " cycles=100 " in line]
            final = [line for line in lines if f" cycles={cycles} " in line]
            print(*final, sep="\n")
            if len(ready) != count or len(final) != count or any(
                    "gc=1" not in line or "resets=1" not in line or "odom=98 " not in line for line in ready):
                raise RuntimeError("missing placement, odometry or Ready")
            if opts.recovery:
                rise = [line for line in lines if "model=z01_amp_recovery recover=3" in line]
                if (not rise or "model=z01_pa_walk recover=0" not in final[0]
                        or float(final[0].split("upright=")[1]) < .95 or "resets=1" not in final[0]):
                    raise RuntimeError("player did not recover from the fall")
                print(rise[0])
    except BaseException:
        for _, log in jobs:
            print(log.read_text(errors="replace")[-1800:], file=sys.stderr)
        raise
    finally:
        for job,_ in jobs:
            if job.poll() is None:
                job.terminate()
            try:
                job.wait(timeout=10)
            except subprocess.TimeoutExpired:
                job.kill()
                job.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    parser.add_argument("build", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--native", action="store_true", help="run both vision models and Brain")
    mode.add_argument("--motion", action="store_true", help="test walking and fullbody odometry")
    mode.add_argument("--match", action="store_true", help="run actual players through Initial and Ready")
    mode.add_argument("--recovery", action="store_true", help="test a forward fall in Large 3v3 Ready")
    parser.add_argument("--cycles", type=int, default=150, help="duration of --match (at least 150)")
    parser.add_argument("--runtime", type=Path, default=os.getenv("ZL_RUNTIME"))
    parser.add_argument("--players", type=int, choices=(3, 5), default=3)
    parser.add_argument("--gpu", action="store_true", help="require both native models to use TensorRT FP16")
    parser.add_argument("--teams", action="store_true", help="fill both rosters with probes or --match players")
    parser.add_argument("--field", choices=("large","middle"), default="large", help="native or match field")
    opts = parser.parse_args()
    if opts.recovery and (opts.teams or opts.field != "large" or opts.players != 3):
        parser.error("--recovery uses one player on Large 3v3")
    if opts.match and opts.cycles < 150:
        parser.error("use at least 150 cycles for --match")
    if (opts.motion or opts.match or opts.recovery) and not opts.runtime:
        parser.error("set ZL_RUNTIME or --runtime")
    if opts.motion:
        with server(opts.server, "large", 3) as (port, _, work):
            subprocess.run([opts.build.resolve() / "motion_probe", str(port), opts.runtime.resolve()],
                           cwd=work, env=dict(os.environ, HOME=work), timeout=100, check=True)
        return
    if opts.match or opts.recovery:
        with server(opts.server, opts.field, opts.players) as args:
            match(opts, *args)
        return
    if opts.native:
        with server(opts.server, opts.field, 3) as (port, _, work):
            run = subprocess.run([opts.build.resolve() / "native_probe", str(port), opts.field],
                                 cwd=work, env=dict(os.environ, HOME=work), capture_output=True,
                                 text=True, timeout=100)
            print(run.stdout, run.stderr)
            run.check_returncode()
            if opts.gpu:
                check_trt(run.stdout)
        return
    for field, players, interval in (("large", 3, 2), ("large", 5, 3),
                                     ("middle", 3, 1), ("middle", 5, 2), ("large", 3, 0)):
        with server(opts.server, field, players, interval) as (port, _, work):
            clients = []
            teams = opts.teams and interval
            try:
                for team in (("Blue", "Red") if teams else ("Probe",)):
                    for number in range(1, (players if teams else 1)+1):
                        cmd = [opts.build.resolve() / "probe", str(port), field, str(players),
                               team, str(number)]
                        clients.append(subprocess.Popen(cmd, cwd=work, stdout=subprocess.PIPE,
                                                        stderr=subprocess.STDOUT, text=True))
                left = 0
                for process in clients:
                    output, _ = process.communicate(timeout=90)
                    print(field, players, interval, output.strip(), flush=True)
                    if interval:
                        if process.returncode:
                            raise RuntimeError("protocol probe failed")
                        left += " left " in output
                        if abs(int(output.split("rgbd=")[1]) - 100 / interval) > 5:
                            raise RuntimeError("unexpected RGB-D frame count")
                    elif not process.returncode or "no camera for 2 simulation seconds" not in output:
                        raise RuntimeError("missing RGB-D did not time out")
                if teams and left != players:
                    raise RuntimeError("unexpected home/away allocation")
            finally:
                for process in clients:
                    if process.poll() is None:
                        process.kill()
                    process.wait()


if __name__ == "__main__":
    main()
