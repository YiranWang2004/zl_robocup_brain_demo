#!/usr/bin/env python3
"""Check the native server and two team commands through a shortened half."""

import argparse
import csv
import json
import math
import os
import signal
import socket
import struct
import subprocess
import time
from contextlib import ExitStack
from pathlib import Path
from tempfile import mkdtemp

ROOT = Path(__file__).resolve().parents[4]


def stop(process, sig):
    if process.poll() is None:
        process.send_signal(sig)
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()
        raise


def wait_for(condition, processes, logs, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for process in processes:
            if process.poll() is not None:
                raise RuntimeError(f"Process exited ({process.returncode}). See {logs}")
        result = condition()
        if result:
            return result
        time.sleep(0.5)
    raise TimeoutError(f"Timed out waiting for match progress. See {logs}")


def read_match(logs):
    data = {}
    for path in logs.glob("*/player-*.csv"):
        with path.open() as stream:
            data[f"{path.parent.name}_{path.stem.removeprefix('player-')}"] = [
                row for row in csv.DictReader(stream) if None not in row.values()
            ]
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--field", choices=["middle", "large"], required=True)
    parser.add_argument("--localization", choices=["truth", "measured"], required=True)
    parser.add_argument("--port", type=int, default=62400)
    args = parser.parse_args()

    log_root = ROOT / "simulation/logs"
    log_root.mkdir(parents=True, exist_ok=True)
    logs = Path(mkdtemp(prefix="match-smoke-", dir=log_root))
    print(f"Logs: {logs}", flush=True)
    # Check the ports before launching, so the test never joins an unrelated server.
    for port in (args.port, args.port + 1):
        with socket.socket() as probe:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            probe.bind(("127.0.0.1", port))

    with ExitStack() as stack:
        processes = []

        def launch(name, command, sig, env=None):
            output = stack.enter_context((logs / f"{name}.log").open("w"))
            process = subprocess.Popen(
                command, cwd=logs, env=env, stdout=output, stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            processes.append(process)
            stack.callback(stop, process, sig)
            return process

        server_src = ROOT.parent / "dancer-rcssservermj/src"
        rules, field = ("mf_26", "hsl_m_26") if args.field == "middle" else ("lf_26", "hsl_l_26")
        server = launch(
            "server",
            [
                str(ROOT / "simulation/.local/venv/bin/python"), "-m", "rcsssmj",
                "--sequential", "--sync", "--no-realtime", "--no-render",
                "--rules", rules, "--field", field, "--time", "535",
                "--aport", str(args.port), "--mport", str(args.port + 1),
            ],
            signal.SIGINT,
            dict(os.environ, PYTHONPATH=str(server_src)),
        )
        wait_for(
            lambda: "Listening for agent connections" in (logs / "server.log").read_text(),
            processes, logs, 30,
        )
        teams = {"Z01Blue": 29, "Z01Red": 39}
        for name, team_id in teams.items():
            launch(
                name,
                [
                    str(ROOT / "simulation/build/run_player"), "--team-mode", "--team", name,
                    "--team-id", str(team_id), "--port", str(args.port), "--field", args.field,
                    "--localization", args.localization, "--sim-speed", "3",
                    "--log-dir", str(logs / name),
                ],
                signal.SIGTERM,
            )
        expected = {f"{team}_{n}" for team in teams for n in range(1, 4)}

        def all_in_state(state):
            data = read_match(logs)
            if set(data) == expected and all(
                any(row["game_state"] == state for row in rows) for rows in data.values()
            ):
                return data
            return None

        wait_for(lambda: all_in_state("initial"), processes, logs, 40)
        command = b"(kickOff left)"
        # Existing referee command for the headless smoke test. In the viewer use K.
        with socket.create_connection(("127.0.0.1", args.port + 1), timeout=3) as monitor:
            monitor.sendall(struct.pack("!I", len(command)) + command)
            time.sleep(0.15)
        data = wait_for(lambda: all_in_state("finished"), processes, logs, 180)
        # Let the server exit while all agents can still answer its current sync frame.
        stop(server, signal.SIGINT)

    report = {"field": args.field, "localization": args.localization, "logs": str(logs), "robots": {}}
    errors = []
    for name, rows in sorted(data.items()):
        states = {row["game_state"] for row in rows}
        odom = {row["odom_status"] for row in rows}
        localized = any(row["localized"] == "1" for row in rows)
        if not {"initial", "ready", "set", "playing", "finished"} <= states:
            errors.append(f"{name}: missing referee states {states}")
        if not all(math.isfinite(float(row[key])) for row in rows for key in ("roll", "pitch", "field_x", "field_y")):
            errors.append(f"{name}: nonfinite pose")
        if ("TRUTH" if args.localization == "truth" else "OK") not in odom:
            errors.append(f"{name}: odometry never ready")
        if not localized:
            errors.append(f"{name}: never localized")
        report["robots"][name] = {
            "frames": len(rows), "states": sorted(states), "odom_status": sorted(odom),
            "ever_localized": localized, "models": sorted({row["model"] for row in rows}),
            "max_abs_joint_velocity_rad_s": max(abs(float(row["max_joint_velocity"])) for row in rows),
        }
    report["errors"] = errors
    (logs / "interface_report.json").write_text(json.dumps(report, indent=2) + "\n")
    if errors:
        raise AssertionError("; ".join(errors))
    print("Six players reached FINISHED. Each logged all five referee states.", flush=True)


if __name__ == "__main__":
    main()
