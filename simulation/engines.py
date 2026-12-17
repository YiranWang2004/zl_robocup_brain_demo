"""Prepare local TensorRT plans once and check them before starting a team."""
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
import tempfile


MODELS = Path(__file__).resolve().parent / "model"
NAMES = ("det_261130_v8sp2", "seg_261112")
FLAGS = ["--fp16", "--builderOptimizationLevel=1", "--memPoolSize=workspace:1024", "--skipInference"]
PREPARE = "bash simulation/scripts/prepare_sim_gpu.sh"


def digest(path):
    h = sha256()
    with path.open("rb") as stream:
        while data := stream.read(1024 * 1024):
            h.update(data)
    return h.hexdigest()


def target(build):
    # Also rejects a CPU or legacy ONNX CUDA binary in the GPU directory.
    result = subprocess.run([build / "z01_player", "--trt-info"], capture_output=True, text=True)
    if result.returncode or " TensorRT " not in result.stdout:
        raise RuntimeError(f"TensorRT player unavailable. {result.stderr.strip()}")
    return result.stdout.strip()


def engines(build, trtexec=None):
    gpu = target(build)
    folder = build / "engines"
    if trtexec:
        folder.mkdir(parents=True, exist_ok=True)
        print(gpu, flush=True)
    for name in NAMES:
        source = MODELS / (name + ".onnx")
        plan = folder / (name + ".engine")
        meta = folder / (name + ".json")
        if not source.is_file() or source.stat().st_size < 1024:
            raise RuntimeError(f"missing {source}, run bash simulation/scripts/setup_sim.sh")
        expected = {"target": gpu, "onnx": digest(source), "flags": FLAGS}
        if plan.is_file() and meta.is_file():
            try:
                saved = json.loads(meta.read_bytes())
            except ValueError:
                saved = None
            if saved == dict(expected, engine=digest(plan)):
                if trtexec:
                    print(f"Reusing {plan}", flush=True)
                continue
        if not trtexec:
            raise RuntimeError(f"missing, stale or damaged TensorRT engine: {plan}")
        print(f"Building {plan.name}", flush=True)
        log = folder / (name + ".log")
        with tempfile.TemporaryDirectory(dir=folder) as work:
            output = Path(work) / plan.name
            with log.open("wb") as stream:
                job = subprocess.run([trtexec, f"--onnx={source}", f"--saveEngine={output}", *FLAGS],
                                     stdout=stream, stderr=subprocess.STDOUT)
            if job.returncode or not output.is_file() or output.stat().st_size < 1024:
                raise RuntimeError(f"trtexec failed, see {log}")
            stamp = Path(work) / meta.name
            stamp.write_text(json.dumps(dict(expected, engine=digest(output)), indent=2) + "\n")
            output.replace(plan)
            stamp.replace(meta)


if __name__ == "__main__":
    try:
        engines(Path(sys.argv[1]), Path(sys.argv[2]))
    except (RuntimeError, OSError) as error:
        sys.exit(str(error))
