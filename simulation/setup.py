#!/usr/bin/env python3
"""Import the separately licensed local Z01 runtime and build the native client."""
import argparse
import hashlib
import json
import platform
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', type=Path, default=ROOT.parent/'Z01/local/zl_robot',
                        help='Extracted official v1.2.26 amd64 zl_robot directory')
    parser.add_argument('--server', type=Path, default=ROOT.parent/'dancer-rcssservermj')
    parser.add_argument('--python', default=sys.executable, help='Python 3.11+ for the private venv')
    args = parser.parse_args()
    if platform.machine() not in ('x86_64', 'AMD64'):
        raise RuntimeError('This runtime and bundled ONNX Runtime build require Linux x86_64')
    runtime = args.runtime.resolve()
    manifest = json.loads((ROOT/'simulation/config/runtime_manifest.json').read_text())
    # Verify all sources before replacing any previously imported files.
    for entry in manifest['files']:
        source = runtime/entry['source']
        if not source.is_file():
            raise RuntimeError(f'Missing official runtime asset: {source}')
        if hashlib.sha256(source.read_bytes()).hexdigest() != entry['sha256']:
            raise RuntimeError(f'Asset version differs from tested {manifest["runtime_version"]}: {source}')
    target = ROOT/'simulation/.local/motion'
    for entry in manifest['files']:
        dest = target/entry['destination']
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(runtime/entry['source'], dest)
    (target/'source.json').write_text(json.dumps({'runtime':str(runtime), **manifest}, indent=2)+'\n')
    print(f'Imported local runtime assets into {target}; license: {target / "LICENSE"}', flush=True)
    server = args.server.resolve()
    if not (server/'src/rcsssmj/resources/robots/Z01/robot.xml').is_file():
        raise RuntimeError(f'The server checkout must contain robots/Z01: {server}')
    venv = ROOT/'simulation/.local/venv'
    if not (venv/'bin/python').exists():
        subprocess.run([args.python, '-c', 'import sys; assert sys.version_info >= (3,11), "Python 3.11+ required"'], check=True)
        subprocess.run([args.python, '-m', 'venv', str(venv)], check=True)
    python = str(venv/'bin/python')
    subprocess.run([python, '-m', 'pip', 'install', '-r', str(server/'requirements.txt'),
                    'PyYAML==6.0.2', 'onnxruntime==1.23.2', 'scipy==1.16.3',
                    'opencv-python-headless==4.11.0.86'], check=True)
    subprocess.run(['cmake', '-S', str(ROOT/'simulation'), '-B', str(ROOT/'simulation/build')], check=True)
    subprocess.run(['cmake', '--build', str(ROOT/'simulation/build'), '-j', '4'], check=True)
    print('Ready. See simulation/README.md for the server and two team commands.')


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
