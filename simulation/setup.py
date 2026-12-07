#!/usr/bin/env python3
"""Install the official Z01 runtime and build the native simulation client."""
import argparse
import hashlib
import json
import platform
import shutil
import subprocess
import sys
import tarfile
from pathlib import Path
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]


def local_python(base_python: str) -> str:
    venv = ROOT/'simulation/.local/venv'
    python = str(venv/'bin/python')
    if not (venv/'bin/python').exists():
        subprocess.run([base_python, '-c', 'import sys; assert sys.version_info >= (3,11), "Python 3.11+ required"'], check=True)
        subprocess.run([base_python, '-m', 'venv', str(venv)], check=True)
    return python


def extract_runtime(runtime: Path, archive: dict, cache: Path) -> Path:
    if not runtime.is_file():
        raise RuntimeError(f'Missing runtime archive: {runtime}. Run git lfs pull or use --runtime.')
    digest = hashlib.sha256()
    with runtime.open('rb') as source:
        for block in iter(lambda: source.read(1024 * 1024), b''):
            digest.update(block)
    if digest.hexdigest() != archive['sha256']:
        raise RuntimeError(f'Runtime archive checksum mismatch: {runtime}. '
                           'Run git lfs pull if the checkout contains an LFS pointer.')

    extracted = cache/f"{archive['root']}-{archive['sha256'][:12]}"
    if extracted.is_dir():
        return extracted
    cache.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix='unpack-', dir=cache) as temporary:
        with tarfile.open(runtime, 'r|gz') as package:
            package.extractall(temporary, filter='data')
        package_root = Path(temporary)/archive['root']
        try:
            package_root.rename(extracted)
        except OSError:
            if not extracted.is_dir():
                raise
    return extracted


def import_runtime(runtime: Path, target: Path, manifest: dict) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    installed = runtime if runtime.is_dir() else extract_runtime(runtime, manifest['archive'], target.parent/'runtime')
    with TemporaryDirectory(prefix='runtime-', dir=target.parent) as temporary:
        staging = Path(temporary)
        for entry in manifest['files']:
            source = installed/entry['source']
            if not source.is_file():
                raise RuntimeError(f'Missing official runtime asset: {source}')
            if hashlib.sha256(source.read_bytes()).hexdigest() != entry['sha256']:
                raise RuntimeError(f'Asset version differs from tested {manifest["runtime_version"]}: {source}')
            staged = staging/entry['destination']
            staged.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, staged)
        metadata = {**manifest, 'runtime': str(installed), 'runtime_source': str(runtime)}
        (staging/'source.json').write_text(json.dumps(metadata, indent=2)+'\n')

        for entry in manifest['files']:
            relative = entry['destination']
            destination = target/relative
            destination.parent.mkdir(parents=True, exist_ok=True)
            (staging/relative).replace(destination)
        (staging/'source.json').replace(target/'source.json')
    print(f'Imported local runtime assets into {target}. License: {target / "LICENSE"}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', type=Path,
                        help='Official v1.2.26 amd64 zl_robot archive or extracted directory '
                             '(defaults to the archive in simulation/runtime)')
    parser.add_argument('--server', type=Path, default=ROOT.parent/'dancer-rcssservermj')
    parser.add_argument('--python', default=sys.executable, help='Python 3.11+ for the private venv')
    parser.add_argument('--vision-from', type=Path, metavar='REPO',
                        help='Import only the RGB-D ONNX models from dancer-robocupdemo-release')
    args = parser.parse_args()
    if args.vision_from:
        python = local_python(args.python)
        if subprocess.run([python, '-c', 'import onnx'], stderr=subprocess.DEVNULL).returncode:
            subprocess.run([python, '-m', 'pip', 'install', 'onnx==1.17.0'], check=True)
        subprocess.run([python, str(ROOT/'simulation/import_vision_models.py'),
                        str(args.vision_from.resolve())], check=True)
        return
    if platform.machine() not in ('x86_64', 'AMD64'):
        raise RuntimeError('This runtime and bundled ONNX Runtime build require Linux x86_64')
    manifest = json.loads((ROOT/'simulation/config/runtime_manifest.json').read_text())
    runtime = args.runtime or ROOT/'simulation/runtime'/manifest['archive']['filename']
    import_runtime(runtime.resolve(), ROOT/'simulation/.local/motion', manifest)
    server = args.server.resolve()
    if not (server/'src/rcsssmj/resources/robots/Z01/robot.xml').is_file():
        raise RuntimeError(f'The server checkout must contain robots/Z01: {server}')
    python = local_python(args.python)
    subprocess.run([python, '-m', 'pip', 'install', '-r', str(server/'requirements.txt'),
                    'PyYAML==6.0.2', 'onnxruntime==1.23.2', 'scipy==1.16.3',
                    'opencv-python-headless==4.11.0.86'], check=True)
    subprocess.run(['cmake', '-S', str(ROOT/'simulation'), '-B', str(ROOT/'simulation/build')], check=True)
    subprocess.run(['cmake', '--build', str(ROOT/'simulation/build'), '-j', '4'], check=True)
    print('Ready. See simulation/README.md for the server and two team commands.')


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, subprocess.CalledProcessError, tarfile.TarError) as error:
        sys.exit(str(error))
