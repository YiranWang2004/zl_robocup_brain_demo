#!/usr/bin/env python3
"""按内容复用构建；变化包冷构建，避免离线日期影响依赖判断。"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import time
import tempfile
import xml.etree.ElementTree as ET

RECORD = Path('.deploy_build_receipt.json')
SCHEMA = 2
BINS = {'brain': 'build/brain/brain_node',
        'vision': 'build/vision/src/vision_node',
        'game_controller': 'build/brain/game_controller_node'}
EXCLUDES = {'build', 'install', 'log', 'logs', '__pycache__', '.git'}


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def inputs():
    result = {}
    for root in (Path('src'), Path('scripts'), Path('third_party')):
        # 不遍历排除目录，避免先递归读取整棵build/install再过滤。
        for folder, dirs, files in os.walk(root):
            dirs[:] = sorted(d for d in dirs if d not in EXCLUDES)
            for name in sorted(files):
                p = Path(folder) / name
                # 部署自动备份不属于编译输入，避免每次备份触发重编译。
                if (name.endswith(('.pyc', '.bak_vins')) or
                        str(p).startswith('src/brain/config/config_local.yaml.bak.')):
                    continue
                if p.is_file():
                    result[str(p)] = digest(p)
    for name in ('build.sh', 'build_no_cuda.sh'):
        result[name] = digest(Path(name))
    if not result or not Path('src/brain').is_dir():
        raise RuntimeError('必须在 zl_robocup_brain_demo 工程根目录运行')
    return result


def context():
    """工具链和构建入口变化时不复用；不使用墙上日期作为验收条件。"""
    status = Path('/var/lib/dpkg/status')
    return {'machine': platform.machine(), 'python': sys.version,
            'dpkg_status': digest(status) if status.exists() else None,
            'builder': digest(Path(__file__)),
            'flags': ['-DNO_CUDA=OFF'],
            'env': {k: os.environ.get(k, '') for k in
                    ('CC', 'CXX', 'CFLAGS', 'CXXFLAGS', 'LDFLAGS',
                     'CMAKE_TOOLCHAIN_FILE', 'ZL_IFACE_USE_ZL_ROBOT')}}


def packages():
    result = {}
    for path in sorted(Path('src').rglob('package.xml')):
        doc = ET.parse(path).getroot()
        name = doc.findtext('name', '').strip()
        if not re.fullmatch(r'[a-z][a-z0-9_]*', name) or name in result:
            raise RuntimeError('非法或重复包名：' + name)
        deps = sorted({(e.text or '').strip() for e in doc
                       if e.tag == 'depend' or e.tag.endswith('_depend')})
        result[name] = {'root': str(path.parent), 'deps': deps}
    if 'brain' not in result:
        raise RuntimeError('缺少brain的package.xml')
    return result


def artifacts():
    result = {}
    for name, filename in BINS.items():
        for p in (Path(filename), Path('install') / ('brain' if name == 'game_controller' else name) / 'lib' / ('brain' if name == 'game_controller' else name) / Path(filename).name):
            if not p.is_file() or not os.access(p, os.X_OK):
                raise RuntimeError(f'产物缺失或不可执行：{p}')
            with p.open('rb') as f:
                if f.read(4) != b'\x7fELF':
                    raise RuntimeError(f'不是 ELF 产物：{p}')
            result[str(p)] = digest(p)
        if result[filename] != result[str(p)]:
            raise RuntimeError(f'{name} 构建与安装产物不一致')
    return result


def installed():
    """同时验证安装库、接口和资源，避免只校验三个可执行文件。"""
    result, cache = {}, {}
    for root in (Path('install'), Path('third_party/zl_interfaces/install')):
        if not root.is_dir():
            raise RuntimeError('缺少安装目录：' + str(root))
        for folder, dirs, files in os.walk(root):
            dirs[:] = sorted(d for d in dirs if d != '__pycache__')
            # 目录符号链接可能指向配置或头文件；内容由源码指纹覆盖。
            for name in list(dirs):
                p = Path(folder) / name
                if p.is_symlink():
                    if not p.exists():
                        raise RuntimeError('安装目录链接失效：' + str(p))
                    result[str(p)] = {'link': os.readlink(p)}
            for name in sorted(files):
                p = Path(folder) / name
                if p.suffix == '.pyc':
                    continue
                if not p.is_file():
                    raise RuntimeError('安装文件缺失：' + str(p))
                real = p.resolve()
                if real not in cache:
                    cache[real] = digest(p)
                result[str(p)] = {'sha256': cache[real], 'mode': p.stat().st_mode & 0o777,
                                  'link': os.readlink(p) if p.is_symlink() else None}
    return result


def load_record():
    try:
        record = json.loads(RECORD.read_text())
        if record.get('schema') == SCHEMA and record.get('exit_code') == 0:
            return record
    except (OSError, ValueError, AttributeError):
        pass
    return None


def verify():
    record = load_record()
    if record is None:
        raise RuntimeError('缺少当前格式的成功编译记录，请执行build')
    if record['inputs'] != inputs():
        raise RuntimeError('源码内容已变化，需要重新编译')
    if record['context'] != context():
        raise RuntimeError('工具链或构建选项已变化，需要重新编译')
    if record['artifacts'] != artifacts() or record['installed'] != installed():
        raise RuntimeError('产物或安装资源内容与成功编译记录不一致')
    print('源码指纹、编译退出码、构建和安装产物 SHA256 校验通过', flush=True)


def owner(filename, graph):
    candidates = [(len(v['root']), name) for name, v in graph.items()
                  if filename.startswith(v['root'] + '/')]
    return max(candidates)[1] if candidates else None


def plan(before, graph, ctx, record, force_full=False):
    all_names = sorted(graph)
    if force_full or record is None:
        return 'full', all_names, '显式全量或缺少有效构建记录'
    if record.get('context') != ctx or record.get('packages') != graph:
        return 'full', all_names, '工具链、构建入口或包依赖变化'
    try:
        if record.get('artifacts') != artifacts():
            return 'full', all_names, '可执行产物变化'
        # 源码链接的资源变化会同步反映到install中，下方按变化包重建。
        previous = record.get('inputs', {})
        changed = {f for f in before.keys() | previous.keys() if before.get(f) != previous.get(f)}
        if not changed:
            if record.get('installed') != installed():
                return 'full', all_names, '安装库或资源变化'
            return 'reuse', [], '源码、构建环境与安装产物一致'
        # 有源码变化时仍核查未变化包的安装文件；不能掩盖其他包损坏。
        old_install, new_install = record.get('installed', {}), installed()
        affected = {owner(f, graph) for f in changed}
        if None in affected:
            return 'full', all_names, '公共文件、构建脚本或冻结接口变化'
        for key in old_install.keys() | new_install.keys():
            if old_install.get(key) == new_install.get(key):
                continue
            allowed = any(key.startswith('install/' + n + '/') for n in affected)
            # --symlink-install链接到变化源码，允许重建对应包修复。
            if not allowed:
                return 'full', all_names, '其他包安装内容发生变化'
        while True:
            expanded = affected | {n for n, v in graph.items() if set(v['deps']) & affected}
            if expanded == affected:
                break
            affected = expanded
        return 'selective', sorted(affected), '源码变化及其下游依赖'
    except (OSError, RuntimeError, KeyError):
        return 'full', all_names, '构建或安装产物缺失，不能复用'


def remove_build(path):
    if path.is_symlink():
        raise RuntimeError('拒绝清理符号链接构建目录：' + str(path))
    if path.exists():
        shutil.rmtree(path)



def archive_install(mode, selected):
    """隔离旧安装树，避免库改名、源码删除留下失效链接；备份不作为回滚凭据。"""
    root = Path('install')
    if root.is_symlink():
        raise RuntimeError('install是符号链接，拒绝移动')
    paths = [root] if mode == 'full' else [root / n for n in selected]
    for path in paths:
        if path.is_symlink():
            raise RuntimeError('安装包目录是符号链接，拒绝移动：' + str(path))
    paths = [p for p in paths if p.exists()]
    if not paths:
        return
    parent = Path('.deploy_install_backups')
    if parent.is_symlink():
        raise RuntimeError('安装备份目录是符号链接，拒绝写入')
    parent.mkdir(exist_ok=True)
    backup = Path(tempfile.mkdtemp(prefix='install-', dir=parent))
    for path in paths:
        path.rename(backup / path.name)
    print('[BUILD] previous_install_backup=' + str(backup.resolve()), flush=True)


def build(force_full=False):
    started = time.monotonic()
    if os.environ.get('ZL_IFACE_USE_ZL_ROBOT') == '1':
        raise RuntimeError('部署凭据仅支持冻结接口构建，请取消ZL_IFACE_USE_ZL_ROBOT')
    before, graph, ctx = inputs(), packages(), context()
    record = load_record()
    mode, selected, reason = plan(before, graph, ctx, record, force_full)
    print(f'[BUILD] mode={mode} packages={",".join(selected) or "none"} reason={reason}', flush=True)
    if mode == 'reuse':
        print(f'[TIMING] build_total_sec={time.monotonic()-started:.3f} reused=true', flush=True)
        return 0
    RECORD.unlink(missing_ok=True)
    archive_install(mode, selected)
    if mode == 'full':
        remove_build(Path('build'))
        # 全量回退同时重建冻结接口，避免新msg源码配上旧install。
        for folder in ('build', 'install'):
            remove_build(Path('third_party/zl_interfaces') / folder)
    else:
        if Path('build').is_symlink():
            raise RuntimeError('build是符号链接，拒绝清理')
        for name in selected:
            remove_build(Path('build') / name)
    # 只规范本次会冷构建的源码时间；未选中的包不参与Make时间比较。
    now = time.time() - 2
    for filename in before:
        if mode == 'full' or owner(filename, graph) in selected:
            p = Path(filename)
            if not p.is_symlink():
                os.utime(p, (now, now))
    command = ['bash', './build.sh']
    if mode == 'selective':
        command += ['--packages-select', *selected]
    command += ['--cmake-args', '-DNO_CUDA=OFF']
    build_start = time.monotonic()
    rc = subprocess.run(command).returncode
    print(f'[TIMING] compile_sec={time.monotonic()-build_start:.3f} exit_code={rc}', flush=True)
    if rc:
        return rc
    if inputs() != before or context() != ctx:
        raise RuntimeError('编译期间源码或环境发生变化，拒绝记录成功')
    record = {'schema': SCHEMA, 'exit_code': 0, 'inputs': before, 'packages': graph,
              'context': ctx, 'artifacts': artifacts(), 'installed': installed(),
              'mode': mode, 'selected_packages': selected}
    temporary = RECORD.with_suffix('.tmp')
    temporary.write_text(json.dumps(record, indent=2) + '\n')
    temporary.replace(RECORD)
    print('源码指纹、编译退出码、构建和安装产物 SHA256 校验通过', flush=True)
    print(f'[TIMING] build_total_sec={time.monotonic()-started:.3f} reused=false', flush=True)
    return 0


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('action', choices=('build', 'verify'))
    ap.add_argument('--full', action='store_true', help='忽略缓存，完整重建接口和足球包')
    args = ap.parse_args()
    try:
        if args.action == 'build':
            sys.exit(build(force_full=args.full))
        verify()
    except Exception as exc:
        print(f'[ERR] {exc}', file=sys.stderr)
        sys.exit(1)
