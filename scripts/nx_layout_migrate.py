#!/usr/bin/env python3
"""NX旧布局迁移：检查运行节点、整体移走旧工程，不删除历史数据。"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import sys
import tempfile


def active_nodes(proc_root=Path('/proc')):
    """只识别足球执行程序/启动器，不把查看日志的终端当成运行节点。"""
    result = []
    executables = {'brain_node', 'vision_node', 'game_controller_node', 'pose_reporter.py'}
    launch_packages = {'brain', 'vision', 'game_controller'}
    for process in proc_root.iterdir():
        if not process.name.isdigit() or int(process.name) == os.getpid():
            continue
        try:
            args = [x.decode(errors='replace') for x in (process / 'cmdline').read_bytes().split(b'\0') if x]
        except FileNotFoundError:
            continue
        except PermissionError:
            if process.stat().st_uid == os.getuid():
                raise RuntimeError('无法检查本用户进程：' + process.name)
            continue
        if not args:
            continue
        # 只看可执行程序或解释器后的脚本，不匹配任意shell字符串中的关键词。
        names = [Path(a).name for a in args[:2]]
        executable = any(n in executables for n in names)
        launch = any(Path(arg).name == 'ros2' and args[i+1:i+2] == ['launch']
                     and len(args) > i+2 and args[i+2] in launch_packages
                     for i, arg in enumerate(args[:2]))
        if executable or launch:
            result.append(f'{process.name}:{" ".join(names)}')
    return result


def inspect(root, proc_root=Path('/proc')):
    if root.name != 'robotcup_combine' or root.is_symlink():
        raise RuntimeError('部署目录名称不符或为符号链接，拒绝迁移：' + str(root))
    if not (root / 'robocup_demo/src').is_dir():
        return False
    if (root / 'robocup_demo').is_symlink() or (root / 'robocup_demo/src').is_symlink():
        raise RuntimeError('旧源码目录为符号链接，请先核实实际位置')
    running = active_nodes(proc_root)
    if running:
        raise RuntimeError('足球节点仍在运行，请先停止足球流程再重试；未移动旧工程：' + ', '.join(running))
    return True


def migrate(root, proc_root=Path('/proc')):
    if not inspect(root, proc_root):
        print('[INFO] 目标已是新布局或空目录，无需迁移', flush=True)
        return None
    # 在同一父目录重命名，不复制大文件，不受机器人离线日期影响。
    backup = Path(tempfile.mkdtemp(prefix='robotcup_combine_before_flat.', dir=root.parent))
    saved = backup / root.name
    try:
        root.rename(saved)
    except BaseException:
        backup.rmdir()
        raise
    try:
        root.mkdir()
        receipt = {'previous_project': str(saved), 'layout': 'root-src-install',
                   'status': '旧工程已备份，新工程待同步与编译'}
        (root / '.deploy_legacy_backup.json').write_text(json.dumps(receipt, ensure_ascii=False, indent=2)+'\n')
    except BaseException:
        # 仅清理由本函数新建的空目录/凭据，不触碰第三方新写入的文件。
        if root.is_dir():
            (root / '.deploy_legacy_backup.json').unlink(missing_ok=True)
            if not any(root.iterdir()):
                root.rmdir()
        if not root.exists():
            saved.rename(root)
            backup.rmdir()
        else:
            print('[ERR ] 新目录已有其他内容，旧工程保留于：' + str(saved), file=sys.stderr)
        raise
    print('[ OK ] 旧工程已从部署路径移走，备份：' + str(saved), flush=True)
    print('[INFO] 新代码将在原路径编译；旧build/install/logs仅保留在备份中', flush=True)
    return saved


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--check', action='store_true', help='只检查，不写任何文件')
    a = p.parse_args()
    root = Path.home() / 'robotcup_combine'
    if a.check:
        if inspect(root):
            print('[ OK ] 旧布局可迁移，未修改文件')
        return
    lock = Path.home() / '.cache/robotcup_deploy/build.lock'
    lock.parent.mkdir(parents=True, exist_ok=True)
    with lock.open('a') as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('NX仍有编译任务运行，未移动旧工程') from None
        migrate(root)


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print('[ERR ] '+str(exc), file=sys.stderr)
        sys.exit(1)
