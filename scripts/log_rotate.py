#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""长驻进程日志按大小轮转 / ROS 运行日志限容工具（joint_test 工具链）。

启动器模式（替代 `cmd > log 2>&1 &` 的裸重定向）:
    python3 log_rotate.py --log logs/foo.log --max 16M --keep 2 -- cmd arg...
  说明：
    - 以子进程方式运行 cmd，合并 stdout/stderr 后写入 --log；
    - 超过 --max 时轮转：foo.log → foo.log.1 → … → foo.log.<keep>（最旧删除），
      磁盘占用上限约 (keep+1)×max；
    - 收到 SIGTERM/SIGINT/SIGHUP 时转发给子进程，待其退出后以相同退出码结束；
    - 无外部依赖（仅标准库），可安全用于 nohup/setsid 后台启动。

清理模式（限制 ~/.ros/log 等 ROS 日志目录总量）:
    python3 log_rotate.py --prune <dir> [--max-bytes 300M] [--max-age-hours 48]
                          [--keep-dirs 8] [--min-keep 3]
  规则：
    - 目录顶层 *.log 文件按 mtime 新→旧排序：最新 --min-keep 个必留；
      其余在“超期（> --max-age-hours）或 累计超预算（> --max-bytes）”时删除；
      最近 10 分钟内仍在写入的文件绝不删除（保护运行中的进程）；
    - ROS 运行目录（形如 2026-09-18-xx-xx-xx-主机-pid）保留最新 --keep-dirs 个；
    - 所有删除逐项容错（权限不足仅告警），正常退出码 0（不影响调用方脚本）。
"""

import os
import re
import shutil
import signal
import subprocess
import sys
import time

SIZE_RE = re.compile(r"^(\d+)([KMG]?)$", re.IGNORECASE)
RUN_DIR_RE = re.compile(r"^\d{4}-\d{2}-\d{2}-")
BACKUP_RE = re.compile(r"\.log\.\d+$")  # 本工具轮转产生的 *.log.N 备份
LIVE_GUARD_SEC = 600  # 10 分钟内仍在写入的文件不删（保护运行中的进程）


def parse_size(text: str) -> int:
    m = SIZE_RE.match(text.strip())
    if not m:
        raise ValueError(f"无法解析大小: {text}")
    mult = {"": 1, "K": 1024, "M": 1024 ** 2, "G": 1024 ** 3}[m.group(2).upper()]
    return int(m.group(1)) * mult


def parse_args(argv):
    """手工解析：`--` 之后为被启动命令。未知选项忽略，保证前向兼容。"""
    if "--" in argv:
        idx = argv.index("--")
        opt, cmd = argv[:idx], argv[idx + 1:]
    else:
        opt, cmd = argv, []
    opts, i = {}, 0
    keys = ("--log", "--max", "--keep", "--prune",
            "--max-bytes", "--max-age-hours", "--keep-dirs", "--min-keep")
    while i < len(opt):
        if opt[i] in keys and i + 1 < len(opt):
            opts[opt[i][2:]] = opt[i + 1]
            i += 2
        else:
            i += 1
    return opts, cmd


def run_logged(log_path: str, max_bytes: int, keep: int, cmd) -> int:
    log_path = os.path.abspath(log_path)
    os.makedirs(os.path.dirname(log_path), exist_ok=True)

    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)

    def forward(signum, _frame):
        try:
            proc.send_signal(signum)
        except (ProcessLookupError, PermissionError):
            pass

    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, forward)

    fh = open(log_path, "ab", buffering=0)
    written = os.path.getsize(log_path)

    def rotate():
        nonlocal fh, written
        fh.close()
        oldest = f"{log_path}.{keep}"
        if os.path.exists(oldest):
            os.remove(oldest)
        for i in range(keep - 1, 0, -1):
            src = f"{log_path}.{i}"
            if os.path.exists(src):
                os.replace(src, f"{log_path}.{i + 1}")
        os.replace(log_path, f"{log_path}.1")
        fh = open(log_path, "ab", buffering=0)
        written = 0

    fd = proc.stdout.fileno()
    while True:
        try:
            chunk = os.read(fd, 65536)
        except OSError:
            break
        if not chunk:
            break
        fh.write(chunk)
        written += len(chunk)
        if written >= max_bytes:
            rotate()

    fh.flush()
    fh.close()
    rc = proc.wait()
    return rc if rc >= 0 else 128 - rc  # 负数（信号）转 128+sig 约定


def prune(dir_path: str, max_bytes: int, max_age_h: float,
          keep_dirs: int, min_keep: int) -> int:
    if not os.path.isdir(dir_path):
        print(f"[log_rotate] 目录不存在，跳过清理: {dir_path}")
        return 0
    now = time.time()
    files, run_dirs = [], []
    with os.scandir(dir_path) as it:
        for e in it:
            try:
                if e.is_file(follow_symlinks=False) and (e.name.endswith(".log")
                                                         or BACKUP_RE.search(e.name)):
                    st = e.stat()
                    files.append((st.st_mtime, st.st_size, e.path))
                elif e.is_dir(follow_symlinks=False) and RUN_DIR_RE.match(e.name):
                    run_dirs.append((e.stat().st_mtime, e.path))
            except OSError:
                continue

    files.sort(key=lambda x: x[0], reverse=True)  # 新 → 旧
    removed_files, freed, used = 0, 0, 0
    for i, (mtime, size, path) in enumerate(files):
        age_h = (now - mtime) / 3600.0
        if i < min_keep or age_h < LIVE_GUARD_SEC / 3600.0:
            used += size
            continue
        if age_h <= max_age_h and used + size <= max_bytes:
            used += size
            continue
        try:
            os.remove(path)
            removed_files += 1
            freed += size
        except OSError as ex:
            print(f"[log_rotate] 删除失败: {path}: {ex}", file=sys.stderr)

    removed_dirs = 0
    run_dirs.sort(key=lambda x: x[0], reverse=True)
    for i, (mtime, path) in enumerate(run_dirs):
        if i < keep_dirs or now - mtime < LIVE_GUARD_SEC:
            continue
        try:
            shutil.rmtree(path)
            removed_dirs += 1
        except OSError as ex:
            print(f"[log_rotate] 删除失败: {path}: {ex}", file=sys.stderr)

    print(f"[log_rotate] 清理 {dir_path}: 删除日志文件 {removed_files} 个（保留 {len(files) - removed_files} 个）、"
          f"运行目录 {removed_dirs} 个，释放约 {freed / 1048576:.0f} MB，剩余日志文件合计 {used / 1048576:.0f} MB")
    return 0


def main() -> int:
    opts, cmd = parse_args(sys.argv[1:])
    if "prune" in opts:
        return prune(opts["prune"],
                     parse_size(opts.get("max-bytes", "300M")),
                     float(opts.get("max-age-hours", "48")),
                     int(opts.get("keep-dirs", "8")),
                     int(opts.get("min-keep", "3")))
    if not cmd:
        print(__doc__)
        return 2
    log = opts.get("log", "log_rotate.out.log")
    return run_logged(log, parse_size(opts.get("max", "16M")),
                      int(opts.get("keep", "2")), cmd)


if __name__ == "__main__":
    sys.exit(main())
