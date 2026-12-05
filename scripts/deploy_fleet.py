#!/usr/bin/env python3
"""多台 NX 部署调度器：读取名单、限制并发、汇总进度，复用单机部署脚本。"""
import argparse
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_COMPLETED
from datetime import datetime
import getpass
import ipaddress
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DEPLOY_SCRIPT = HERE / 'deploy_new_nx.sh'
DEFAULT_ROSTER = HERE / 'robots.json'


def ipv4(value):
    try:
        addr = ipaddress.IPv4Address(value)
    except (ValueError, TypeError):
        raise ValueError(f'无效 NX IPv4 地址：{value}') from None
    if addr.is_loopback or addr.is_multicast or addr.is_unspecified or str(addr) == '255.255.255.255':
        raise ValueError(f'不可使用的 NX 地址：{value}')
    return str(addr)


def read_roster(path):
    data = json.loads(path.read_text(encoding='utf-8'))
    rows = data.get('robots') if isinstance(data, dict) else None
    if not isinstance(rows, list):
        raise ValueError('名单需要 robots 数组，与 fleet/robots.json 格式一致')
    roster, ips = {}, set()
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError('每个机器人需要 id 和 ip 字段')
        rid = str(row.get('id', ''))
        if not re.fullmatch(r'[1-9][0-9]{0,3}', rid):
            raise ValueError(f'无效机器人编号：{rid}')
        ip = ipv4(row.get('ip'))
        if rid in roster or ip in ips:
            raise ValueError(f'名单中编号或 IP 重复：{rid} / {ip}')
        roster[rid] = ip
        ips.add(ip)
    return roster


def resolve_targets(values, roster):
    """机号只查配置文件；显式 IP 可用于尚未加入名单的机器。"""
    tokens = [x for value in values for x in re.split(r'[,，\s]+', value.strip()) if x]
    if not tokens:
        raise ValueError('没有选择机器人')
    result, seen = [], set()
    by_ip = {ip: rid for rid, ip in roster.items()}
    for token in tokens:
        if token in roster:
            rid, ip = token, roster[token]
        elif '.' in token:
            ip = ipv4(token)
            rid = by_ip.get(ip, ip)
        else:
            raise ValueError(f'{token} 号不在名单中，请编辑 robots.json 或直接提供 NX IP')
        if ip in seen:
            raise ValueError(f'目标重复：{rid} / {ip}（机号和 IP 不能重复选择同一台）')
        seen.add(ip)
        result.append(dict(id=rid, ip=ip))
    return result


def retry_targets(path, roster):
    data = json.loads(path.read_text(encoding='utf-8'))
    failed = [row for row in data['results'] if row.get('returncode') != 0]
    if not failed:
        return []
    # IP 可能变化：机号仍在名单中时，以当前名单为准；显式 IP 目标沿用记录。
    return resolve_targets([str(row['id']) if str(row['id']) in roster
                            else row['ip'] for row in failed], roster)


def parser():
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    select = p.add_mutually_exclusive_group()
    select.add_argument('--targets', nargs='+', help='机号或 IP，支持空格或逗号分隔')
    select.add_argument('--all', action='store_true', help='选择配置名单中的全部机器人')
    select.add_argument('--retry-failed', type=Path, metavar='SUMMARY_JSON', help='重试上次失败目标；机号按最新名单解析')
    p.add_argument('--multi', action='store_true', help='进入交互选择菜单')
    p.add_argument('--list', action='store_true', help='仅显示名单，不连接机器人')
    p.add_argument('--robots-file', type=Path, default=DEFAULT_ROSTER, help='复用控制台的 robots.json')
    p.add_argument('-j', '--jobs', type=int, default=3, help='同时部署台数，默认 3，范围 1～16')
    p.add_argument('--plan', action='store_true', help='只显示所选目标和命令，不连接机器人')
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--dry-run', action='store_true', help='连接 NX，只做预检和差异预演')
    mode.add_argument('--check-deps', action='store_true', help='连接 NX，仅检查系统及依赖')
    mode.add_argument('--sync-only', action='store_true', help='只同步和验收，不编译')
    mode.add_argument('--build', action='store_true', help='同步后编译（多机默认启用）')
    for name, help_text in [('clean', '清除远端独有文件'), ('clean-vision', '清理 vision 构建目录'),
                            ('full', '清理同步并强制完整重建'), ('fix', '兼容旧参数，不修改DNS、路由或时钟'),
                            ('install-deps', '允许安装 NX 缺失依赖'), ('install-ros', '允许安装 NX ROS Humble')]:
        p.add_argument('--' + name, action='store_true', help=help_text)
    p.add_argument('-y', '--yes', action='store_true', help='确认所选目标的清理/安装/修复操作')
    p.add_argument('--ask-pass', action='store_true', help='隐藏输入 NX 登录/sudo 密码，仅传给本次子进程')
    p.add_argument('--timeout', type=int, default=3600, help='每台本机部署任务超时秒数，默认 3600')
    p.add_argument('--log-dir', type=Path, help='日志父目录，默认仓库 logs/deploy_fleet')
    return p


def deployment_flags(args):
    readonly = args.dry_run or args.check_deps
    if readonly and (args.fix or args.install_deps or args.install_ros):
        raise ValueError('只读检查不能与 --fix / --install-deps / --install-ros 同用')
    if args.full and (readonly or args.sync_only):
        raise ValueError('--full 不能与只读检查或 --sync-only 同用')
    if args.clean_vision and (readonly or args.sync_only):
        raise ValueError('--clean-vision 需要编译模式')
    flags = []
    if args.dry_run:
        flags.append('--dry-run')
    elif args.check_deps:
        flags.append('--check-deps')
    elif not args.sync_only:
        flags.append('--build')
    for name in ('clean', 'clean_vision', 'full', 'fix', 'install_deps', 'install_ros'):
        if getattr(args, name):
            flags.append('--' + name.replace('_', '-'))
    return flags


def child_command(row, flags, script=DEPLOY_SCRIPT):
    # 明确提供 IP，避免单机脚本内旧机号映射覆盖用户更新的名单。
    return ['bash', str(script), '--target', row['id'], '--ip', row['ip'], *flags, '--yes']


def atomic_json(path, value):
    tmp = path.with_suffix('.tmp')
    with tmp.open('w', encoding='utf-8') as f:
        json.dump(value, f, ensure_ascii=False, indent=2)
        f.write('\n')
        f.flush()
        os.fsync(f.fileno())
    tmp.replace(path)


class Deployment:
    def __init__(self, rows, flags, logdir, jobs, timeout, env=None, script=DEPLOY_SCRIPT):
        self.rows, self.flags, self.logdir = rows, flags, logdir
        self.jobs, self.timeout = jobs, timeout
        self.env = dict(os.environ if env is None else env)
        self.script = script
        self.cancel = threading.Event()
        self.lock = threading.Lock()
        self.results = [dict(row, status='等待', returncode=None, pid=None, duration_sec=0,
                             detail='', log=str(logdir / f"{row['id']}_{row['ip']}.log")) for row in rows]

    def report(self, row, message):
        with self.lock:
            print(f"[{row['id']} | {row['ip']}] {message}", flush=True)

    def save(self):
        with self.lock:
            atomic_json(self.logdir / 'summary.json', dict(repository=str(ROOT),
                        flags=self.flags, jobs=self.jobs, results=self.results))

    @staticmethod
    def terminate(proc):
        """只终止本次本机进程组，不远程杀死主控或足球进程。"""
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
        except ProcessLookupError:
            pass

    def work(self, result):
        if self.cancel.is_set():
            result.update(status='未执行', returncode=130, detail='已取消')
            return
        started = time.monotonic()
        proc = None
        thread = None
        failure_hint = ''
        try:
            with Path(result['log']).open('w', encoding='utf-8', buffering=1) as log:
                proc = subprocess.Popen(child_command(result, self.flags, self.script),
                                        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, encoding='utf-8',
                                        errors='replace', env=self.env, start_new_session=True)
                result.update(status='启动部署', pid=proc.pid)
                self.save()
                self.report(result, f'开始，PID={proc.pid}')

                def consume():
                    nonlocal failure_hint
                    for line in proc.stdout:
                        # 防止子进程错误地将环境密码回显到本机日志。
                        secret = self.env.get('NX_PASS')
                        if secret:
                            line = line.replace(secret, '***')
                        log.write(line)
                        s = line.strip()
                        if 'Step ' in s and s.startswith('[INFO]'):
                            result['status'] = s.removeprefix('[INFO] ').strip()
                            self.report(result, result['status'])
                        elif s.startswith(('[ERR', '[WARN]')):
                            self.report(result, s)
                            if s.startswith('[ERR'):
                                failure_hint = s
                    proc.stdout.close()

                thread = threading.Thread(target=consume, daemon=True)
                thread.start()
                code = None
                while proc.poll() is None:
                    if self.cancel.wait(0.2):
                        code = 130
                        break
                    if time.monotonic() - started > self.timeout:
                        code = 124
                        break
                if code is not None:
                    self.terminate(proc)
                else:
                    code = proc.returncode
                thread.join(timeout=5)
                result['returncode'] = code
                if code == 0:
                    label = '预演通过' if '--dry-run' in self.flags else '依赖检查完成' if '--check-deps' in self.flags else '部署验收通过'
                    result.update(status=label, detail='')
                elif code in (124, 130):
                    result.update(status='超时' if code == 124 else '中断',
                                  detail='远端后台编译可能仍在运行，重试前检查远端日志/进程')
                else:
                    result.update(status='失败', detail=failure_hint or '查看该台完整日志')
        except Exception as exc:
            if proc is not None and proc.poll() is None:
                self.terminate(proc)
            result.update(status='失败', returncode=1, detail=str(exc))
        finally:
            result['duration_sec'] = round(time.monotonic() - started, 1)
            self.report(result, f"{result['status']}，退出码={result['returncode']}，耗时={result['duration_sec']}s {result['detail']}")
            self.save()

    def run(self):
        self.save()
        with ThreadPoolExecutor(max_workers=self.jobs) as pool:
            pending = {pool.submit(self.work, row) for row in self.results}
            heartbeat = time.monotonic()
            while pending:
                done, pending = wait(pending, timeout=0.5, return_when=FIRST_COMPLETED)
                for future in done:
                    future.result()
                if pending and time.monotonic() - heartbeat >= 20:
                    with self.lock:
                        print('进度：' + ' | '.join(f"{r['id']}:{r['status']}" for r in self.results), flush=True)
                    heartbeat = time.monotonic()
        self.save()
        return 130 if self.cancel.is_set() else int(any(r['returncode'] != 0 for r in self.results))


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    try:
        if not 1 <= args.jobs <= 16 or args.timeout < 1:
            raise ValueError('--jobs 应为 1～16，--timeout 应大于 0')
        flags = deployment_flags(args)
        roster_path = args.robots_file.expanduser()
        if roster_path.exists():
            roster = read_roster(roster_path)
        elif roster_path == DEFAULT_ROSTER:
            roster = {}
        else:
            raise ValueError(f'名单文件不存在：{roster_path}')
        if args.list:
            for rid, ip in roster.items():
                print(f'{rid:>4}号  {ip}')
            return 0
        if args.retry_failed:
            rows = retry_targets(args.retry_failed, roster)
            if not rows:
                print('上次没有失败目标，无需重试')
                return 0
        elif args.all:
            rows = resolve_targets(list(roster), roster)
        elif args.targets:
            rows = resolve_targets(args.targets, roster)
        else:
            if not sys.stdin.isatty():
                raise ValueError('非交互运行请指定 --targets 或 --all')
            print('可部署机器人（编号 → NX IP）；可直接输入NX IP，或用 --robots-file 指定独立Fleet名单：')
            for rid, ip in roster.items():
                print(f'  {rid:>4} → {ip}')
            choice = input('输入机号/IP，用空格或逗号分隔；all=全部，回车取消：').strip()
            if not choice:
                print('已取消')
                return 0
            rows = resolve_targets(list(roster) if choice.lower() == 'all' else [choice], roster)
        print('部署目标：' + '，'.join(f"{r['id']} ({r['ip']})" for r in rows))
        print(f'并发：{min(args.jobs, len(rows))} 台；参数：' + (' '.join(flags) or '仅同步和验收'))
        if args.plan:
            import shlex
            for row in rows:
                print(shlex.join(child_command(row, flags)))
            print('仅显示计划，未连接机器人')
            return 0
        needs_confirm = any(getattr(args, n) for n in ('full', 'clean', 'clean_vision', 'fix', 'install_deps', 'install_ros'))
        if needs_confirm and not args.dry_run and not args.yes:
            if not sys.stdin.isatty():
                raise ValueError('清理/安装/修复需要确认，请核对计划后添加 --yes')
            if input('以上目标将执行指定的清理/安装/修复，继续？[y/N] ').lower() != 'y':
                print('已取消')
                return 0
        import shutil
        missing = [tool for tool in ('bash', 'ssh', 'sshpass', 'rsync', 'flock') if not shutil.which(tool)]
        if missing:
            raise ValueError('本机缺少命令：' + ', '.join(missing))
        env = dict(os.environ)
        if args.ask_pass:
            env['NX_PASS'] = getpass.getpass('NX 登录/sudo 密码（仅本次使用）：')
            if not env['NX_PASS']:
                raise ValueError('密码为空，已取消；使用原单机脚本默认密码时无需 --ask-pass')
        logbase = (args.log_dir or ROOT / 'logs/deploy_fleet').expanduser()
        logdir = logbase / (datetime.now().strftime('%Y%m%d_%H%M%S_%f') + f'_{os.getpid()}')
        logdir.mkdir(parents=True, mode=0o700)
        print(f'完整日志和汇总：{logdir}', flush=True)
        deploy = Deployment(rows, flags, logdir, args.jobs, args.timeout, env)
        previous = {}

        def stop(signum, frame):
            if not deploy.cancel.is_set():
                print('\n正在中断本机部署任务；不会停止远端足球/主控进程。', flush=True)
                deploy.cancel.set()

        for sig in (signal.SIGINT, signal.SIGTERM):
            previous[sig] = signal.signal(sig, stop)
        try:
            code = deploy.run()
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)
        print('\n部署结果：')
        for row in deploy.results:
            print(f"  {row['id']:>4} {row['ip']:15} {row['status']} (rc={row['returncode']})")
            if row['returncode'] != 0:
                print('       日志：' + row['log'])
        print(f"汇总：{logdir / 'summary.json'}")
        print('部署只更新 NX；新程序需在下次足球流程启动时加载。')
        return code
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f'[错误] {exc}', file=sys.stderr)
        return 2
    except (KeyboardInterrupt, EOFError):
        print('\n已取消', file=sys.stderr)
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
