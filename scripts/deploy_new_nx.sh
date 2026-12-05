#!/bin/bash
# zl_robocup_brain_demo NX 部署：根目录工作区、TensorRT 编译、内容指纹验收。
# 用法（在源码根目录执行）：
#   bash scripts/deploy_new_nx.sh --target 192.168.0.124 --dry-run
#   bash scripts/deploy_new_nx.sh --target 192.168.0.124 --build
#   bash scripts/deploy_new_nx.sh --targets 192.168.0.124,192.168.0.126 --jobs 2 --ask-pass
#   bash scripts/deploy_new_nx.sh --multi --robots-file /绝对路径/zl_fleet/robots.json
# 参数：
#   --target <机号|IPv4>    单机；机号配合 --ip 指定地址，避免过期内置映射
#   --ip <IPv4>            显式指定 NX 地址
#   --dry-run              只做系统检查与差异预演，不写远端
#   --check-deps           只检查系统与依赖
#   --build                同步后按内容复用或重编；多机默认启用
#   --full                 清理同步并完整重建（包含冻结接口）
#   --clean                对 src/scripts/third_party 使用 --delete
#   --clean-vision         清理 vision 构建产物，须配合 --build
#   --fix                  兼容旧参数，不再自动修改 DNS、路由或时钟
#   --install-deps         在线安装缺失系统/ROS依赖（离线机先安装环境包）
#   --install-ros          在线安装 ROS Humble 底座
#   -y|--yes               确认清理/安装操作
#   -h|--help              帮助；多机详细参数加 --multi --help
# 环境变量：NX_USER（默认 zl）、NX_PASS、BUILD_TIMEOUT（默认900秒）、
# DEPLOY_EXTRA_EXCLUDES（额外rsync排除项）。默认远端 ~/robotcup_combine。
# 只部署 NX，不启动足球、不重启主控。请先停止目标机足球流程。
# 旧 robocup_demo 布局在预检通过后自动移入备份，再部署新工程；须先停止足球。
# 退出码：0通过；1部署失败；2参数错误；3验收失败。

set -uo pipefail

# ── 基础配置 ─────────────────────────────────────────────
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

# 多机入口只负责调度，每台仍执行本脚本的完整单机部署流程。
for _arg in "$@"; do
  case "$_arg" in
    --multi|--targets|--targets=*|--all|--list|--retry-failed|--retry-failed=*)
      exec python3 "$SCRIPT_DIR/deploy_fleet.py" "$@" ;;
  esac
done
unset _arg

NX_USER="${NX_USER:-zl}"
NX_PASS="${NX_PASS:-admin}"
printf -v NX_PASS_QUOTED '%q' "$NX_PASS"
REMOTE_DIR="~/robotcup_combine"
BUILD_TIMEOUT="${BUILD_TIMEOUT:-900}"

TARGET=""
NX_IP=""
DO_DRYRUN=false
ONLY_DEPS=false
DO_CLEAN=false
DO_CLEAN_VISION=false
DO_BUILD=false
FORCE_FULL=false
DO_FIX=false
DO_INSTALL_DEPS=false
DO_INSTALL_ROS=false
ASSUME_YES=false

STAGE_NAME=""
STAGE_STARTED=""
DEPLOY_STARTED="$(python3 -c 'import time; print(time.monotonic())')"
monotonic_now() { python3 -c 'import time; print(time.monotonic())'; }
finish_stage() {
  if [ -n "$STAGE_STARTED" ]; then
    python3 - "$STAGE_NAME" "$STAGE_STARTED" <<'PYTIME'
import sys, time
print(f'[TIMING] stage={sys.argv[1]} elapsed_sec={time.monotonic()-float(sys.argv[2]):.3f}', flush=True)
PYTIME
  fi
}
info() {
  if [[ "$*" =~ ^Step[[:space:]]([0-9]+)/7 ]]; then
    local next_stage="${BASH_REMATCH[1]}"
    finish_stage
    STAGE_NAME="$next_stage"
    STAGE_STARTED="$(monotonic_now)"
  fi
  echo "[INFO] $*"
}
ok()   { echo "[ OK ] $*"; }
warn() { echo "[WARN] $*"; }
err()  { echo "[ERR ] $*" >&2; }

usage() { sed -n '2,/^set -uo/p' "$0" | sed 's/^# \?//' | sed '/^$/d'; }

# 单机机号必须显式传入IP；多机调度器从用户指定名单解析。
robot_nx_ip() { echo ""; }

# ── 参数解析 ─────────────────────────────────────────────
while [ $# -gt 0 ]; do
  case "$1" in
    -t|--target)   [ $# -ge 2 ] && [ -n "$2" ] || { err "--target 缺少值"; exit 2; }; TARGET="$2"; shift 2 ;;
    -i|--ip)       [ $# -ge 2 ] && [ -n "$2" ] || { err "--ip 缺少值"; exit 2; }; NX_IP="$2"; shift 2 ;;
    --dry-run)     DO_DRYRUN=true; shift ;;
    --check-deps)  ONLY_DEPS=true; shift ;;
    --clean)       DO_CLEAN=true; shift ;;
    --clean-vision) DO_CLEAN_VISION=true; shift ;;
    --fix)         DO_FIX=true; shift ;;
    --install-deps) DO_INSTALL_DEPS=true; shift ;;
    --install-ros) DO_INSTALL_ROS=true; shift ;;
    --build)       DO_BUILD=true; shift ;;
    --full)        FORCE_FULL=true; DO_CLEAN=true; DO_CLEAN_VISION=true; DO_BUILD=true; shift ;;
    -y|--yes)      ASSUME_YES=true; shift ;;
    -h|--help)     usage; exit 0 ;;
    *) err "未知参数: $1"; usage; exit 2 ;;
  esac
done

if [ "$DO_CLEAN_VISION" = true ] && [ "$DO_BUILD" = false ]; then
  err "--clean-vision 需要配合 --build"; exit 2
fi

if [ -z "$TARGET" ]; then
  err "缺少 --target（机号或 IP）"; usage; exit 2
fi

if [[ ! "$TARGET" =~ ^[0-9]+(\.[0-9]+){0,3}$ ]]; then
  err "--target 只能是机号或 IPv4 地址"; exit 2
fi
if { [ "$DO_DRYRUN" = true ] || [ "$ONLY_DEPS" = true ]; } && \
   { [ "$DO_FIX" = true ] || [ "$DO_INSTALL_DEPS" = true ] || [ "$DO_INSTALL_ROS" = true ]; }; then
  err "只读检查不能与 --fix / --install-deps / --install-ros 同用"; exit 2
fi

if [ -z "$NX_IP" ]; then
  NX_IP="$(robot_nx_ip "$TARGET")"
  if [ -z "$NX_IP" ]; then
    case "$TARGET" in
      *.*.*.*) NX_IP="$TARGET" ;;
      *) err "机号 $TARGET 请用 --ip 指定地址，或使用 --targets 配合 --robots-file"; exit 2 ;;
    esac
  fi
fi

if ! python3 - "$NX_IP" <<'PY'
import ipaddress, sys
try:
    ip = ipaddress.IPv4Address(sys.argv[1])
    assert not (ip.is_unspecified or ip.is_loopback or ip.is_multicast or str(ip) == '255.255.255.255')
except (ValueError, AssertionError):
    sys.exit(1)
PY
then
  err "无效 NX IPv4 地址：$NX_IP"; exit 2
fi

# 同一开发机的多终端、不同仓库均按目标 IP 互斥，防止同时覆盖同一 NX。
LOCK_ROOT="/tmp/robotcup-nx-deploy-$UID"
(umask 077; mkdir -p "$LOCK_ROOT") || exit 1
exec 9>"$LOCK_ROOT/$NX_IP.lock"
if ! flock -n 9; then
  err "$NX_IP 已有部署任务运行，请等待该任务结束"; exit 1
fi

if ! command -v sshpass >/dev/null 2>&1; then
  err "缺少 sshpass：sudo apt install sshpass"; exit 2
fi

# 每个部署任务使用独立socket，避免跨用户/目标复用；退出时只关闭本次连接。
SSH_CONTROL_DIR="$(mktemp -d /tmp/robotcup-nx-ssh.XXXXXX)" || exit 1
chmod 700 "$SSH_CONTROL_DIR"
cleanup_deploy() {
  local rc=$?
  finish_stage
  python3 - "$DEPLOY_STARTED" "$rc" <<'PYTIME'
import sys, time
print(f'[TIMING] deployment_total_sec={time.monotonic()-float(sys.argv[1]):.3f} exit_code={sys.argv[2]}', flush=True)
PYTIME
  ssh -o ControlPath="$SSH_CONTROL_DIR/control" -O exit "$NX_USER@$NX_IP" >/dev/null 2>&1 || true
  rm -rf "$SSH_CONTROL_DIR"
}
trap cleanup_deploy EXIT
SSH_OPTS=(-o ControlMaster=auto -o ControlPersist=60 -o ControlPath="$SSH_CONTROL_DIR/control" -o ServerAliveInterval=10 -o ServerAliveCountMax=3 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=8 -o LogLevel=ERROR)
export SSHPASS="$NX_PASS"
ssh_nx() { sshpass -e ssh "${SSH_OPTS[@]}" "$NX_USER@$NX_IP" "$@"; }
RSH_CMD="sshpass -e ssh ${SSH_OPTS[*]}"

# 推送排除项：构建产物、缓存、板端标定、现场配置回滚副本
RSYNC_EXCLUDES=(
  --exclude=build/ --exclude=install/ --exclude=log/ --exclude=logs/
  --exclude=.git/ --exclude=__pycache__/ --exclude='*.pyc' --exclude=nohup.out
  --exclude=config/data/
  --exclude='config/humanoid/hw_mix_canfd.yaml'
  --exclude='config/humanoid/hw_mix_canfd.robot*.yaml'
  --exclude='/brain/config/config_local.yaml.bak.*'
  --exclude='*.bak_vins'
  --exclude='.deploy_install_backups/'
  # Fleet 现场名单由控制台动态保存，不属于 NX 运行代码；三阶段一致排除。
  --exclude='/robots.json'
  # Windows 下载 PDF/压缩包时生成的元数据，末尾带 ":Zone.Identifier"，不该推到机器人
  --exclude='*:Zone.Identifier'
)

# 额外排除项（保护某台机器的现场实验目录/文件），例如：
#   DEPLOY_EXTRA_EXCLUDES="--exclude=autoodom/ --exclude=my_exp/"
if [ -n "${DEPLOY_EXTRA_EXCLUDES:-}" ]; then
  read -r -a _extra_ex <<< "$DEPLOY_EXTRA_EXCLUDES"
  RSYNC_EXCLUDES+=("${_extra_ex[@]}")
  info "额外排除: ${DEPLOY_EXTRA_EXCLUDES}"
  unset _extra_ex
fi
SUBTREES=(src scripts third_party)
ROOT_FILES=(build.sh build_no_cuda.sh robots.env)

echo "=================================================================="
echo " 新机 NX 部署  target=$TARGET  ip=$NX_IP  仓库=$REPO_ROOT"
echo " 模式: dry-run=$DO_DRYRUN  deps-only=$ONLY_DEPS  clean=$DO_CLEAN"
echo "       clean-vision=$DO_CLEAN_VISION  build=$DO_BUILD"
echo "       fix-env=$DO_FIX  install-deps=$DO_INSTALL_DEPS  install-ros=$DO_INSTALL_ROS"
echo "=================================================================="

# ── Step 1: 连通性与身份核验 ─────────────────────────────
echo
info "Step 1/7 连通性与身份核验"
if ! ssh_nx 'true' 2>/dev/null; then
  err "SSH 不可达：$NX_USER@$NX_IP（检查供电 / Wi-Fi 连接 / IP 是否漂移）"
  exit 1
fi
HOSTNAME_REMOTE="$(ssh_nx 'hostname' 2>/dev/null | tr -d '\r')"
if [ "$HOSTNAME_REMOTE" != "tegra-ubuntu" ]; then
  err "hostname=$HOSTNAME_REMOTE，不是 NX（应为 tegra-ubuntu）。疑似打错机器，中止。"
  exit 1
fi
ok "可达且身份正确（$HOSTNAME_REMOTE）"

# 上次客户端中断后，nohup 编译可能仍在继续；先检查，避免推送时覆盖其源码。
if [ "$DO_DRYRUN" = false ] && [ "$ONLY_DEPS" = false ]; then
  if ! ssh_nx 'if test -f "$HOME/.cache/robotcup_deploy/build.lock"; then flock -n "$HOME/.cache/robotcup_deploy/build.lock" true; fi' 2>/dev/null; then
    err "NX 可能仍有上次部署编译运行，或连接已中断；未继续同步，请先核实远端编译日志"
    exit 1
  fi
fi

HAS_REPO=false
ssh_nx "test -d $REMOTE_DIR" 2>/dev/null && HAS_REPO=true
if [ "$HAS_REPO" = true ]; then
  ok "目标已存在 $REMOTE_DIR（按增量同步处理）"
else
  warn "目标不存在 $REMOTE_DIR —— 全新机器，首次部署"
fi

LEGACY_LAYOUT=false
if ssh_nx "test -d $REMOTE_DIR/robocup_demo/src"; then
  LEGACY_LAYOUT=true
  info "检测到旧robocup_demo布局：预检通过后将整体移入 ~/robotcup_combine_before_flat.*/robotcup_combine，再同步新工程"
  if [ "$DO_DRYRUN" = false ] && [ "$ONLY_DEPS" = false ]; then
    [ "$DO_BUILD" = true ] || { err "旧布局迁移需要编译，请加 --build；多机入口默认编译"; exit 2; }
    if ! ssh_nx 'python3 - --check' < "$SCRIPT_DIR/nx_layout_migrate.py"; then
      err "旧布局迁移检查未通过，未移动旧工程"; exit 1
    fi
  fi
fi

# ── Step 2: 系统环境预检（DNS / 时钟 / ROS / 磁盘）────────
echo
info "Step 2/7 系统环境预检"
SYS_FAIL=0
DNS_BAD=false; CLOCK_BAD=false; ROS_MISSING=false

# 公网域名解析只提供信息，不是比赛局域网可用性的判据。
# 保留SSH失败与“远端明确返回no”的区分，不能把连接中断当成离线正常。
if ! DNS_OK="$(ssh_nx 'timeout 5 getent hosts pool.ntp.org >/dev/null 2>&1 && echo yes || echo no' 2>/dev/null | tr -d '\r')"; then
  err "读取NX网络状态失败（SSH连接异常）"; exit 1
fi
case "$DNS_OK" in
  yes) info "公网域名可解析（不代表APT软件源一定可访问）" ;;
  no)
    DNS_BAD=true
    info "公网DNS不可用：按正常比赛离线网络处理，不影响同步、本地依赖检查和编译"
    info "保持现有DNS、网关和路由配置"
    ;;
  *) err "NX网络状态返回不完整"; exit 1 ;;
esac

LOCAL_EPOCH="$(date -u +%s)"
REMOTE_EPOCH="$(ssh_nx 'date -u +%s' 2>/dev/null | tr -d '\r')"
if [[ "$REMOTE_EPOCH" =~ ^[0-9]+$ ]]; then
  SKEW=$(( REMOTE_EPOCH - LOCAL_EPOCH ))
  if [ "${SKEW#-}" -le 60 ]; then
    ok "时钟偏差 ${SKEW}s（正常）"
  else
    warn "时钟偏差 ${SKEW}s —— 会让产物时间戳判定失真，离线日期允许不同，编译验收使用内容指纹"
    ssh_nx 'command -v chronyc >/dev/null && { echo "  chrony sources:"; chronyc sources 2>/dev/null | tail -n +3 | head -4; }' 2>/dev/null
    warn "  NX 可以跟随 3588 的离线时钟；部署不修改时间源"
    SYS_FAIL=1; CLOCK_BAD=true
  fi
else
  warn "无法读取目标机时间"
  SYS_FAIL=1; CLOCK_BAD=true
fi

if ssh_nx 'test -f /opt/ros/humble/setup.bash' 2>/dev/null; then
  ok "ROS humble 已安装"
else
  err "缺少 /opt/ros/humble —— 目标机未装 ROS2 Humble，先装系统再部署"
  SYS_FAIL=1; ROS_MISSING=true
fi

DISK_FREE_GB="$(ssh_nx "df -BG --output=avail \$HOME | tail -1 | tr -dc '0-9'" 2>/dev/null | tr -d '\r')"
if [[ "$DISK_FREE_GB" =~ ^[0-9]+$ ]] && [ "$DISK_FREE_GB" -lt 20 ]; then
  warn "可用磁盘仅 ${DISK_FREE_GB}G（<20G），全量构建可能失败"
  SYS_FAIL=1
else
  ok "可用磁盘 ${DISK_FREE_GB:-?}G"
fi

if [ "$SYS_FAIL" = 1 ]; then
  warn "系统预检有告警项（时钟=$CLOCK_BAD 缺ROS=$ROS_MISSING；磁盘见上方提示）"
fi

# --fix保留解析兼容性，但公网不可达不能作为修改比赛网络的依据。
if [ "$DO_FIX" = true ]; then
  info "--fix 已不执行网络修复：比赛网络允许无公网/DNS，不修改DNS、路由或时钟"
fi

# 缺 ROS 底座是硬阻塞：编译必失败。默认中止；--install-ros 时自动装底座。
if [ "$ROS_MISSING" = true ]; then
  if [ "$DO_INSTALL_ROS" != true ]; then
    err "目标机无 ROS2 Humble，无法继续（编译必失败）。"
    err "  加 --install-ros 自动装；或先手工装好再重跑（命令见 --help / 本脚本 Step 2 提示）"
    exit 1
  fi

  echo
  info "--install-ros：将为目标机安装 ROS 2 Humble 底座"
  echo "    ① 导入 ROS key → /etc/apt/trusted.gpg.d/ros.gpg（USTC 镜像）"
  echo "    ② 写源 → /etc/apt/sources.list.d/ros-fish.list（jammy main, arm64）"
  echo "    ③ apt install ros-humble-ros-base ros-dev-tools ros-humble-rmw-cyclonedds-cpp"
  echo "    项目专有依赖包（behaviortree/backward/domain-bridge/realsense2/vision-msgs）由 --install-deps 负责"
  if [ "$DNS_BAD" = true ]; then
    warn "公网DNS不可用；--install-ros需要访问配置的软件源，比赛离线网络请先使用离线环境包"
  fi
  if [ "$ASSUME_YES" != true ]; then
    read -r -p "    执行？（下载约 600MB~1GB，需数分钟）[y/N] " a
    [[ "$a" =~ ^[Yy]$ ]] || { err "已取消"; exit 1; }
  fi

  # 优先用仓库内置 key：镜像的 /ros/ros.key 是 404、GitHub raw 国内常不可达，
  # 一旦 key 拉不到就会写出 0 字节文件 → apt 报 NO_PUBKEY → 整个 ROS 安装失败。
  # 仓库自带 scripts/board_configs/ros-archive-keyring.gpg 彻底不依赖外网。
  BUNDLED_KEY="$REPO_ROOT/scripts/board_configs/ros-archive-keyring.gpg"
  if [ -f "$BUNDLED_KEY" ]; then
    if base64 -w0 "$BUNDLED_KEY" | ssh_nx "base64 -d > /tmp/ros.gpg && test -s /tmp/ros.gpg"; then
      ok "已上传仓库内置 ROS key（$(stat -c %s "$BUNDLED_KEY") B）"
    else
      warn "内置 key 上传失败，将回退到镜像/keyserver"
    fi
  fi

  # 远端安装脚本：以 root 运行；全程 set +e + 逐步打印 rc，避免失败时静默
  ssh_nx "cat > /tmp/nx_install_ros.sh <<'EOS'
#!/bin/bash
LOG=/tmp/nx_install_ros.log
exec >>\"\$LOG\" 2>&1
echo \"=== \$(date -u +%FT%TZ) install ros2 humble ===\"
set +e
export DEBIAN_FRONTEND=noninteractive
export APT_LISTCHANGES_FRONTEND=none

CODENAME=\$(. /etc/os-release 2>/dev/null; echo \"\${UBUNTU_CODENAME:-}\")
ARCH=\$(dpkg --print-architecture)
echo \"[env] codename=\$CODENAME arch=\$ARCH\"
if [ \"\$CODENAME\" != \"jammy\" ]; then
  echo \"[ERR] 仅支持 Ubuntu 22.04(jammy)，当前=\$CODENAME\"; exit 10
fi

# ① 装 curl/gnupg 并导 key
apt-get update -o Acquire::ForceIPv4=true -qq < /dev/null
echo \"[rc] apt update=\$?\"
apt-get install -y -qq --no-install-recommends curl gnupg ca-certificates lsb-release \\
  -o Acquire::ForceIPv4=true -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold < /dev/null
echo \"[rc] install curl/gnupg=\$?\"

if [ ! -s /etc/apt/trusted.gpg.d/ros.gpg ]; then
  # ①首选：部署脚本预先上传的仓库内置 key
  if [ -s /tmp/ros.gpg ]; then
    cp /tmp/ros.gpg /etc/apt/trusted.gpg.d/ros.gpg
    echo '[ok] ROS key 来自仓库内置文件'
  else
    # ②次选：镜像站（2026-11-14 实测 /ros/ros.key 是 404，/rosdistro/ros.key 正确）
    for _u in https://mirrors.ustc.edu.cn/rosdistro/ros.key http://packages.ros.org/ros.key; do
      rm -f /etc/apt/trusted.gpg.d/ros.gpg
      curl -fsSL --max-time 30 "\$_u" 2>/dev/null \\
        | gpg --dearmor -o /etc/apt/trusted.gpg.d/ros.gpg 2>/dev/null
      if [ -s /etc/apt/trusted.gpg.d/ros.gpg ]; then
        echo "[ok] ROS key 已导入（来源 \$_u）"; break
      fi
      echo "[warn] key 源失败：\$_u"
    done
  fi
  # ③兜底：keyserver 直接导入到系统 trusted.gpg
  if [ ! -s /etc/apt/trusted.gpg.d/ros.gpg ]; then
    echo '[warn] 改用 keyserver 取 key'
    gpg --no-default-keyring --keyring /etc/apt/trusted.gpg \\
        --keyserver keyserver.ubuntu.com --recv-keys F42ED6FBAB17C654 2>/dev/null \\
      && echo '[ok] key 已由 keyserver 导入'
  fi
else
  echo '[skip] ros.gpg 已存在且非空'
fi
# 硬校验：空 key 会让后续 apt update 报 NO_PUBKEY 并使所有安装失败
if [ ! -s /etc/apt/trusted.gpg.d/ros.gpg ] \\
   && ! gpg --no-default-keyring --keyring /etc/apt/trusted.gpg --list-keys F42ED6FBAB17C654 >/dev/null 2>&1; then
  echo '[ERR] ROS 签名 key 导入失败，无法使用 ROS 源'; exit 12
fi

# ② 写源
echo \"deb [arch=\$ARCH] https://mirrors.ustc.edu.cn/ros2/ubuntu/ \$CODENAME main\" \\
  > /etc/apt/sources.list.d/ros-fish.list
cat /etc/apt/sources.list.d/ros-fish.list
apt-get update -o Acquire::ForceIPv4=true -qq < /dev/null
echo \"[rc] apt update(ros 源)=\$?\"

# ③ 装底座（ros-base 必须先成功，否则无 /opt/ros/humble）
apt-get install -y -o Acquire::ForceIPv4=true -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold ros-humble-ros-base < /dev/null
BASE_RC=\$?
echo \"[rc] ros-humble-ros-base=\$BASE_RC\"
apt-get install -y -o Acquire::ForceIPv4=true -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold ros-dev-tools < /dev/null
echo \"[rc] ros-dev-tools=\$?\"
apt-get install -y -o Acquire::ForceIPv4=true -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold ros-humble-rmw-cyclonedds-cpp < /dev/null
echo \"[rc] rmw-cyclonedds=\$?\"

if [ \"\$BASE_RC\" != 0 ] || [ ! -f /opt/ros/humble/setup.bash ]; then
  echo '[ERR] ros-humble-ros-base 安装失败，/opt/ros/humble 不存在'; exit 11
fi
echo '[ok] /opt/ros/humble 已就位'
EOS"
  ssh_nx "chmod +x /tmp/nx_install_ros.sh"
  # 不用 ssh 的退出码判成败：apt/dpkg 派生的子进程会持着会话 fd，脚本早就结束 stdin 但 ssh
  # 迟迟不返回（2026-11-14 在 65 号机挂住 18 分钟）。改为后台发 + 轮询远端事实，
  # 最后用“/opt/ros/humble 是否就位 + ros2 pkg 计数”做判据。
  sshpass -e ssh "${SSH_OPTS[@]}" "$NX_USER@$NX_IP" \
       "printf '%s\\n' $NX_PASS_QUOTED | sudo -S timeout 1800 bash /tmp/nx_install_ros.sh >/dev/null 2>&1" \
       < /dev/null >/dev/null 2>&1 &
  SSH_PID=$!
  _w=0
  while [ "$_w" -lt 1800 ]; do
    ssh_nx 'test -f /opt/ros/humble/setup.bash' 2>/dev/null && break
    kill -0 "$SSH_PID" 2>/dev/null || break
    sleep 15; _w=$((_w+15))
    printf '  ...安装 ROS 已等待 %ss\n' "$_w"
  done
  kill "$SSH_PID" 2>/dev/null || true; wait "$SSH_PID" 2>/dev/null || true
  info "安装脚本已结束（耗时 ${_w}s），关键日志："
  ssh_nx "grep -E '^\[(ok|rc|warn|ERR|env)\]' /tmp/nx_install_ros.log 2>/dev/null | tail -14 | sed 's/^/    /'"

  # 安装后复检
  if ! ssh_nx 'test -f /opt/ros/humble/setup.bash' 2>/dev/null; then
    err "安装后仍无 /opt/ros/humble/setup.bash，中止"
    exit 1
  fi
  ROS_PKG_N="$(ssh_nx 'set +u; source /opt/ros/humble/setup.bash; ros2 pkg list 2>/dev/null | wc -l' 2>/dev/null | tr -d '\r')"
  if [[ "$ROS_PKG_N" =~ ^[0-9]+$ ]] && [ "$ROS_PKG_N" -ge 50 ]; then
    ok "ROS 底座可用（ros2 pkg list 共 $ROS_PKG_N 个）"
  else
    warn "ROS 已装但 ros2 pkg list 仅 ${ROS_PKG_N:-?} 个包，可能不完整，建议手工复查"
  fi
  ROS_MISSING=false
fi

# ── 交互环境：保证新开终端能直接用 ros2 ──────────────────
# 出厂镜像的 ~/.bashrc 不 source ROS，用户进终端会得到 "ros2: command not found"，
# 连带使 check_robot_ready.sh 的所有 DDS 检查静默失败（误报成板端未起栈）。
# 2026-11-14 在 50/68 号机实测。
if [ "$ROS_MISSING" = false ] && [ "$DO_DRYRUN" = false ] && [ "$ONLY_DEPS" = false ]; then
  if ! ssh_nx 'python3 -' < "$SCRIPT_DIR/nx_shell_env.py"; then
    err "更新ROS shell环境失败"; exit 1
  fi
  # 两项自检共用一次连接；网络发现失败只告警，不能无限等待。
  SHELL_CHECK="$(ssh_nx "timeout 15 bash -lc 'command -v ros2 >/dev/null || exit 1; echo ROS_SHELL_OK; timeout 8 ros2 topic list --no-daemon 2>/dev/null'" 2>/dev/null)"
  if [[ "$SHELL_CHECK" == *ROS_SHELL_OK* ]]; then
    ok "自检通过：登录终端可找到ros2"
    TOPIC_N="$(printf '%s\n' "$SHELL_CHECK" | grep -c '^/' || true)"
    info "ROS话题检查：${TOPIC_N}个（最多等待8秒）"
  else
    warn "登录shell自检未通过或超时，请检查.profile/.bashrc"
  fi
fi

# ── Step 3: 依赖检查 ─────────────────────────────────────
echo
info "Step 3/7 依赖检查"
# ROS 包依赖（运行期必需，不只是编译依赖）：
#   rmw_cyclonedds_cpp 是项目所有脚本指定的 RMW（env_joint_d*.sh / nx_ctl.sh 都 export
#   RMW_IMPLEMENTATION=rmw_cyclonedds_cpp）。缺它时 ros2 直接报 "RMW implementation not
#   installed"，表现为 nx_ctl 的“域100 读不到 /robot/state”，极易误诊为板端未起栈。
#   2026-11-12 实测：60 号机镜像未自带，39/45 自带，故必须显式检查。
ROS_PKGS=(behaviortree_cpp backward_ros domain_bridge realsense2_camera vision_msgs rmw_cyclonedds_cpp)
MISS_ROS=()
DEB_PKGS=(libgoogle-glog-dev libgflags-dev libeigen3-dev libsuitesparse-dev liblapack-dev libopenblas-dev libpcl-dev)
MISS_DEB=()
# 一次SSH返回全部依赖状态，避免每个软件包建立新会话/重复加载shell。
if ! DEP_STATUS="$(ssh_nx 'python3 -' <<'PYDEPS'
from pathlib import Path
import subprocess
for name in ('behaviortree_cpp', 'backward_ros', 'domain_bridge', 'realsense2_camera', 'vision_msgs', 'rmw_cyclonedds_cpp'):
    print('ros', name, int((Path('/opt/ros/humble/share') / name).is_dir()))
for name in ('libgoogle-glog-dev', 'libgflags-dev', 'libeigen3-dev', 'libsuitesparse-dev', 'liblapack-dev', 'libopenblas-dev', 'libpcl-dev'):
    p = subprocess.run(['dpkg-query', '-W', '-f=${Status}', name], capture_output=True, text=True)
    print('deb', name, int(p.returncode == 0 and p.stdout.strip() == 'install ok installed'))
PYDEPS
)"; then
  err "依赖检查连接失败"; exit 1
fi
DEP_COUNT=0
while read -r kind package present; do
  [[ "$kind" == ros || "$kind" == deb ]] || continue
  DEP_COUNT=$((DEP_COUNT + 1))
  if [ "$present" = 1 ]; then
    printf '  [ OK ] %s\n' "$package"
  else
    printf '  [MISS] %s\n' "$package"
    if [ "$kind" = ros ]; then MISS_ROS+=("$package"); else MISS_DEB+=("$package"); fi
  fi
done <<< "$DEP_STATUS"
if [ "$DEP_COUNT" -ne 13 ]; then err "依赖检查结果不完整"; exit 1; fi

if [ ${#MISS_ROS[@]} -eq 0 ] && [ ${#MISS_DEB[@]} -eq 0 ]; then
  ok "依赖齐全"
else
  warn "缺 ${#MISS_ROS[@]} 个 ROS 包、${#MISS_DEB[@]} 个系统库"
  apt_list=()
  for p in "${MISS_ROS[@]}"; do apt_list+=("ros-humble-${p//_/-}"); done
  ALL_PKGS=("${apt_list[@]}" "${MISS_DEB[@]}")

  if [ "$DO_INSTALL_DEPS" = true ]; then
    echo
    info "--install-deps：将在目标机 apt 安装：${ALL_PKGS[*]}"
    if [ "$DNS_BAD" = true ]; then
      warn "公网DNS不可用；在线安装取决于软件源是否可达（内网源仍可能可用），完全离线请使用离线环境包"
    fi
    if [ "$ASSUME_YES" != true ]; then
      read -r -p "    执行？[y/N] " a
      [[ "$a" =~ ^[Yy]$ ]] || { err "已取消"; exit 1; }
    fi
    APT_LOG=/tmp/nx_apt_install.log
    # apt 需要 sudo；密码通过 sudo -S 传入。日志落远程 /tmp 便于失败后复查。
    # 必须带 DEBIAN_FRONTEND=noninteractive 且 stdin 断开：否则 dpkg 会停在
    # debconf 交互提示上，ssh 会话长期挂起（2026-11-14 在 50 号机实测卡 50 分钟）。
    sshpass -e ssh "${SSH_OPTS[@]}" "$NX_USER@$NX_IP" \
      "export DEBIAN_FRONTEND=noninteractive; \
         { printf '%s\\n' $NX_PASS_QUOTED | sudo -S -E timeout 1800 apt-get update -o Acquire::ForceIPv4=true; \
           printf '%s\\n' $NX_PASS_QUOTED | sudo -S -E timeout 1800 apt-get install -y -o Acquire::ForceIPv4=true -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold ${ALL_PKGS[*]}; } > $APT_LOG 2>&1; true" \
      < /dev/null >/dev/null 2>&1 &
    APT_PID=$!
    # 同样不依赖 ssh 退出码：轮询远端“apt 已启动且已退完”再继续，避免会话 fd 被派生进程占住
    _w=0; _seen=0
    while [ "$_w" -lt 1800 ]; do
      _n="$(ssh_nx 'pgrep -c apt-get 2>/dev/null || echo 0' 2>/dev/null | tr -d '\r')"
      [[ "$_n" =~ ^[0-9]+$ ]] && [ "$_n" -gt 0 ] && _seen=1
      if [ "$_seen" = 1 ] && [ "$_n" = 0 ]; then break; fi
      kill -0 "$APT_PID" 2>/dev/null || break
      sleep 10; _w=$((_w+10))
    done
    kill "$APT_PID" 2>/dev/null || true; wait "$APT_PID" 2>/dev/null || true
    rc=0
    if [ $rc -ne 0 ]; then
      err "apt 安装失败（rc=$rc），日志：ssh $NX_USER@$NX_IP 'tail -30 $APT_LOG'"
      ssh_nx "tail -15 $APT_LOG 2>/dev/null | sed 's/^/    /'"
      exit 1
    fi
    # 安装后重新核验
    STILL=()
    for p in "${MISS_ROS[@]}"; do
      ssh_nx "test -d /opt/ros/humble/share/$p" 2>/dev/null || STILL+=("ros:$p")
    done
    for p in "${MISS_DEB[@]}"; do
      ssh_nx "dpkg -s $p >/dev/null 2>&1" 2>/dev/null || STILL+=("deb:$p")
    done
    if [ ${#STILL[@]} -eq 0 ]; then
      ok "依赖已装齐"
    else
      err "安装后仍缺：${STILL[*]}（看 $APT_LOG）"
      exit 1
    fi
  else
    echo "  手动安装命令："
    echo "  ssh $NX_USER@$NX_IP 'sudo apt update && sudo apt install -y -o Acquire::ForceIPv4=true \\"
    echo "    ${ALL_PKGS[*]}'"
    if [ "$DO_BUILD" = true ]; then
      err "要编译（--build/--full）但依赖不全，已在推送前中止（避免白推 1GB 后才在编译阶段失败）"
      err "  比赛离线网络请先使用离线环境包补齐；软件源可达时可加 --install-deps"
      exit 1
    fi
    warn "仅推送不编译，故继续；日后要编译时必须先补齐上述依赖"
  fi
fi

if [ "$ONLY_DEPS" = true ]; then
  echo
  if [ ${#MISS_ROS[@]} -ne 0 ] || [ ${#MISS_DEB[@]} -ne 0 ] || [ "$SYS_FAIL" = 1 ]; then
    err "依赖或系统预检未通过（未改动目标机）"; exit 1
  fi
  info "仅依赖检查模式，退出（未改动目标机）"
  exit 0
fi

# ── Step 4: 差异预演 ────────────────────────────────────
echo
info "Step 4/7 差异预演（rsync -rlcn --itemize-changes）"
TOTAL_UP=0; TOTAL_DEL=0
PREVIEW=""
for d in "${SUBTREES[@]}"; do
  # 全新机：远端子树目录还不存在，rsync 干跑到不存在的目标会报错，
  # 此时按“全部新增”估算（用本地文件数），不视为失败。
  if [ "$LEGACY_LAYOUT" = true ] || ! ssh_nx "test -d $REMOTE_DIR/$d" 2>/dev/null; then
    n_local=$(find "$REPO_ROOT/$d" -type f -not -path '*/build/*' -not -path '*/install/*' \
              -not -path '*/log/*' -not -path '*/logs/*' -not -path '*/.git/*' \
              -not -name '*.pyc' 2>/dev/null | wc -l)
    printf '  %-16s 更新 %-4s 删除 %-4s（全新，首次全量）\n' "$d" "$n_local" "0"
    TOTAL_UP=$((TOTAL_UP + n_local))
    continue
  fi
  args=("${RSYNC_EXCLUDES[@]}")
  [ "$DO_CLEAN" = true ] && args+=(--delete)
  out="$(rsync -rlcn --itemize-changes "${args[@]}" -e "$RSH_CMD" \
        "$REPO_ROOT/$d/" "$NX_USER@$NX_IP:$REMOTE_DIR/$d/" 2>&1)"
  rc=$?
  if [ $rc -ne 0 ]; then
    err "$d 干跑失败 rc=$rc（连接或路径问题），中止"
    exit 1
  fi
  up=$(printf '%s\n' "$out" | grep -cE '^([<>]f|cL|[<>]L)' || true)
  del=$(printf '%s\n' "$out" | grep -c '^\*deleting' || true)
  printf '  %-16s 更新 %-4s 删除 %-4s\n' "$d" "$up" "$del"
  TOTAL_UP=$((TOTAL_UP + up)); TOTAL_DEL=$((TOTAL_DEL + del))
  PREVIEW+="$out"$'\n'
done
for f in "${ROOT_FILES[@]}"; do
  if [ "$LEGACY_LAYOUT" = false ] && ssh_nx "test -e $REMOTE_DIR/$f" 2>/dev/null; then
    out="$(rsync -rlcn --itemize-changes -e "$RSH_CMD" "$REPO_ROOT/$f" "$NX_USER@$NX_IP:$REMOTE_DIR/$f" 2>&1)"
    [ $? -eq 0 ] || { err "$f 差异预演失败"; exit 1; }
    count=$(printf '%s\n' "$out" | grep -cE '^([<>]f|cL|[<>]L)' || true)
  else
    count=1
  fi
  printf '  %-16s 更新 %-4s\n' "$f" "$count"
  TOTAL_UP=$((TOTAL_UP + count))
done
info "合计：更新 $TOTAL_UP 项，删除 $TOTAL_DEL 项"

if [ "$TOTAL_DEL" -gt 0 ]; then
  warn "将删除以下远端独有项（前 20 行），请确认都是改名残留/已废弃文件："
  printf '%s\n' "$PREVIEW" | grep '^\*deleting' | head -20 | sed 's/^/    /'
  if [ "$ASSUME_YES" != true ] && [ "$DO_DRYRUN" = false ]; then
    read -r -p "继续执行删除？[y/N] " a
    [[ "$a" =~ ^[Yy]$ ]] || { err "已取消"; exit 1; }
  fi
fi

if [ "$DO_DRYRUN" = true ]; then
  echo
  info "dry-run 结束（未写入、未编译）。去掉 --dry-run 即执行推送"
  exit 0
fi

if [ "$TOTAL_UP" -eq 0 ] && [ "$TOTAL_DEL" -eq 0 ]; then
  ok "代码层已与本地一致，无需推送"
fi

# ── Step 5: 推送 ────────────────────────────────────────
echo
info "Step 5/7 推送"
if [ "$LEGACY_LAYOUT" = true ]; then
  if ! ssh_nx 'python3 -' < "$SCRIPT_DIR/nx_layout_migrate.py"; then
    err "旧工程迁移失败，未开始上传新代码"; exit 1
  fi
  FORCE_FULL=true
  info "迁移完成，本次强制完整构建冻结接口和足球包"
fi

# 全新机：目标仓库根目录可能还不存在；不先建好，rsync 会报
#   mkdir ".../src" failed: No such file or directory (code 11)
ssh_nx "mkdir -p $REMOTE_DIR" || { err "无法创建 $REMOTE_DIR"; exit 1; }

# config_local.yaml 覆盖前备份（脑体解耦后各机应一致，但保留回滚副本）
ssh_nx "cd $REMOTE_DIR/src/brain/config 2>/dev/null && \
        cp -a config_local.yaml config_local.yaml.bak.\$(date +%Y%m%d_%H%M%S) 2>/dev/null; true" || true

for d in "${SUBTREES[@]}"; do
  args=("${RSYNC_EXCLUDES[@]}")
  [ "$DO_CLEAN" = true ] && args+=(--delete)
  if rsync -a -c "${args[@]}" -e "$RSH_CMD" "$REPO_ROOT/$d/" "$NX_USER@$NX_IP:$REMOTE_DIR/$d/"; then
    ok "$d 推送完成"
  else
    err "$d 推送失败"; exit 1
  fi
done
for f in "${ROOT_FILES[@]}"; do
  rsync -a -c -e "$RSH_CMD" "$REPO_ROOT/$f" "$NX_USER@$NX_IP:$REMOTE_DIR/$f" || { err "$f 推送失败"; exit 1; }
  ok "$f 推送完成"
done

# ── Step 6: 编译（可选）─────────────────────────────────
echo
if [ "$DO_BUILD" = true ]; then
  info "Step 6/7 编译（根目录 build.sh，实机 TensorRT 路线）"
  if [ "$DO_CLEAN_VISION" = true ]; then
    warn "清理 vision 构建产物（头文件目录/包名改名后必须清，否则增量编译会用到残留）"
    ssh_nx "cd $REMOTE_DIR && \
            du -sh build/vision install/vision 2>/dev/null | sed 's/^/    /'; \
            rm -rf build/vision install/vision && echo '    已删除 build/vision install/vision'"
  fi
  LOG="/tmp/deploy_nx_${TARGET}_$(date +%Y%m%d_%H%M%S)_$$.log"
  RC_FILE="$LOG.exit"
  PID_FILE="$LOG.pid"
  # 使用本次独立退出码文件判定结束，不把旧日志或部分包的完成行当成功。
  # 远端编译锁在 SSH 中断后仍随编译进程持有；不会停掉其他编译。
  BUILD_SCRIPT=$(cat <<'BASH'
rc_file=$1
build_mode=${2:-}
mkdir -p "$HOME/.cache/robotcup_deploy"
exec 8>"$HOME/.cache/robotcup_deploy/build.lock"
if ! flock -n 8; then
  echo '[ERR ] NX 已有部署编译运行，请等原任务结束'
  rc=75
else
  python3 scripts/build_receipt.py build ${build_mode:+"$build_mode"}
  rc=$?
fi
printf '%s\n' "$rc" > "$rc_file.tmp"
mv "$rc_file.tmp" "$rc_file"
exit "$rc"
BASH
)
  BUILD_MODE=""
  [ "$FORCE_FULL" = true ] && BUILD_MODE="--full"
  printf -v BUILD_COMMAND 'nohup bash -c %q _ %q %q > %q 2>&1 < /dev/null & echo $! > %q' \
    "$BUILD_SCRIPT" "$RC_FILE" "$BUILD_MODE" "$LOG" "$PID_FILE"
  if ! ssh_nx "cd $REMOTE_DIR && { $BUILD_COMMAND; }" >/dev/null 2>&1; then
    err "远端编译启动失败（日志 $LOG）"; exit 1
  fi
  info "远端编译日志：$LOG；PID 文件：$PID_FILE"
  waited=0
  WAIT_STARTED="$(monotonic_now)"
  BUILD_RC=""
  while [ "$waited" -lt "$BUILD_TIMEOUT" ]; do
    sleep 2
    BUILD_RC="$(ssh_nx "cat $RC_FILE 2>/dev/null" 2>/dev/null | tr -d '\r')"
    waited="$(python3 - "$WAIT_STARTED" <<'PYWAIT'
import sys,time
print(int(time.monotonic()-float(sys.argv[1])))
PYWAIT
)"
    if [[ "$BUILD_RC" =~ ^[0-9]+$ ]]; then break; fi
    printf '  ...已等待 %ss\n' "$waited"
  done
  if [[ "$BUILD_RC" =~ ^[0-9]+$ ]] && [ "$BUILD_RC" -ne 0 ]; then
    err "编译失败 rc=$BUILD_RC（日志 $LOG），失败摘要："
    ssh_nx "grep -E 'Failed   <<<|Aborted  <<<|package failed|error:|CMake Error' $LOG | head -12 | sed 's/^/    /'"
    ssh_nx "tail -12 $LOG | sed 's/^/    /'"
    exit 1
  fi
  if [ "$BUILD_RC" = 0 ]; then
    ssh_nx "grep -E 'Summary:|Finished <<<|\[BUILD\]|\[TIMING\]' $LOG | tail -12 | sed 's/^/    /'"
    ok "编译完成（日志 $LOG）"
  else
    err "编译未在 ${BUILD_TIMEOUT}s 内确认结束；远端可能仍在编译，重试前检查 $PID_FILE 和 $LOG"
    ssh_nx "tail -15 $LOG | sed 's/^/    /'"
    exit 1
  fi
else
  info "Step 6/7 跳过编译（未指定 --build / --full）"
fi

# ── Step 7: 验收 ────────────────────────────────────────
echo
info "Step 7/7 验收"
FAIL=0

# 7.1 三个子树零差异（rc 校验，不可达不能被当成零差异）
for d in "${SUBTREES[@]}"; do
  args=("${RSYNC_EXCLUDES[@]}" --delete)
  out="$(rsync -rlcn --itemize-changes "${args[@]}" -e "$RSH_CMD" \
        "$REPO_ROOT/$d/" "$NX_USER@$NX_IP:$REMOTE_DIR/$d/" 2>&1)"
  rc=$?
  if [ $rc -ne 0 ]; then
    printf '  %-16s ❌ 连接失败(rc=%s)\n' "$d" "$rc"; FAIL=1; continue
  fi
  n_upload=$(printf '%s\n' "$out" | grep -cE '^([<>]f|cL|[<>]L)' || true)
  n_extra=$(printf '%s\n' "$out" | grep -c '^\*deleting' || true)
  if [ "$n_upload" -gt 0 ]; then
    printf '  %-16s ❌ %s 项本地文件未同步，远端独有 %s 项\n' "$d" "$n_upload" "$n_extra"
    printf '%s\n' "$out" | grep -E '^([<>]f|cL|[<>]L)' | head -10 | sed 's/^/    /'
    FAIL=1
  elif [ "$n_extra" -gt 0 ] && [ "$DO_CLEAN" = true ]; then
    printf '  %-16s ⚠️ 清理模式下仍有 %s 项远端独有文件\n' "$d" "$n_extra"
    FAIL=1
  elif [ "$n_extra" -gt 0 ]; then
    printf '  %-16s ✅ 本地文件已同步；远端保留 %s 项独有内容\n' "$d" "$n_extra"
  else
    printf '  %-16s ✅ 零差异\n' "$d"
  fi
done
for f in "${ROOT_FILES[@]}"; do
  local_hash="$(sha256sum "$REPO_ROOT/$f" | cut -d ' ' -f1)"
  remote_hash="$(ssh_nx "sha256sum $REMOTE_DIR/$f" 2>/dev/null | cut -d ' ' -f1 | tr -d '\r')"
  if [ "$local_hash" = "$remote_hash" ]; then ok "$f SHA256一致"
  else err "$f 内容不一致或缺失"; FAIL=1; fi
done

# 7.2 包清单去品牌化（ros2 pkg list 可能为空=没 source，故同时看 install 目录）
#   同时校验 rmw_cyclonedds_cpp 的 .so 存在：只有 share 目录而没有库时 ros2 仍会报
#   "RMW implementation not installed"（apt 半装/被裁镜像）。
BOOSTER_PKGS="$(ssh_nx "ls $REMOTE_DIR/install 2>/dev/null | grep -i booster" 2>/dev/null | tr -d '\r')"
if [ -z "$BOOSTER_PKGS" ]; then printf '  %-16s ✅ 无 booster 包\n' "booster-pkg"
else printf '  %-16s ⚠️ 仍存在：%s\n' "booster-pkg" "$BOOSTER_PKGS"; FAIL=1; fi

RMW_LIB="$(ssh_nx 'test -e /opt/ros/humble/lib/librmw_cyclonedds_cpp.so && echo ok || echo missing' 2>/dev/null | tr -d '\r')"
if [ "$RMW_LIB" = ok ]; then printf '  %-16s ✅ librmw_cyclonedds_cpp.so\n' "rmw-cyclonedds"
else printf '  %-16s ❌ 缺 librmw_cyclonedds_cpp.so（ros2 全会报 RMW not installed）\n' "rmw-cyclonedds"; FAIL=1; fi

# 7.3 内容指纹、编译退出码及实际安装产物校验，不比较墙上时间。
ART_OUT="$(ssh_nx "cd $REMOTE_DIR && python3 scripts/build_receipt.py verify" 2>&1)"
ART_RC=$?
printf '%s\n' "$ART_OUT"
if [ "$ART_RC" -ne 0 ]; then
  err "编译记录或产物校验失败"; FAIL=1
fi

echo
if [ "$FAIL" -eq 0 ]; then
  ok "全部验收通过"
  echo
  echo "下一步（由用户执行）："
  echo "  ssh $NX_USER@$NX_IP"
  echo "  cd $REMOTE_DIR && bash scripts/joint_test/nx_ctl.sh stop && bash scripts/joint_test/nx_ctl.sh start"
  echo "  # 起栈后再跑一次运行期预检： bash scripts/joint_test/check_robot_ready.sh"
  exit 0
else
  err "验收存在未通过项，见上方输出"
  echo
  echo "常见处置："
  echo "  • 产物落后/缺失 → 补编： ssh $NX_USER@$NX_IP 'cd $REMOTE_DIR && python3 scripts/build_receipt.py build'"
  echo "  • 只改了部分包    → bash $0 --target $TARGET --build"
  echo "  • 结构/目录改名   → bash $0 --target $TARGET --full -y"
  exit 3
fi
