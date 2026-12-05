#!/bin/bash
# NX 侧位姿上报器启停脚本（需 ROS 2 + rclpy，域 100，环境须与 brain 一致）。
#
# 用法:
#   ./start_pose_reporter.sh [run|fg|stop|status] [pose_reporter.py 参数...]
#     run     后台启动（默认）：setsid + 日志轮转（logs/referee_ui/）+ PID 文件
#     fg      前台启动（Ctrl+C 退出，便于看位姿回调 Hz）
#     stop    停止（SIGINT → 兜底 SIGKILL）
#     status  查看运行状态 + 日志尾部
#
# 必填参数:
#   --target <裁判机IP>   或 --target broadcast / 255.255.255.255
#   --player-id <N>       与 brain 的 game.player_id 一致
#
# 透传示例:
#   ./start_pose_reporter.sh run --target 192.168.0.50 --player-id 2 --robot-name robot_02
#   ./start_pose_reporter.sh fg  --target 192.168.0.50 --player-id 1 --print-every 5
#
# 关键环境（与 brain 不一致会静默收不到位姿）:
#   ROS_SETUP        默认 /opt/ros/humble/setup.bash
#   POSE_REPORTER_ENV  可选，启动前先 source 的环境文件（内含 ROS_DOMAIN_ID /
#                      RMW_IMPLEMENTATION / CYCLONEDDS_URI，建议直接复用 brain 的）
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
UI_ROOT="$SCRIPT_DIR"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
ENTRY="$SCRIPT_DIR/pose_reporter.py"

# 日志目录默认使用 <repo>/logs/referee_ui；REFEREE_UI_LOG_DIR 可覆盖。
if [ -d "$REPO_ROOT/scripts/joint_test" ]; then
  DEFAULT_LOG_DIR="$REPO_ROOT/logs/referee_ui"
else
  DEFAULT_LOG_DIR="$UI_ROOT/logs"
fi
LOG_DIR="${REFEREE_UI_LOG_DIR:-$DEFAULT_LOG_DIR}"

ROTATOR=""
for cand in "$UI_ROOT/scripts/log_rotate.py" "$REPO_ROOT/scripts/log_rotate.py" \
            "$REPO_ROOT/brain_zl_bridge/scripts/log_rotate.py"; do
  if [ -f "$cand" ]; then ROTATOR="$cand"; break; fi
done

MODE="${1:-run}"
case "$MODE" in
  run|fg|stop|status) shift ;;
  *) MODE=run ;;
esac

# 从透传参数里取 --player-id，仅用于区分日志/PID（多个上报器同机时）。
PLAYER=""
PREV=""
for a in "$@"; do
  case "$PREV" in --player-id) PLAYER="$a" ;; esac
  case "$a" in --player-id=*) PLAYER="${a#*=}" ;; esac
  PREV="$a"
done
SUFFIX="${PLAYER:+_p$PLAYER}"
LOG="$LOG_DIR/pose_reporter${SUFFIX}.log"
PID_FILE="$LOG_DIR/pose_reporter${SUFFIX}.pid"

load_env() {
  if [ -n "$POSE_REPORTER_ENV" ]; then
    if [ -f "$POSE_REPORTER_ENV" ]; then
      # shellcheck disable=SC1090
      . "$POSE_REPORTER_ENV"
    else
      echo "[错误] POSE_REPORTER_ENV 指向的文件不存在: $POSE_REPORTER_ENV" >&2
      exit 1
    fi
  fi
  local setup="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
  if [ -f "$setup" ]; then
    # shellcheck disable=SC1090
    . "$setup"
  fi
}

is_running() {  # 输出 "pid cmd"；未运行时退出码非 0
  local out=""
  if [ -n "$PLAYER" ]; then
    out="$(pgrep -a -f '[p]ose_reporter\.py' | grep -F -- "--player-id $PLAYER" | head -1 || true)"
  fi
  if [ -z "$out" ]; then
    out="$(pgrep -a -f '[p]ose_reporter\.py' | head -1 || true)"
  fi
  [ -n "$out" ] || return 1
  printf '%s\n' "$out"
}

show_env() {
  echo "环境: ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-(未设)} " \
       "RMW=${RMW_IMPLEMENTATION:-(默认)} " \
       "CYCLONEDDS_URI=${CYCLONEDDS_URI:-（未设）}"
}

case "$MODE" in
  stop)
    if [ -f "$PID_FILE" ]; then
      PID="$(cat "$PID_FILE")"
      kill -INT "$PID" 2>/dev/null || true
      sleep 1
      kill -9 "$PID" 2>/dev/null || true
      rm -f "$PID_FILE"
    else
      # 无 PID 文件时兜底清理（会停掉本机全部上报器实例）
      pkill -INT -f '[p]ose_reporter\.py' 2>/dev/null || true
      sleep 1
      pkill -9 -f '[p]ose_reporter\.py' 2>/dev/null || true
    fi
    echo "位姿上报器已停止"
    ;;
  status)
    RUNNING="$(is_running || true)"
    if [ -n "$RUNNING" ]; then
      echo "运行中: $RUNNING"
      tail -n 6 "$LOG" 2>/dev/null || true
    else
      echo "未运行"
    fi
    ;;
  fg)
    load_env
    show_env
    exec python3 "$ENTRY" "$@"
    ;;
  run)
    if is_running >/dev/null 2>&1; then
      echo "已在运行（先 stop，或用 status 查看）: $(is_running)"
      exit 0
    fi
    load_env
    show_env
    mkdir -p "$LOG_DIR"
    if [ -f "$ROTATOR" ]; then
      # 长驻日志统一经 log_rotate.py 按大小轮转（rotator 会转发 SIGINT/SIGTERM）。
      setsid nohup python3 "$ROTATOR" --log "$LOG" --max 4M --keep 2 -- \
        python3 "$ENTRY" "$@" >/dev/null 2>&1 &
    else
      setsid nohup python3 "$ENTRY" "$@" >"$LOG" 2>&1 &
    fi
    echo $! > "$PID_FILE"
    sleep 2
    echo "位姿上报器已启动（PID $(cat "$PID_FILE")），日志: $LOG"
    tail -n 6 "$LOG" 2>/dev/null || true
    ;;
esac
