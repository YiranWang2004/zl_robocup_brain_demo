#!/bin/bash
# NX 端全量预检：验证 Brain 程序运行所需的全部条件。
#
# 用法：
#   bash scripts/joint_test/check_robot_ready.sh
#   bash scripts/joint_test/check_robot_ready.sh --board-ip 192.168.12.100
#   bash scripts/joint_test/check_robot_ready.sh --board-ip 192.168.12.100 --referee-ip 192.168.12.50
#   bash scripts/joint_test/check_robot_ready.sh --timeout 12 --skip-camera
#
# 检查分 4 大类（A 本地环境 → B 板子侧 → C 相机 → D 网络），逐项 PASS/FAIL/WARN。
# 退出码：0 = 全部通过（WARN 不计失败）；1 = 有 FAIL。
#
# ── A. NX 本地环境 ──
#   A1  ROS 底座（/opt/ros/humble + RMW）
#   A2  工作区构建产物（robocup_demo / 冻结接口包 robot_interfaces）
#   A3  可执行文件（brain_node / bridge_node / vision_node）
#   A4  模型文件（检测 + 分割，.onnx 或 .engine）
#   A5  Vision 配置（vision.yaml 存在且 robot_name 为空）
#   A6  Launch real_robot 支持（brain + bridge launch 声明 real_robot 参数）
#   A7  DDS 环境（自动兜底 CYCLONEDDS_URI 为 NX 白名单 + ROS_DOMAIN_ID 正确）
#   A8  Brain 配置（config_local.yaml 存在）
#
# ── B. 板子侧（通过域 100 bridge 观测） ──
#   B1  DDS 连通（4 个关键话题在列）
#   B2  状态机（/robot/state 值合法）
#   B3  IMU（/robot/imu/nav_all 数据活跃）
#   B4  里程计（/robot/odometry/odom 有数据）
#   B5  关节频率（/robot/driver/joint_states ≥50Hz）
#   B6  Bridge 转发（/low_state 有数据）
#   B7  nav_mode（rl_manager 速度门控，必须 auto/follow）
#
# ── C. 相机（NX 本地，--skip-camera 跳过） ──
#   C1  相机图像话题有发布
#   C2  内参话题有发布
#
# ── D. 网络连通 ──
#   D1  板子 IP 可达（--board-ip 指定时检查）
#   D2  裁判机 IP 可达（--referee-ip 指定时检查）

set -o pipefail

# ── 参数解析 ──────────────────────────────────────────────
DOMAIN=100
TIMEOUT=8
BOARD_IP=""
REFEREE_IP=""
SKIP_CAMERA=false
COMBINE_ROOT=""

# 自动定位仓库根目录
_find_root() {
  local d
  d="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
  echo "$d"
}
COMBINE_ROOT="$(_find_root)"

while [ $# -gt 0 ]; do
  case "$1" in
    --domain)      DOMAIN="$2"; shift 2 ;;
    --timeout)     TIMEOUT="$2"; shift 2 ;;
    --board-ip)    BOARD_IP="$2"; shift 2 ;;
    --referee-ip)  REFEREE_IP="$2"; shift 2 ;;
    --skip-camera) SKIP_CAMERA=true; shift ;;
    --help|-h)
      sed -n '2,/^$/s/^# \?//p' "$0"; exit 0 ;;
    *) echo "[ERR] 未知参数: $1" >&2; exit 2 ;;
  esac
done

# ROS 底座：必须先 source，否则 ros2 命令根本不在 PATH 上，
# 所有 DDS 检查会全部 FAIL，而且提示会被说成“板子没起栈”（假阴性）。
# 2026-11-14 实测：未 source 时 B1~B7 全 FAIL，实际板端与白名单链路都正常。
if [ -f /opt/ros/humble/setup.bash ]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi

export ROS_DOMAIN_ID=$DOMAIN
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# DDS 网卡白名单：与 nx_ctl.sh 保持一致。
# 不设 CYCLONEDDS_URI 时 CycloneDDS 按默认规则选网卡（常落在默认路由的 wl 口），
# 而板端 bridge 绑的是有线 10.1.2.3，结果就是“板子明明在跑、域 100 一个话题都看不到”，
# 并被误报成 B 类全 FAIL（2026-11-14 在 50/68 号机实测）。
# 优先用显式导出值；未导出时自动采用仓库自带的 NX 白名单。
DDS_NOTE=""
if [ -z "${CYCLONEDDS_URI:-}" ]; then
  for _wl in "$COMBINE_ROOT/scripts/board_configs/cyclonedds_bridge_whitelist_nx.xml" \
             "$COMBINE_ROOT/zl_robot/config/cyclonedds_bridge_whitelist_nx.xml"; do
    if [ -f "$_wl" ]; then
      export CYCLONEDDS_URI="file://$_wl"
      DDS_NOTE="（未显式导出，已自动采用 NX 白名单）"
      break
    fi
  done
  unset _wl
fi

# ── 工具函数 ──────────────────────────────────────────────
PASS=0; FAIL=0; WARN=0

ok()   { echo "  [PASS] $1"; ((PASS++)); }
fail() { echo "  [FAIL] $1"; ((FAIL++)); }
warn() { echo "  [WARN] $1"; ((WARN++)); }
skip() { echo "  [SKIP] $1"; }
info() { echo "        $1"; }

has_publisher() {
  local topic="$1"
  local info
  info=$(timeout "$TIMEOUT" ros2 topic info "$topic" --no-daemon -v 2>/dev/null) || return 1
  echo "$info" | grep -q 'Publisher count: [1-9]'
}

echo_once() {
  local topic="$1"
  # 统一用 best_effort 订阅：板端 state 等话题发布者是 BEST_EFFORT（实测），
  # best_effort 订阅对 best_effort / reliable 两类发布者都能匹配。
  timeout "$TIMEOUT" ros2 topic echo --no-daemon --once --qos-reliability best_effort "$topic" 2>/dev/null
}

topic_hz_once() {
  # 注意：ros2 topic hz 不支持 --no-daemon（Humble 实测报 unrecognized arguments），
  # 必须走 daemon；daemon 异常/超时时返回空，由调用方降级为发布者在场检查。
  local topic="$1"
  timeout "$((TIMEOUT + 3))" ros2 topic hz "$topic" --window 5 2>/dev/null \
    | head -3 | tail -1 | sed 's/.*average rate:[[:space:]]*//' | sed 's/[^0-9.].*//'
}

# ══════════════════════════════════════════════════════════
echo "========================================================"
echo " Brain 实机全量预检（域 $DOMAIN）"
echo " 仓库根：$COMBINE_ROOT"
echo "========================================================"
echo ""

# ══════════════════════════════════════════════════════════
# A. NX 本地环境
# ══════════════════════════════════════════════════════════
echo "━━ A. NX 本地环境 ━━"
echo ""

# A1 ROS 底座
echo "A1 ROS 底座"
if [ -f /opt/ros/humble/setup.bash ]; then
  ok "/opt/ros/humble/setup.bash 存在"
else
  fail "ROS 2 Humble 未安装"
fi
if [ "$RMW_IMPLEMENTATION" = "rmw_cyclonedds_cpp" ]; then
  ok "RMW = cyclonedds"
else
  warn "RMW = ${RMW_IMPLEMENTATION:-未设置}（建议 rmw_cyclonedds_cpp）"
fi
echo ""

# A2 工作区构建产物（2026-11-03：脑侧仅 robocup_demo；桥工作区已退役）
echo "A2 工作区构建产物"
for ws in .; do
  setup="$COMBINE_ROOT/$ws/install/setup.bash"
  if [ -f "$setup" ]; then
    ok "$ws/install/setup.bash 存在"
  else
    fail "$ws 未构建（先运行 colcon build）"
  fi
done
# 接口消息包（NX 侧只需消息类型；zl_robot 已解绑，由 third_party/zl_interfaces 冻结包提供）
if [ -f "$COMBINE_ROOT/third_party/zl_interfaces/install/setup.bash" ]; then
  ok "third_party/zl_interfaces/install/setup.bash 存在（冻结接口包）"
elif [ -f "$COMBINE_ROOT/zl_robot/install/setup.bash" ]; then
  ok "zl_robot/install/setup.bash 存在（旧布局）"
else
  fail "缺少 robot_interfaces/yesense_interface：先跑 bash build.sh（会自动构建冻结接口包）"
fi
echo ""

# A3 可执行文件
echo "A3 可执行文件"
_check_exec() {
  local pkg="$1" exe="$2" ws="$3"
  local path
  path=$(find "$COMBINE_ROOT/$ws/install" -name "$exe" \( -type f -o -type l \) 2>/dev/null | head -1)
  if [ -z "$path" ]; then
    # 也搜索 lib/<pkg>/ 子目录（ament 默认安装位置）
    path=$(find "$COMBINE_ROOT/$ws/install" -path "*/lib/*/$exe" \( -type f -o -type l \) 2>/dev/null | head -1)
  fi
  if [ -n "$path" ]; then
    ok "$pkg/$exe 已构建"
  else
    fail "$pkg/$exe 未找到（$ws 构建可能不完整）"
  fi
}
_check_exec brain brain_node .
_check_exec brain ball_fwd_node .
_check_exec vision vision_node .
echo ""

# A4 模型文件
echo "A4 Vision 模型文件"
vision_yaml="$COMBINE_ROOT/src/vision/config/vision.yaml"
if [ -f "$vision_yaml" ]; then
  # 提取模型路径并检查存在性
  for key in detection_model segmentation_model; do
    model_path=$(grep -A2 "$key" "$vision_yaml" | grep 'model_path' | head -1 \
      | sed 's/.*model_path:[[:space:]]*//' | sed 's/^["'"'"']//' | sed 's/["'"'"']$//')
    if [ -z "$model_path" ]; then
      warn "$key.model_path 未配置"
      continue
    fi
    # 相对路径基于 robocup_demo 根目录
    if [[ "$model_path" != /* ]]; then
      model_path="$COMBINE_ROOT/$model_path"
    fi
    if [ -f "$model_path" ]; then
      ext="${model_path##*.}"
      case "$ext" in
        onnx)   ok "$key 模型存在（.onnx，NO_CUDA 兼容）" ;;
        engine) ok "$key 模型存在（.engine，需 TensorRT 兼容）" ;;
        *)      warn "$key 模型存在但格式未知（.$ext）" ;;
      esac
    else
      fail "$key 模型不存在：$model_path"
    fi
  done
else
  fail "vision.yaml 不存在：$vision_yaml"
fi
echo ""

# A5 Vision 配置
echo "A5 Vision 配置"
if [ -f "$vision_yaml" ]; then
  # 提取 robot_name 值（去除行内注释和引号）
  robot_name_val=$(grep '^robot_name:' "$vision_yaml" | head -1 | sed 's/.*robot_name:[[:space:]]*//' | sed 's/[[:space:]]*#.*//' | tr -d "'" | tr -d '"')
  if [ -z "$robot_name_val" ] || [ "$robot_name_val" = "''" ] || [ "$robot_name_val" = '""' ]; then
    ok "vision.yaml robot_name 为空（实机正确）"
  else
    fail "vision.yaml robot_name='$robot_name_val'（实机必须为空）"
  fi
else
  skip "vision.yaml 不存在（A4 已报 FAIL）"
fi
echo ""

# A6 Launch real_robot 支持
echo "A6 Launch real_robot 支持"
for spec in ".:brain:launch.py"; do
  IFS=: read -r ws pkg launch <<< "$spec"
  launch_file=$(find "$COMBINE_ROOT/$ws" -path "*/$pkg/launch/$launch" -o -path "*/$pkg/$launch" 2>/dev/null | head -1)
  if [ -z "$launch_file" ]; then
    # 尝试 src 目录
    launch_file=$(find "$COMBINE_ROOT/$ws/src" -name "$launch" 2>/dev/null | head -1)
  fi
  if [ -n "$launch_file" ] && grep -q 'real_robot' "$launch_file" 2>/dev/null; then
    ok "$pkg launch 支持 real_robot 参数"
  else
    fail "$pkg launch 不支持 real_robot（需重新构建或代码缺失）"
  fi
done
echo ""

# A7 DDS 环境
echo "A7 DDS 环境"
if [ -n "${CYCLONEDDS_URI:-}" ]; then
  if echo "$CYCLONEDDS_URI" | grep -q 'localhost'; then
    fail "CYCLONEDDS_URI 指向 localhost 版（NX 侧应使用域 $DOMAIN 网络配置）"
  else
    ok "CYCLONEDDS_URI=$CYCLONEDDS_URI${DDS_NOTE}"
  fi
else
  warn "CYCLONEDDS_URI 未设置（将使用默认配置，可能无法跨机通信）"
fi
if [ "${ROS_DOMAIN_ID:-}" = "$DOMAIN" ]; then
  ok "ROS_DOMAIN_ID=$DOMAIN"
else
  fail "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-未设置}（应为 $DOMAIN）"
fi
echo ""

# A8 Brain 配置
echo "A8 Brain 配置"
brain_config="$COMBINE_ROOT/src/brain/config/config_local.yaml"
if [ -f "$brain_config" ]; then
  ok "brain config_local.yaml 存在"
  if grep -q 'enable_ball.*true' "$brain_config" 2>/dev/null; then
    warn "config enable_ball=true（实机由 real_robot 覆盖层关闭）"
  fi
else
  fail "brain config_local.yaml 不存在：$brain_config"
fi
echo ""

# ══════════════════════════════════════════════════════════
# B. 板子侧（通过域 100 观测）
# ══════════════════════════════════════════════════════════
echo "━━ B. 板子侧 zl_robot（域 $DOMAIN）━━"
echo ""

# B1 DDS 连通
echo "B1 DDS 连通性"
TOPICS_OK=true
for topic in /robot/state /robot/imu/nav_all /robot/odometry/odom /robot/driver/joint_states; do
  if timeout "$TIMEOUT" ros2 topic list --no-daemon 2>/dev/null | grep -qx "$topic"; then
    ok "$topic 在列"
  else
    fail "$topic 不可见（板子未启动 / domain_bridge 未映射 / DDS 不通）"
    TOPICS_OK=false
  fi
done
echo ""

if [ "$TOPICS_OK" = false ]; then
  echo "── 基础话题缺失，跳过 B2~B6 ──"
  echo "   排查：板子 run.sh → supplement domain_bridge → 网络 → CYCLONEDDS_URI"
  echo ""
else
  # B2 状态机
  echo "B2 状态机 /robot/state"
  state_data=$(echo_once /robot/state)
  if [ -n "$state_data" ]; then
    if echo "$state_data" | grep -qE 'state: [0-9]'; then
      state_num=$(echo "$state_data" | grep -E 'state:' | head -1 | sed 's/.*state:[[:space:]]*//' | tr -dc '0-9')
      case "$state_num" in
        0)     warn "state=BOOTING（正在启动）" ;;
        1|2)   ok "state=$state_num（INIT/IDLE）" ;;
        3|4|5|6) ok "state=$state_num（READY/RL_*，正常）" ;;
        12)    fail "state=FAULT（板子侧故障）" ;;
        *)     warn "state=$state_num（未知枚举）" ;;
      esac
    else
      warn "state 字段解析失败"
    fi
  else
    fail "/robot/state 无数据（超时 ${TIMEOUT}s）"
  fi
  echo ""

  # B3 IMU
  echo "B3 IMU /robot/imu/nav_all"
  imu_data=$(echo_once /robot/imu/nav_all)
  if [ -n "$imu_data" ]; then
    if echo "$imu_data" | grep -q 'euler:'; then
      has_nonzero=$(echo "$imu_data" | grep -A5 'euler:' | grep -E 'roll:|pitch:|yaw:' | grep -v ': 0.0$' | grep -v ': 0$' | head -1)
      if [ -n "$has_nonzero" ]; then
        ok "IMU euler 有非零值"
      else
        warn "IMU euler 全零（可能静止或未初始化）"
      fi
    else
      warn "IMU 数据无 euler 字段"
    fi
  else
    fail "/robot/imu/nav_all 无数据"
  fi
  echo ""

  # B4 里程计
  echo "B4 里程计 /robot/odometry/odom"
  odom_data=$(echo_once /robot/odometry/odom)
  if [ -n "$odom_data" ]; then
    ok "里程计有数据"
  else
    fail "/robot/odometry/odom 无数据（检查 robot_odometry_node 是否运行）"
  fi
  echo ""

  # B5 关节频率
  echo "B5 关节频率 /robot/driver/joint_states"
  joint_hz=$(topic_hz_once /robot/driver/joint_states)
  if [ -n "$joint_hz" ]; then
    hz_int=${joint_hz%.*}
    if [ "${hz_int:-0}" -ge 50 ]; then
      ok "关节频率 ${joint_hz} Hz"
    elif [ "${hz_int:-0}" -ge 10 ]; then
      warn "关节频率 ${joint_hz} Hz（偏低）"
    else
      fail "关节频率 ${joint_hz} Hz（过低）"
    fi
  else
    # hz 走 daemon，daemon 不可用时降级：确认发布者在场即给 WARN（而非误报 FAIL）
    if has_publisher /robot/driver/joint_states; then
      warn "频率测量不可用（ros2 daemon），已确认发布者在场"
    else
      fail "关节频率测量失败"
    fi
  fi
  echo ""

  # B6 Bridge 转发
  echo "B6 Bridge 转发 /low_state"
  if has_publisher /low_state; then
    low_data=$(echo_once /low_state)
    if [ -n "$low_data" ]; then
      ok "/low_state 有数据（bridge 正在转发）"
    else
      warn "/low_state 有发布者但取数超时"
    fi
  else
    warn "/low_state 无发布者（bridge 未启动，Brain 启动前需解决）"
  fi
  echo ""

  # B7 nav_mode（关键：manual 下 kMove 静默失效）
  # 实测（2026-10-16）nav_mode 不随 rl_manager/status 话题发布，本项只能确认 status 在场；
  # 权威确认方式：板子侧 board_ctl.sh check（从 zl_robot 日志读 nav mode switched 记录）。
  echo "B7 nav_mode（rl_manager 速度门控）"
  rl_status=$(echo_once /robot/rl_manager/status)
  if [ -n "$rl_status" ]; then
    nav_mode=$(echo "$rl_status" | grep -i 'nav_mode' | head -1 | sed 's/.*nav_mode:[[:space:]]*//' | tr -dc 'a-zA-Z0-9_')
    if [ -n "$nav_mode" ]; then
      case "$nav_mode" in
        auto)   ok "nav_mode=auto（kMove 生效）" ;;
        follow) ok "nav_mode=follow（kMove 生效）" ;;
        manual) fail "nav_mode=manual（kMove 静默失效！需板子侧切换为 auto）" ;;
        *)      warn "nav_mode=$nav_mode（未知，请核对）" ;;
      esac
    else
      warn "rl_manager/status 中无 nav_mode 字段（该字段不随 status 话题发布，属正常）"
      info "→ 请在板子侧执行 board_ctl.sh check 确认 nav_mode（读 zl_robot 日志）"
    fi
  else
    warn "/robot/rl_manager/status 无数据（可能未桥接）"
    info "→ 请在板子侧执行 board_ctl.sh check 确认 nav_mode"
  fi
  echo ""
fi

# ══════════════════════════════════════════════════════════
# C. 相机
# ══════════════════════════════════════════════════════════
echo "━━ C. 相机 ━━"
echo ""

if [ "$SKIP_CAMERA" = true ]; then
  skip "相机检查已跳过（--skip-camera）"
  echo ""
else
  # 自动探测常见相机话题
  CAMERA_TOPICS=""
  for candidate in /StereoNetNode/rectified_image /camera/color/image_raw /camera/image_raw; do
    if timeout 3 ros2 topic list --no-daemon 2>/dev/null | grep -qx "$candidate"; then
      CAMERA_TOPICS="$candidate"
      break
    fi
  done

  if [ -n "$CAMERA_TOPICS" ]; then
    echo "C1 相机图像"
    cam_hz=$(topic_hz_once "$CAMERA_TOPICS")
    if [ -n "$cam_hz" ]; then
      cam_int=${cam_hz%.*}
      if [ "${cam_int:-0}" -ge 5 ]; then
        ok "$CAMERA_TOPICS @ ${cam_hz} Hz"
      else
        warn "$CAMERA_TOPICS @ ${cam_hz} Hz（偏低）"
      fi
    else
      # hz 走 daemon，daemon 不可用时降级：确认发布者在场即给 WARN（而非误报 FAIL）
      if has_publisher "$CAMERA_TOPICS"; then
        warn "频率测量不可用（ros2 daemon），已确认发布者在场：$CAMERA_TOPICS"
      else
        fail "$CAMERA_TOPICS 无发布者"
      fi
    fi
    echo ""

    echo "C2 相机内参"
    # 从 vision.yaml 读取 intrin_topic
    intrin_topic=""
    if [ -f "$vision_yaml" ]; then
      intrin_topic=$(grep 'intrin_topic' "$vision_yaml" | head -1 | sed "s/.*intrin_topic:[[:space:]]*//" | tr -d "'" | tr -d '"')
    fi
    # 默认候选
    for ic in "$intrin_topic" "${CAMERA_TOPICS%/*}/camera_info" /StereoNetNode/stereonet_depth/camera_info; do
      if [ -n "$ic" ] && timeout 3 ros2 topic list --no-daemon 2>/dev/null | grep -qx "$ic"; then
        ok "内参话题 $ic 在列"
        break
      fi
    done
    if [ -z "$intrin_topic" ] || ! timeout 3 ros2 topic list --no-daemon 2>/dev/null | grep -qx "$intrin_topic"; then
      warn "内参话题不可见（检查 vision.yaml intrin_topic 与相机驱动）"
    fi
    echo ""
  else
    warn "未检测到已知相机话题（相机驱动可能未启动或话题名不在候选列表中）"
    echo "   候选：/StereoNetNode/rectified_image /camera/color/image_raw /camera/image_raw"
    echo ""
  fi
fi

# ══════════════════════════════════════════════════════════
# D. 网络连通
# ══════════════════════════════════════════════════════════
echo "━━ D. 网络连通 ━━"
echo ""

if [ -n "$BOARD_IP" ]; then
  echo "D1 板子连通"
  if ping -c 1 -W 2 "$BOARD_IP" >/dev/null 2>&1; then
    ok "板子 $BOARD_IP 可达"
  else
    fail "板子 $BOARD_IP 不可达（检查网络/IP）"
  fi
  echo ""
else
  echo "D1 板子连通"
  skip "未指定 --board-ip"
  echo ""
fi

if [ -n "$REFEREE_IP" ]; then
  echo "D2 裁判机连通"
  if ping -c 1 -W 2 "$REFEREE_IP" >/dev/null 2>&1; then
    ok "裁判机 $REFEREE_IP 可达"
  else
    fail "裁判机 $REFEREE_IP 不可达"
  fi
  echo ""
else
  echo "D2 裁判机连通"
  skip "未指定 --referee-ip"
  echo ""
fi

# ══════════════════════════════════════════════════════════
# 汇总
# ══════════════════════════════════════════════════════════
echo "========================================================"
echo " 结果：$PASS 通过 / $FAIL 失败 / $WARN 警告"
echo "========================================================"

if [ "$FAIL" -gt 0 ]; then
  echo ""
  echo "━━ 失败项排查指引 ━━"
  echo "  A 类失败 → 检查 apt 依赖、colcon build、模型文件下载"
  echo "  B 类失败 → 板子 run.sh / supplement domain_bridge / 网络 / DDS 配置"
  echo "  C 类失败 → 相机驱动启动、vision.yaml 话题名对齐"
  echo "  D 类失败 → ping 不通则检查 IP / 网线 / 防火墙"
  exit 1
fi

if [ "$WARN" -gt 0 ]; then
  echo ""
  echo "注意：有警告项。Brain 可启动但部分功能可能受限。"
fi

echo ""
echo "✓ 全部条件满足，可执行 start_all.sh --robot"
exit 0
