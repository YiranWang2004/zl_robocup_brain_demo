#!/usr/bin/env bash
# NX 侧一键启动脚本：camera + vision + brain + game_controller + pose_reporter（只读位置上报）
# 注：zl I/O / 门位姿合成 / 球类型转换已在 brain_node 内（2026-11-03），无桥工作区。
# 用法：bash nx_ctl.sh [start|stop|restart-brain|status|help]
#   start / restart-brain 在真终端下先进入「本机身份」子菜单（队号/号码/角色/ 是否视觉踢/避障/带框图像）；
#   非交互（管道/脚本）可用 --team-id N --player-id N --role striker|goal_keeper 或环境变量 NX_*；
#   视觉踢另可用环境变量 NX_AUTO_VISUAL_KICK=1 开启（等价于菜单选 6）；
#   避障另可用环境变量 NX_AVOIDANCE=1/0 强制开/关（等价于菜单选 7；不设则沿用 config.yaml）；
#   带框图像另可用 VISION_DET_IMG=1 / VISION_DET_IMG_FPS=N（等价于菜单选 8/9）。
#
# 前置条件：
#   1. 工作区已构建（robocup_demo；消息接口来自 third_party/zl_interfaces 冻结包）
#   2. NX 专用 whitelist XML 存在：scripts/board_configs/cyclonedds_bridge_whitelist_nx.xml
#      （2026-11-04 起由仓库自带；zl_robot 已解绑，旧路径 zl_robot/config/... 不再使用。
#        异网段可用 NX_WHITELIST_XML 环境变量覆盖）
#   3. 3588 侧 zl 栈已由板端维护方启动（2026-11-05 起板端不由本仓部署/推送）

set -euo pipefail

# ── 配置区 ──
COMBINE_ROOT="${COMBINE_ROOT:-$HOME/robotcup_combine}"

# NX 专用 whitelist：仓库自带副本优先（zl_robot 已解绑）；NX_WHITELIST_XML 可覆盖。
if [ -z "${NX_WHITELIST_XML:-}" ]; then
    if [ -f "$COMBINE_ROOT/scripts/board_configs/cyclonedds_bridge_whitelist_nx.xml" ]; then
        NX_WHITELIST_XML="$COMBINE_ROOT/scripts/board_configs/cyclonedds_bridge_whitelist_nx.xml"
    else
        NX_WHITELIST_XML="$COMBINE_ROOT/zl_robot/config/cyclonedds_bridge_whitelist_nx.xml"  # 旧布局兑底
    fi
fi
SUPPLEMENT_YAML="$COMBINE_ROOT/scripts/board_configs/domain_bridge_supplement.yaml"  # 板侧兜底映射（板子已带则跳过）
DOMAIN_BRIDGE="/opt/ros/humble/lib/domain_bridge/domain_bridge"

# ── 相机（RealSense D455）启动参数 ──
# 相机由本脚本独立拉起（不在 vision launch 内）；以下开关默认值与同事版
# nx_new.sh 对齐，且都能逐项回退：
#   CAM_EMITTER=0        关红外投射器（多机不互扰/降发热）；=1 开。注意本仓
#                        vision.yaml 的 use_depth:true，球位估计吃深度，光滑球面/
#                        远距离深度变差时先试 1。
#   CAM_IMU=1            出 accel/gyro 并合并 IMU（需 RSUSB 驱动，见 RS_WS_SETUP）；
#                        =0 不出（当前仓内无节点订阅 /camera/camera/imu）。
#   CAM_GLOBAL_TIME=1    用相机硬件时间戳。vision 的 PoseCallBack 用本机 now()，
#                        若相机时钟与 NX 不同源，球位估计的 0.1s 同步窗会失败，
#                        出现球位丢失时置 0 回退。
#   CAM_INITIAL_RESET=0  每次启动主动复位相机；默认关。旧脚本无此参数长期稳定，而
#                        频繁 stop/start 时复位会主动打断 USB 链路（重枚举），反而
#                        更容易起不来；需要它时可 CAM_INITIAL_RESET=1。
#
# RSUSB 专用驱动工作区（Jetson 缺 IIO 内核驱动时靠它出 IMU/稳定出流）：
# 不存在只告警不阻断；显式置空（RS_WS_SETUP=）表示跳过加载。
RS_WS_SETUP="${RS_WS_SETUP-/home/zl/robotics/install_arm/setup.bash}"
CAM_EMITTER="${CAM_EMITTER:-0}"
CAM_IMU="${CAM_IMU:-1}"
CAM_GLOBAL_TIME="${CAM_GLOBAL_TIME:-1}"
CAM_INITIAL_RESET="${CAM_INITIAL_RESET:-0}"
# strace 节流（D455 裸启动会 USB 反复重枚举，strace 拉长 openat/ioctl 间隔可稳流出）：
#   1=强制开  0=强制关（换原装短线/直插 USB3 后）  auto=默认：先裸启动，60s 未就绪
#   或进程退出则带 strace 重试，最后一轮回退到旧脚本的最小参数集。
RS_STRACE="${RS_STRACE:-auto}"

# RSUSB 权限自检：加载 RS_WS_SETUP 前先看 Intel RealSense(8086) 的 /dev/bus/usb 节点
# 是否对当前用户可写。RSUSB 走 libusb，缺 udev 规则时节点是 0664 root:root，
# 非 root 打不开 → 相机白等几十秒后报 RS2_USB_STATUS_ACCESS。
#   CAM_RSUSB_GUARD=1     是否做自检（默认 1）
#   CAM_RSUSB_FALLBACK=1  不可写时自动回退到 apt 版 v4l2（默认 1，可用但无相机 IMU）；
#                         =0 则仍按 RSUSB 硬启（预计复现 ACCESS 报错）
CAM_RSUSB_GUARD="${CAM_RSUSB_GUARD:-1}"
CAM_RSUSB_FALLBACK="${CAM_RSUSB_FALLBACK:-1}"

# vision 本机可视化（cv::imshow 检测框）：默认 0=关闭。
# 置 1 仅在有图形会话时生效（NX 本地桌面 terminal，或 ssh -X）；
# 纯 SSH 无 DISPLAY 时开它会让 OpenCV GTK 初始化失败并 abort。
VISION_SHOW="${VISION_SHOW:-0}"

# 误检排查用带框图像话题：默认 0=关闭。
# 置 1 后 vision 把带框帧编码成 JPEG 发布到 /soccer/debug/detection_img，
# 不需要 NX 有图形会话（纯 SSH 可用）：
#   远程实时看：开发机 rqt_image_view 选该话题（域 100 / DDS 通即可）
#   落盘取证：  scripts/joint_test/det_dump.py（只依赖 rclpy，data 直接写 jpg）
# 注意：带框图与 /soccer/detection 同源（同一份 post-process 结果），
# 但按 VISION_DET_IMG_FPS 限流，低频帧不代表 brain 没收到中间帧。
VISION_DET_IMG_ENV_SET="${VISION_DET_IMG:-}"   # 显式环境变量优先于菜单记忆
VISION_DET_IMG="${VISION_DET_IMG_ENV_SET:-0}"
VISION_DET_IMG_FPS_ENV_SET="${VISION_DET_IMG_FPS:-}"
VISION_DET_IMG_FPS="${VISION_DET_IMG_FPS_ENV_SET:-15}"
# 画质与缩放：帧率高时靠降 quality / 缩图控带宽（0.2~1.0）
VISION_DET_IMG_QUALITY_ENV_SET="${VISION_DET_IMG_QUALITY:-}"
VISION_DET_IMG_QUALITY="${VISION_DET_IMG_QUALITY_ENV_SET:-70}"
VISION_DET_IMG_SCALE_ENV_SET="${VISION_DET_IMG_SCALE:-}"
VISION_DET_IMG_SCALE="${VISION_DET_IMG_SCALE_ENV_SET:-1.0}"

# 保存带框图（det_dump.py）：默认关；菜单 12/13 控制。
# 目录不在菜单里，需改就用 VISION_DET_SAVE_DIR；上限 0 = 不限帧数（一直存）。
VISION_DET_SAVE_ENV_SET="${VISION_DET_SAVE:-}"
VISION_DET_SAVE="${VISION_DET_SAVE_ENV_SET:-0}"
VISION_DET_SAVE_MAX_ENV_SET="${VISION_DET_SAVE_MAX:-}"
VISION_DET_SAVE_MAX="${VISION_DET_SAVE_MAX_ENV_SET:-0}"
VISION_DET_SAVE_DIR="${VISION_DET_SAVE_DIR:-$HOME/det_debug}"

# 调试看图（det_view.py）：把带框 JPEG 话题转成 MJPEG，供开发机浏览器查看。
# 默认关；菜单 10/11 控制，也可 VISION_DET_VIEW=1 / VISION_DET_VIEW_PORT=8080。
VISION_DET_VIEW_ENV_SET="${VISION_DET_VIEW:-}"
VISION_DET_VIEW="${VISION_DET_VIEW_ENV_SET:-0}"
VISION_DET_VIEW_PORT_ENV_SET="${VISION_DET_VIEW_PORT:-}"
VISION_DET_VIEW_PORT="${VISION_DET_VIEW_PORT_ENV_SET:-8080}"

# ── 3588 控制权接管（claim / release）──
# start 在起 brain 之前自动 claim（nav auto + mode mix），stop 第一步自动 release
# （默认仅切 nav/manual、MIX 保留，与板端 board_ctl nav-manual 的默认选项一致）。
# 来源固定 teleop(0)：最高优先级，可覆盖已锁存的 api 会话；bridge 的
# auto_match_intent_priority=true 会跟随本会话，后续 api 意图不会被判低优先级。
# NX_CLAIM=0 / NX_RELEASE=0 关闭自动动作（改用 claim / release 子命令）；
# NX_START_GATE=0 跳过「3588 已进入行走模型」检查（无板环境/自动化）；
# NX_CLAIM_SOURCE=teleop|api（api 时优先级 NX_CLAIM_PRIORITY，默认 50）；
# NX_RELEASE_WITH_RL=1 交还时同时发 mode/rl（全身脱控）；
# NX_ASSUME_CONFIRMED=1 非交互环境下将“语音确认不可用”当作已确认（默认 0=按未确认失败）。
NX_CLAIM="${NX_CLAIM:-1}"
NX_RELEASE="${NX_RELEASE:-1}"
NX_START_GATE="${NX_START_GATE:-1}"
NX_CLAIM_SOURCE="${NX_CLAIM_SOURCE:-teleop}"
NX_CLAIM_PRIORITY="${NX_CLAIM_PRIORITY:-50}"
NX_RELEASE_SOURCE="${NX_RELEASE_SOURCE:-teleop}"
NX_RELEASE_PRIORITY="${NX_RELEASE_PRIORITY:-50}"
NX_RELEASE_WITH_RL="${NX_RELEASE_WITH_RL:-0}"
NX_GATE_POLL="${NX_GATE_POLL:-5}"
NX_GATE_TIMEOUT="${NX_GATE_TIMEOUT:-120}"
NX_PROBE_TIMEOUT="${NX_PROBE_TIMEOUT:-6}"
NX_PUB_TIMEOUT="${NX_PUB_TIMEOUT:-8}"        # 单次 ros2 topic pub 的最长等待（含 DDS 发现）
NX_CAPTURE_SETTLE="${NX_CAPTURE_SETTLE:-3}"      # 捕获器等 DDS 发现+订阅建立（跨机冷发现 1~3s）
NX_CAPTURE_TIMEOUT="${NX_CAPTURE_TIMEOUT:-40}"   # 捕获器总存活时间（覆盖 3 轮重试）

# ── 接管拆分：导航（nav/auto）与混控（mode/mix）各自独立 ──
# zl_robot 里两条门控是分开的，不能混为一谈：
#   速度通道 ← nav_mode：manual 下 rl_manager 只认 RobotIntent 自带速度（手柄），
#              忽略外部 /cmd_vel —— 即「不切导航」= 人控走；
#   头部通道 ← router control_mode：RL 丢弃外部指令，只有 MIX 才放行 head_control
#              （MIX 只覆盖头部，肢体仍由 RL/手柄决定）—— 即「不发混控」= 相机被 RL
#              锁在低角度、brain 转头静默失效。
# 故分三档（菜单 14 循环切换）：
#   0) 全部接管（默认）      nav/auto + mode/mix   脑控走 + 脑控转头
#   1) 只跳过导航、保留混控   mode/mix             人控走 + 脑可转头（调导航/看感知常用）
#   2) 全部跳过（纯手柄）     都不发               本体 manual/RL，速度与转头全归手柄
# 入口：
#   --skip-nav / NX_SKIP_NAV=1          只跳过导航（保留混控）
#   --teleop / NX_TELEOP_ONLY=1         全部跳过（NX_CLAIM=0 同此语义，历史兼容）
#   NX_CLAIM_NAV=0|1 / NX_CLAIM_MIX=0|1  逐项强制定档
# stop 时：已接管导航（full / mix-manual）走 release_zl；跳过导航（nav-manual / teleop）
# 静默补发 nav/manual 兜底（混控不撤，与 full 档 stop 一致）。
CLAIM_SPEC_ENV_SET="${NX_CLAIM_NAV:-}${NX_CLAIM_MIX:-}"
if [[ "${NX_CLAIM:-1}" == "0" ]]; then
    CLAIM_NAV="${NX_CLAIM_NAV:-0}"
    CLAIM_MIX="${NX_CLAIM_MIX:-0}"
    CLAIM_SPEC_ENV_SET=1     # 显式关闭接管：不被记忆文件覆盖
else
    CLAIM_NAV="${NX_CLAIM_NAV:-1}"
    CLAIM_MIX="${NX_CLAIM_MIX:-1}"
fi
if [[ "${NX_SKIP_NAV:-0}" == "1" ]]; then
    CLAIM_NAV=0; CLAIM_MIX="${NX_CLAIM_MIX:-1}"; CLAIM_SPEC_ENV_SET=1
fi
if [[ "${NX_TELEOP_ONLY:-0}" == "1" ]]; then
    CLAIM_NAV=0; CLAIM_MIX=0; CLAIM_SPEC_ENV_SET=1
fi

# ── 运行模式标记（stop 时据此决定是否需要交还控制权）──
# full       = 全部接管（nav auto + mode mix，stop 走 release_zl）；
# nav-manual = 只跳过导航、保留混控（人控走 + 脑转头，stop 静默补发 nav/manual）；
# mix-manual = 只跳过混控（脑控走、头部归 RL，stop 仍走 release_zl）；
# teleop     = 全部跳过（本体 manual/RL 全归手柄，stop 同样静默补发 nav/manual）；
# ball       = ball 子命令（只发球位置，未接管本体，stop 不动 nav/mode）。
MODE_CONF="$COMBINE_ROOT/logs/tmp/joint_test/nx_mode.conf"
write_mode() {
    mkdir -p "$(dirname "$MODE_CONF")" 2>/dev/null || true
    printf '%s\n' "$1" > "$MODE_CONF"
}
read_mode() {
    [[ -f "$MODE_CONF" ]] || return 1
    head -1 "$MODE_CONF" 2>/dev/null
}
clear_mode() { rm -f "$MODE_CONF" 2>/dev/null || true; }

# ── 本机身份（队号 / 号码 / 角色）──
# 优先级（高 → 低）：start 命令行 --team-id/--player-id/--role/--num-players
#   > 环境变量 NX_TEAM_ID / NX_PLAYER_ID / NX_ROLE / NX_NUM_PLAYERS
#     > brain 配置 src/brain/config/config.yaml 的 game.*
# 留空 = 不向 brain launch 传参，沿用配置文件值（当前 team 29 / player 1 / striker）。
# 约束：team_id 须与裁判机队号一致；player_id 须与裁判机名单号码一致；
#       num_players = 本队实际上场人数（单台 1；多台同队传全队人数，默认 1）；
#       队友单播端口 = 30000 + teamId + playerId，两者设错会收不到队友/球。
TEAM_ID="${NX_TEAM_ID:-}"
PLAYER_ID="${NX_PLAYER_ID:-}"
ROLE="${NX_ROLE:-}"
NUM_PLAYERS="${NX_NUM_PLAYERS:-1}"   # 实机每队上场人数（real_robot:=true 时生效）
# 视觉踢（brain RLVisionKick.enableAutoVisualKick）：1=开，0=关（默认）。
# 实机上必须由 launch 参数传入才生效（real_robot 分支会覆盖 config_local.yaml）。
# 开启前提：门感知就绪（bridge goal_pose_synth 在跑、板侧 ball 桥已重载）；
# 否则策略会按“基座正前 3 m 假门”方向踢。
AUTO_VISUAL_KICK="${NX_AUTO_VISUAL_KICK:-0}"
# 避障（brain obstacle_avoidance.avoid_during_chase：Chase/Assist 近距离绕行）：
#   1=开，0=关，留空=不向 launch 传参、沿用 config.yaml（当前为开）。
# 与视觉踢不同：留空不传，避免脚本默认值把已在跑的绕行静默关掉。
AVOIDANCE="${NX_AVOIDANCE:-}"
# 里程计来源：默认 V27；显式环境变量或命令行优先于已保存选择。
ODOM_SOURCE="${NX_ODOM_SOURCE:-autoodom}"
ODOM_SOURCE_EXPLICIT=0
[[ -n "${NX_ODOM_SOURCE:-}" ]] && ODOM_SOURCE_EXPLICIT=1
ODOM_SOURCE_CONF="$COMBINE_ROOT/logs/tmp/joint_test/nx_odom_source.conf"
if (( ODOM_SOURCE_EXPLICIT == 0 )) && [[ -f "$ODOM_SOURCE_CONF" ]]; then
    IFS= read -r ODOM_SOURCE < "$ODOM_SOURCE_CONF" || true
fi
# 默认沿用现有配置，避免未主动选择时改变既有速度。
SPEED_PROFILE="${NX_SPEED_PROFILE:-config}"
SPEED_PROFILE_EXPLICIT=0
[[ -n "${NX_SPEED_PROFILE:-}" ]] && SPEED_PROFILE_EXPLICIT=1
SPEED_PROFILE_CONF="$COMBINE_ROOT/logs/tmp/joint_test/nx_speed_profile.conf"
if (( SPEED_PROFILE_EXPLICIT == 0 )) && [[ -f "$SPEED_PROFILE_CONF" ]]; then
    IFS= read -r SPEED_PROFILE < "$SPEED_PROFILE_CONF" || true
fi
IDENTITY_ARGS=()
IDENTITY_SPECIFIED=0     # 本次是否显式给了身份项（视觉踢参数始终传，不计入）
IDENTITY_SRC=""          # 菜单预填来源说明（restart-brain 按运行期真值预填时置位）
IDENTITY_CLI_GIVEN=0     # 命令行显式给过身份 = 1（此时不弹菜单）
IDENTITY_CONF="$COMBINE_ROOT/logs/tmp/joint_test/nx_identity.conf"   # 身份记忆（gitignore 内）

# ── 位姿上报（裁判机位置监视，只读观测）──
# 随 start 拉起、stop 关闭；目标默认取 brain 实际生效的 game_control_ip
# （与 3939 心跳同一裁判机 IP），可用 NX_POSE_TARGET 覆盖；NX_POSE_REPORTER=0 关闭。
# 上报器只订阅 /soccer/robot_pose 并发 UDP 3940，不影响任何控制链路；
# 失败只告警不阻断启动（裁判机面板无位置显示，其余功能正常）。
POSE_REPORTER="${NX_POSE_REPORTER:-1}"
POSE_TARGET="${NX_POSE_TARGET:-}"
POSE_PORT="${NX_POSE_PORT:-3940}"

# ── 颜色输出 ──
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

info()  { echo -e "${GREEN}[INFO]${NC} $*"; }
warn()  { echo -e "${YELLOW}[WARN]${NC} $*"; }
err()   { echo -e "${RED}[ERROR]${NC} $*" >&2; }

# ── 环境设置 ──
setup_env() {
    # setup.bash 引用了未定义变量（AMENT_TRACE_SETUP_FILES 等），
    # 与 set -u 冲突会报 unbound variable 直接退出（2026-10-16 实测），source 期间临时关 -u。
    set +u
    source /opt/ros/humble/setup.bash
    # 2026-11-04：zl_robot 已解绑，NX 上不再有 zl_robot 源码；消息接口取冻结接口包。
    if [ -f "$COMBINE_ROOT/third_party/zl_interfaces/install/setup.bash" ]; then
        source "$COMBINE_ROOT/third_party/zl_interfaces/install/setup.bash" 2>/dev/null || true
    elif [ -f "$COMBINE_ROOT/zl_robot/install/setup.bash" ]; then
        source "$COMBINE_ROOT/zl_robot/install/setup.bash" 2>/dev/null || true
    fi
    source "$COMBINE_ROOT/install/setup.bash" 2>/dev/null || true
    set -u

    export ROS_DOMAIN_ID=100
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="file://$NX_WHITELIST_XML"
}

# ── 身份参数校验与组装 ──
# 注：算术比较加 10# 前缀，否则 "08"/"029" 会被当成非法八进制直接报错。
# 菜单里用 --soft：只报错返回 1（不退出脚本），让用户原地改正。
validate_identity() {
    local soft=0 bad=""
    if [[ "${1:-}" == "--soft" ]]; then soft=1; fi

    ROLE="${ROLE,,}"   # 统一小写：game.xml 用 player_role == 'striker' 选子树，大小写不符会两个子树都不进
    ODOM_SOURCE="${ODOM_SOURCE,,}"
    case "$ODOM_SOURCE" in
        autoodom|vio|legacy) ;;
        *) bad="里程计来源非法: $ODOM_SOURCE（只支持 autoodom、vio、legacy）" ;;
    esac
    SPEED_PROFILE="${SPEED_PROFILE,,}"
    case "$SPEED_PROFILE" in
        config|high|standard) ;;
        *) bad="速度档位非法: $SPEED_PROFILE（只支持 config、high、standard）" ;;
    esac

    if [[ -z "$bad" && -n "$TEAM_ID" ]]; then
        if ! [[ "$TEAM_ID" =~ ^[0-9]{1,3}$ ]] || (( 10#$TEAM_ID < 1 || 10#$TEAM_ID > 255 )); then
            bad="队号非法: $TEAM_ID（取 1~255，且须与裁判机队号一致）"
        fi
    fi

    if [[ -z "$bad" && -n "$PLAYER_ID" ]]; then
        if ! [[ "$PLAYER_ID" =~ ^[0-9]{1,2}$ ]] || (( 10#$PLAYER_ID < 1 || 10#$PLAYER_ID > 11 )); then
            bad="号码非法: $PLAYER_ID（取 1~11，且须与裁判机名单号码一致）"
        fi
    fi

    if [[ -z "$bad" && -n "$ROLE" ]]; then
        if [[ "$ROLE" != "striker" && "$ROLE" != "goal_keeper" ]]; then
            bad="角色非法: $ROLE（只支持 striker | goal_keeper）"
        fi
    fi

    if [[ -z "$bad" && -n "$NUM_PLAYERS" ]]; then
        if ! [[ "$NUM_PLAYERS" =~ ^[0-9]{1,2}$ ]] || (( 10#$NUM_PLAYERS < 1 || 10#$NUM_PLAYERS > 11 )); then
            bad="上场人数非法: $NUM_PLAYERS（取 1~11；单台=1，多台同队=全队人数）"
        fi
    fi

    if [[ -n "$bad" ]]; then
        err "$bad"
        if (( soft )); then return 1; fi
        exit 1
    fi

    # 只把显式指定的身份项传给 launch，未指定的继续用 config.yaml，避免脚本默认值覆盖配置
    IDENTITY_ARGS=()
    IDENTITY_ARGS+=("odom_source:=$ODOM_SOURCE")
    IDENTITY_ARGS+=("speed_profile:=$SPEED_PROFILE")
    IDENTITY_SPECIFIED=0
    if [[ -n "$TEAM_ID" ]];   then IDENTITY_ARGS+=("team_id:=$TEAM_ID"); IDENTITY_SPECIFIED=1; fi
    if [[ -n "$PLAYER_ID" ]]; then IDENTITY_ARGS+=("player_id:=$PLAYER_ID"); IDENTITY_SPECIFIED=1; fi
    if [[ -n "$ROLE" ]];      then IDENTITY_ARGS+=("role:=$ROLE"); IDENTITY_SPECIFIED=1; fi
    # 1 与 launch 默认一致，不显式传；多台同队（>1）才需要覆盖 real_robot 的默认值
    if [[ -n "$NUM_PLAYERS" && "$NUM_PLAYERS" != "1" ]]; then
        IDENTITY_ARGS+=("num_players:=$NUM_PLAYERS"); IDENTITY_SPECIFIED=1
    fi
    # 视觉踢始终显式传（false 与 launch 默认一致）：实机 real_robot 分支会覆盖
    # config_local.yaml，只有 launch 参数能真正打开；显式传也便于 ps/status 核对。
    if [[ "$AUTO_VISUAL_KICK" == "1" ]]; then
        IDENTITY_ARGS+=("enable_auto_visual_kick:=true")
    else
        IDENTITY_ARGS+=("enable_auto_visual_kick:=false")
    fi
    # 避障只在显式指定时传参（留空 = 沿用 config.yaml）。不设 IDENTITY_SPECIFIED：
    # 它是行为开关，不是身份项，不应把菜单判成“显式指定身份”。
    case "$AVOIDANCE" in
        1) IDENTITY_ARGS+=("enable_avoidance:=true") ;;
        0) IDENTITY_ARGS+=("enable_avoidance:=false") ;;
    esac
    return 0
}

# ── 身份向导（真终端 + 未显式传参时进入；子菜单式，不用手打入参）──
# 读 brain config.yaml 的 game.*（“不传参”时实际生效的身份）
brain_config_default() {
    local f="$COMBINE_ROOT/src/brain/config/config.yaml" v=""
    [[ -f "$f" ]] || return 0
    case "$1" in
        team_id)     v=$(awk '/^[[:space:]]*team_id:/{print $2; exit}' "$f" 2>/dev/null || true) ;;
        player_id)   v=$(awk '/^[[:space:]]*player_id:/{print $2; exit}' "$f" 2>/dev/null || true) ;;
        player_role) v=$(awk '/^[[:space:]]*player_role:/{gsub(/"/, "", $2); print $2; exit}' "$f" 2>/dev/null || true) ;;
        avoid_during_chase) v=$(awk '/^[[:space:]]*avoid_during_chase:/{print $2; exit}' "$f" 2>/dev/null || true) ;;
    esac
    printf '%s' "${v%%#*}"
}

# 读 brain 运行期参数真值（restart-brain 预填 / status 展示共用）
identity_param() {
    local raw
    raw=$( { timeout 8 ros2 param get /brain_node "$1" --no-daemon --hide-type 2>/dev/null || true; } | tail -1 )
    raw="${raw##*: }"
    printf '%s' "${raw//\"/}"
}

# 按实际话题与坐标约定识别运行中的来源，避免 restart 时覆盖用户显式选择。
odom_source_from_live() {
    local topic convention
    topic=$(identity_param zl_io.odom_topic)
    convention=$(identity_param zl_io.odom_convention)
    if [[ "$convention" == "consistent" && "$topic" == "/robot/odometry/odom" ]]; then
        printf 'autoodom'
    elif [[ "$convention" == "consistent" && "$topic" == "/footprint_propagate" ]]; then
        printf 'vio'
    elif [[ "$convention" == "legacy_world_position" && "$topic" == "/robot/odometry/odom" ]]; then
        printf 'legacy'
    fi
}

save_odom_source() {
    mkdir -p "$(dirname "$ODOM_SOURCE_CONF")"
    printf '%s\n' "$ODOM_SOURCE" > "$ODOM_SOURCE_CONF"
}

speed_profile_from_live() {
    local vx vy vt
    vx=$(identity_param robot.vx_limit)
    vy=$(identity_param robot.vy_limit)
    vt=$(identity_param robot.vtheta_limit)
    case "$vx/$vy/$vt" in
        2.2/0.6/1.6) printf high ;;
        1.2/0.4/1.2) printf standard ;;
    esac
}

save_speed_profile() {
    mkdir -p "$(dirname "$SPEED_PROFILE_CONF")"
    printf '%s\n' "$SPEED_PROFILE" > "$SPEED_PROFILE_CONF"
}

# 运行期视觉踢开关：true/false -> 1/0；读不到则输出空。
auto_kick_from_param() {
    local v
    v=$(identity_param RLVisionKick.enableAutoVisualKick)
    case "${v,,}" in
        true|1)  printf '1' ;;
        false|0) printf '0' ;;
    esac
}

auto_kick_label() { [[ "$1" == "1" ]] && printf '开' || printf '关'; }

# 接管组合标签（导航 nav/auto 与 混控 mode/mix 各自独立）
claim_mode_label() {  # $1=CLAIM_NAV $2=CLAIM_MIX
    if [[ "$1" == "1" && "$2" == "1" ]]; then printf '全部接管（脑控走+脑转头）'
    elif [[ "$1" == "0" && "$2" == "1" ]]; then printf '只跳过导航、保留混控（人控走+脑转头）'
    elif [[ "$1" == "1" && "$2" == "0" ]]; then printf '只跳过混控（脑控走+头部归RL）'
    else printf '全部跳过（纯手柄）'; fi
}

# 带框图像发布：1 -> 开(Nfps)，0 -> 关
det_img_label() { [[ "$1" == "1" ]] && printf '开(%sfps)' "$2" || printf '关'; }

# 调试看图：1 -> 开(端口N)，0 -> 关
det_view_label() { [[ "$1" == "1" ]] && printf '开(端口%s)' "$2" || printf '关'; }

# 保存带框图：1 -> 开(上限)，0 -> 关
det_save_max_label() { [[ "$1" == "0" ]] && printf '不限' || printf '%s 帧' "$1"; }
det_save_label() { [[ "$1" == "1" ]] && printf '开(%s)' "$(det_save_max_label "$2")" || printf '关'; }

# 运行中 vision 的带框图像开关（从 launch 进程命令行读）；未运行输出空。
# 菜单改完不重启 vision 不会生效，用它给"运行中 vs 本次"的差异提示。
vision_det_img_live() {
    pgrep -f "[v]ision_node" >/dev/null 2>&1 || return 0
    if pgrep -af "[r]os2 launch vision" 2>/dev/null | grep -q "publish_det_img:=true"; then
        printf '1'
    else
        printf '0'
    fi
}

# 运行期避障开关：true/false -> 1/0；读不到则输出空。
avoid_from_param() {
    local v
    v=$(identity_param obstacle_avoidance.avoid_during_chase)
    case "${v,,}" in
        true|1)  printf '1' ;;
        false|0) printf '0' ;;
    esac
}

# config.yaml 里的避障默认值（留空时实际生效的值），用于菜单展示
avoid_conf_label() {
    local v
    v=$(brain_config_default avoid_during_chase)
    [[ "$v" == "true" ]] && printf '开' || printf '关'
}

# 裁判机 IP：优先 config_local.yaml（real_robot 覆盖层），其次 config.yaml。
# 与 brain 的 game_control_ip 同源，避免位姿上报与 3939 心跳指向不同主机。
pose_target_default() {
    local f v=""
    for f in "$COMBINE_ROOT/src/brain/config/config_local.yaml" \
             "$COMBINE_ROOT/src/brain/config/config.yaml"; do
        [[ -f "$f" ]] || continue
        v=$(awk '/^[[:space:]]*game_control_ip:/{gsub(/["\047]/,"",$2); print $2; exit}' "$f" 2>/dev/null || true)
        v="${v%%#*}"
        if [[ -n "$v" ]]; then printf '%s' "$v"; return 0; fi
    done
    printf ''
}

# 三态标签：1=开 / 0=关 / 空=沿用 config.yaml
avoid_label() {
    case "$1" in
        1) printf '开' ;;
        0) printf '关' ;;
        *) printf '沿用配置(%s)' "$(avoid_conf_label)" ;;
    esac
}

save_identity_conf() {
    mkdir -p "$(dirname "$IDENTITY_CONF")" 2>/dev/null || true
    {
        printf '# nx_ctl 身份记忆：下次 start/restart-brain 的菜单预填（空值 = 沿用 config.yaml）\n'
        printf 'NX_LAST_TEAM_ID=%q\n'   "$TEAM_ID"
        printf 'NX_LAST_PLAYER_ID=%q\n' "$PLAYER_ID"
        printf 'NX_LAST_ROLE=%q\n'      "$ROLE"
        printf 'NX_LAST_NUM_PLAYERS=%q\n' "$NUM_PLAYERS"
        printf 'NX_LAST_AUTO_VISUAL_KICK=%q\n' "$AUTO_VISUAL_KICK"
        printf 'NX_LAST_AVOIDANCE=%q\n' "$AVOIDANCE"
        printf 'NX_LAST_CLAIM_NAV=%q\n' "$CLAIM_NAV"
        printf 'NX_LAST_CLAIM_MIX=%q\n' "$CLAIM_MIX"
        printf 'NX_LAST_DET_IMG=%q\n' "$VISION_DET_IMG"
        printf 'NX_LAST_DET_IMG_FPS=%q\n' "$VISION_DET_IMG_FPS"
        printf 'NX_LAST_DET_VIEW=%q\n' "$VISION_DET_VIEW"
        printf 'NX_LAST_DET_VIEW_PORT=%q\n' "$VISION_DET_VIEW_PORT"
        printf 'NX_LAST_DET_SAVE=%q\n' "$VISION_DET_SAVE"
        printf 'NX_LAST_DET_SAVE_MAX=%q\n' "$VISION_DET_SAVE_MAX"
        printf 'NX_LAST_SAVED_AT=%q\n'  "$(date '+%F %T')"
    } > "$IDENTITY_CONF" 2>/dev/null || true
}

# restart-brain：把运行中 brain 的真值作为菜单预填，避免“重启后身份悄悄退回 config.yaml”
prefill_from_live_brain() {
    pgrep -f "[b]rain_node" >/dev/null 2>&1 || return 0
    local t p r n
    t=$(identity_param game.team_id)
    p=$(identity_param game.player_id)
    r=$(identity_param game.player_role)
    n=$(identity_param game.number_of_players)
    if [[ "$t" =~ ^[0-9]+$ ]]; then TEAM_ID="$t"; fi
    if [[ "$p" =~ ^[0-9]+$ ]]; then PLAYER_ID="$p"; fi
    if [[ "$r" == "striker" || "$r" == "goal_keeper" ]]; then ROLE="$r"; fi
    if [[ "$n" =~ ^[0-9]+$ ]] && (( n >= 1 && n <= 11 )); then NUM_PLAYERS="$n"; fi
    # 视觉踢以运行期真值为准（避免重启后悄悄从开变关）
    local ak
    ak=$(auto_kick_from_param)
    if [[ -n "$ak" ]]; then AUTO_VISUAL_KICK="$ak"; fi
    # 避障同样以运行期真值为准（但保留三态语义：运行中总是确定的 1/0）
    local av
    av=$(avoid_from_param)
    if [[ -n "$av" ]]; then AVOIDANCE="$av"; fi
    if (( ODOM_SOURCE_EXPLICIT == 0 )); then
        local live_odom
        live_odom=$(odom_source_from_live)
        if [[ -n "$live_odom" ]]; then ODOM_SOURCE="$live_odom"; fi
    fi
    if [[ -n "$t$p$r$n$ak$av" ]]; then IDENTITY_SRC="运行中的 brain"; fi
    return 0
}

identity_menu_enabled() {
    [[ -t 0 && -t 1 ]] || return 1             # 管道/脚本调用不弹菜单
    (( IDENTITY_CLI_GIVEN == 0 )) || return 1  # 命令行已显式指定身份时不打扰
    return 0
}

identity_menu() {
    local cfg_t cfg_p cfg_r
    cfg_t=$(brain_config_default team_id);     cfg_t="${cfg_t:-29}"
    cfg_p=$(brain_config_default player_id);   cfg_p="${cfg_p:-1}"
    cfg_r=$(brain_config_default player_role); cfg_r="${cfg_r:-striker}"

    # 带框图像发布（调试通道）预填：环境变量显式设置 > 上次记录 > 默认关。
    # 不参与“身份是否显式指定”的判定：它只是调试开关。
    if [[ -f "$IDENTITY_CONF" ]]; then
        # shellcheck disable=SC1090
        source "$IDENTITY_CONF" 2>/dev/null || true
    fi
    if [[ -z "$VISION_DET_IMG_ENV_SET" && -n "${NX_LAST_DET_IMG:-}" ]]; then
        VISION_DET_IMG="$NX_LAST_DET_IMG"
    fi
    if [[ -z "$VISION_DET_IMG_FPS_ENV_SET" && -n "${NX_LAST_DET_IMG_FPS:-}" ]]; then
        VISION_DET_IMG_FPS="$NX_LAST_DET_IMG_FPS"
    fi
    if [[ -z "$VISION_DET_VIEW_ENV_SET" && -n "${NX_LAST_DET_VIEW:-}" ]]; then
        VISION_DET_VIEW="$NX_LAST_DET_VIEW"
    fi
    if [[ -z "$VISION_DET_VIEW_PORT_ENV_SET" && -n "${NX_LAST_DET_VIEW_PORT:-}" ]]; then
        VISION_DET_VIEW_PORT="$NX_LAST_DET_VIEW_PORT"
    fi
    if [[ -z "$VISION_DET_SAVE_ENV_SET" && -n "${NX_LAST_DET_SAVE:-}" ]]; then
        VISION_DET_SAVE="$NX_LAST_DET_SAVE"
    fi
    if [[ -z "$VISION_DET_SAVE_MAX_ENV_SET" && -n "${NX_LAST_DET_SAVE_MAX:-}" ]]; then
        VISION_DET_SAVE_MAX="$NX_LAST_DET_SAVE_MAX"
    fi
    # 接管档位：显式（env/CLI）优先，否则沿用上次记录（仅 start 生效）
    if [[ -z "$CLAIM_SPEC_ENV_SET" ]]; then
        if [[ -n "${NX_LAST_CLAIM_NAV:-}${NX_LAST_CLAIM_MIX:-}" ]]; then
            CLAIM_NAV="${NX_LAST_CLAIM_NAV:-1}"
            CLAIM_MIX="${NX_LAST_CLAIM_MIX:-1}"
        elif [[ -n "${NX_LAST_SKIP_NAV:-}" ]]; then
            # 旧记忆文件只有一个开关：1 视为全部跳过，0 视为全部接管
            if [[ "$NX_LAST_SKIP_NAV" == "1" ]]; then CLAIM_NAV=0; CLAIM_MIX=0
            else CLAIM_NAV=1; CLAIM_MIX=1; fi
        fi
    fi

    # 预填：运行期真值 > 环境变量 NX_* > 上次启动记录 > config.yaml
    local src="${IDENTITY_SRC:-}"
    if [[ -z "$src" ]]; then
        if [[ -n "$TEAM_ID$PLAYER_ID$ROLE" ]]; then
            src="环境变量 NX_*"
        elif [[ -f "$IDENTITY_CONF" ]]; then
            # shellcheck disable=SC1090
            source "$IDENTITY_CONF" 2>/dev/null || true
            TEAM_ID="${NX_LAST_TEAM_ID:-}"
            PLAYER_ID="${NX_LAST_PLAYER_ID:-}"
            ROLE="${NX_LAST_ROLE:-}"
            if [[ -n "${NX_LAST_NUM_PLAYERS:-}" ]]; then NUM_PLAYERS="$NX_LAST_NUM_PLAYERS"; fi
            if [[ -n "${NX_LAST_AUTO_VISUAL_KICK:-}" ]]; then AUTO_VISUAL_KICK="$NX_LAST_AUTO_VISUAL_KICK"; fi
            if [[ -n "${NX_LAST_AVOIDANCE+x}" ]]; then AVOIDANCE="${NX_LAST_AVOIDANCE:-}"; fi
            if [[ -n "$TEAM_ID$PLAYER_ID$ROLE${NX_LAST_AUTO_VISUAL_KICK:-}" ]]; then src="上次启动记录"; else src="config.yaml"; fi
        else
            src="config.yaml（首次运行，本次选择会被记住）"
        fi
    fi

    local pick v live_det live_hint
    live_det=$(vision_det_img_live)
    live_hint=""
    if [[ -n "$live_det" && "$live_det" != "$VISION_DET_IMG" ]]; then
        live_hint="；运行中=$(det_img_label "$live_det" "$VISION_DET_IMG_FPS")，需 stop→start 生效"
    fi
    while :; do
        local eff_t="${TEAM_ID:-$cfg_t}" eff_p="${PLAYER_ID:-$cfg_p}" eff_r="${ROLE:-$cfg_r}" \
              eff_n="${NUM_PLAYERS:-1}" eff_ak="$AUTO_VISUAL_KICK" eff_av="$AVOIDANCE" pass=""
        if [[ -n "$TEAM_ID" ]];   then pass+=" team_id:=$TEAM_ID"; fi
        if [[ -n "$PLAYER_ID" ]]; then pass+=" player_id:=$PLAYER_ID"; fi
        if [[ -n "$ROLE" ]];      then pass+=" role:=$ROLE"; fi
        if [[ -n "$NUM_PLAYERS" && "$NUM_PLAYERS" != "1" ]]; then pass+=" num_players:=$NUM_PLAYERS"; fi
        if [[ -z "$pass" ]]; then pass=" 无（队号/号码/角色沿用 config.yaml；上场人数=1）"; fi
        pass+=" enable_auto_visual_kick:=$( [[ "$eff_ak" == "1" ]] && echo true || echo false )"
        # 避障留空时不传参（沿用 config.yaml），与视觉踢的“始终传”不同
        if [[ -n "$AVOIDANCE" ]]; then
            pass+=" enable_avoidance:=$( [[ "$AVOIDANCE" == "1" ]] && echo true || echo false )"
        fi
        pass+=" odom_source:=$ODOM_SOURCE"
        pass+=" speed_profile:=$SPEED_PROFILE"

        echo
        echo "== 本机身份（brain 队号 / 号码 / 角色 / 上场人数 / 视觉踢 / 避障 / 带框图像 / 接管档位）=="
        echo "  当前生效: team_id=$eff_t | player_id=$eff_p | role=$eff_r | num_players=$eff_n | 视觉踢=$(auto_kick_label "$eff_ak") | 避障=$(avoid_label "$eff_av") | 带框图=$(det_img_label "$VISION_DET_IMG" "$VISION_DET_IMG_FPS")"
        echo "  接管档位: $(claim_mode_label "$CLAIM_NAV" "$CLAIM_MIX")（仅 start 生效）"
        echo "  里程计来源: $ODOM_SOURCE（autoodom=V27，vio=视觉，legacy=原版）"
        echo "  速度档位: $SPEED_PROFILE（config=沿用配置，standard=标准，high=高速）"
        echo "  启动传参:${pass}"
        echo "  预填来源: $src"
        echo "  1) 改队号 team_id       （1~255，须与裁判机队号一致）"
        echo "  2) 改队员号码 player_id （1~11，须与裁判机名单号码一致）"
        echo "  3) 改角色 role          （g=goal_keeper / s=striker）"
        echo "  4) 改上场人数 num_players（1~11；单台 1，多台同队传全队人数）"
        echo "  5) 恢复 config.yaml 默认（队号/号码/角色不传参，上场人数=1）"
        echo "  6) 视觉踢 开/关切换      （现: $(auto_kick_label "$eff_ak") ；需门感知就绪，否则按假门方向踢）"
        echo "  7) 避障 开/关/沿用配置  （现: $(avoid_label "$eff_av") ；Chase/Assist 近距离绕行）"
        echo "  8) 带框图像发布 开/关    （现: $(det_img_label "$VISION_DET_IMG" "$VISION_DET_IMG_FPS")${live_hint}）"
        echo "  9) 带框图像帧率 1~30     （现: ${VISION_DET_IMG_FPS}fps；仅开时生效）"
        echo " 10) 调试看图服务 开/关   （现: $(det_view_label "$VISION_DET_VIEW" "$VISION_DET_VIEW_PORT")；开发机浏览器看带框 MJPEG）"
        echo " 11) 调试看图端口 1024~65535（现: ${VISION_DET_VIEW_PORT}）"
        echo " 12) 保存带框图 开/关     （现: $(det_save_label "$VISION_DET_SAVE" "$VISION_DET_SAVE_MAX")；目录 $VISION_DET_SAVE_DIR）"
        echo " 13) 保存帧数上限 0=不限  （现: $(det_save_max_label "$VISION_DET_SAVE_MAX")）"
        echo " 14) 导航/混控接管 档位循环 （现: $(claim_mode_label "$CLAIM_NAV" "$CLAIM_MIX")；仅 start 生效）"
        echo " 15) 里程计来源循环       （现: $ODOM_SOURCE；切换运行中 brain 需重启）"
        echo " 16) 速度档位循环         （现: $SPEED_PROFILE；切换运行中 brain 需重启）"
        echo "  s) 按当前设置启动      b) 取消（回车 = s）"
        if ! read -r -p "选择> " pick; then echo; return 1; fi
        case "$pick" in
            1)
                if ! read -r -p "队号（1~255）[$eff_t]: " v; then echo; return 1; fi
                if [[ -n "$v" ]]; then TEAM_ID="$v"; fi
                ;;
            2)
                if ! read -r -p "号码（1~11）[$eff_p]: " v; then echo; return 1; fi
                if [[ -n "$v" ]]; then PLAYER_ID="$v"; fi
                ;;
            3)
                if ! read -r -p "角色（g=goal_keeper / s=striker）[$eff_r]: " v; then echo; return 1; fi
                if [[ "$v" == g || "$v" == G ]]; then
                    ROLE=goal_keeper
                elif [[ "$v" == s || "$v" == S ]]; then
                    ROLE=striker
                elif [[ -n "$v" ]]; then
                    ROLE="$v"
                fi
                ;;
            4)
                if ! read -r -p "上场人数（1~11，单台 1 / 多台同队填全队人数）[$eff_n]: " v; then echo; return 1; fi
                if [[ -n "$v" ]]; then NUM_PLAYERS="$v"; fi
                ;;
            5)
                TEAM_ID=""; PLAYER_ID=""; ROLE=""; NUM_PLAYERS="1"; src="config.yaml"
                ;;
            6)
                if [[ "$AUTO_VISUAL_KICK" == "1" ]]; then AUTO_VISUAL_KICK=0; else AUTO_VISUAL_KICK=1; fi
                ;;
            7)
                # 三态循环：空 → 开 → 关 → 空（空=不传参、沿用 config.yaml）
                case "$AVOIDANCE" in
                    1) AVOIDANCE=0 ;;
                    0) AVOIDANCE="" ;;
                    *) AVOIDANCE=1 ;;
                esac
                ;;
            8)
                if [[ "$VISION_DET_IMG" == "1" ]]; then VISION_DET_IMG=0; else VISION_DET_IMG=1; fi
                ;;
            9)
                if ! read -r -p "带框图像帧率（1~30）[$VISION_DET_IMG_FPS]: " v; then echo; return 1; fi
                if [[ -z "$v" ]]; then
                    :                                  # 回车 = 不改
                elif [[ "$v" =~ ^[0-9]+$ ]] && (( 10#$v >= 1 && 10#$v <= 30 )); then
                    VISION_DET_IMG_FPS="$v"
                else
                    echo "  帧率非法（取 1~30）"
                fi
                ;;
            10)
                if [[ "$VISION_DET_VIEW" == "1" ]]; then VISION_DET_VIEW=0; else VISION_DET_VIEW=1; fi
                ;;
            11)
                if ! read -r -p "调试看图端口（1024~65535）[$VISION_DET_VIEW_PORT]: " v; then echo; return 1; fi
                if [[ -z "$v" ]]; then
                    :                                  # 回车 = 不改
                elif [[ "$v" =~ ^[0-9]+$ ]] && (( 10#$v >= 1024 && 10#$v <= 65535 )); then
                    VISION_DET_VIEW_PORT="$v"
                else
                    echo "  端口非法（取 1024~65535）"
                fi
                ;;
            12)
                if [[ "$VISION_DET_SAVE" == "1" ]]; then VISION_DET_SAVE=0; else VISION_DET_SAVE=1; fi
                ;;
            13)
                if ! read -r -p "保存帧数上限（0=不限，1~999999）[$VISION_DET_SAVE_MAX]: " v; then echo; return 1; fi
                if [[ -z "$v" ]]; then
                    :                                  # 回车 = 不改
                elif [[ "$v" =~ ^[0-9]+$ ]] && (( 10#$v <= 999999 )); then
                    VISION_DET_SAVE_MAX="$v"
                else
                    echo "  上限非法（取 0~999999）"
                fi
                ;;
            14)
                case "$CLAIM_NAV$CLAIM_MIX" in
                    11) CLAIM_NAV=0; CLAIM_MIX=1 ;;   # 只跳过导航，保留混控（人控走+脑转头）
                    01) CLAIM_NAV=0; CLAIM_MIX=0 ;;   # 全部跳过（纯手柄）
                    *)  CLAIM_NAV=1; CLAIM_MIX=1 ;;   # 回到全部接管
                esac
                ;;
            15)
                case "$ODOM_SOURCE" in
                    autoodom) ODOM_SOURCE=vio ;;
                    vio) ODOM_SOURCE=legacy ;;
                    *) ODOM_SOURCE=autoodom ;;
                esac
                ODOM_SOURCE_EXPLICIT=1
                ;;
            16)
                case "$SPEED_PROFILE" in
                    config) SPEED_PROFILE=standard ;;
                    standard) SPEED_PROFILE=high ;;
                    *) SPEED_PROFILE=config ;;
                esac
                SPEED_PROFILE_EXPLICIT=1
                ;;
            s|S|"")
                # 兜底：帧率必须是 1~30 的整数（菜单/记忆文件都不保证）
                if ! [[ "$VISION_DET_IMG_FPS" =~ ^[0-9]+$ ]] ||
                   (( 10#${VISION_DET_IMG_FPS:-0} < 1 || 10#${VISION_DET_IMG_FPS:-0} > 30 )); then
                    VISION_DET_IMG_FPS=5
                fi
                if ! [[ "$VISION_DET_VIEW_PORT" =~ ^[0-9]+$ ]] ||
                   (( 10#${VISION_DET_VIEW_PORT:-0} < 1024 || 10#${VISION_DET_VIEW_PORT:-0} > 65535 )); then
                    VISION_DET_VIEW_PORT=8080
                fi
                if ! [[ "$VISION_DET_SAVE_MAX" =~ ^[0-9]+$ ]] || (( 10#${VISION_DET_SAVE_MAX:-0} > 999999 )); then
                    VISION_DET_SAVE_MAX=0
                fi
                # 画质/缩放来自环境变量或默认值，这里统一兜底，避免 launch 参数类型/范围错误
                if ! [[ "$VISION_DET_IMG_QUALITY" =~ ^[0-9]+$ ]] ||
                   (( 10#${VISION_DET_IMG_QUALITY:-0} < 1 || 10#${VISION_DET_IMG_QUALITY:-0} > 100 )); then
                    VISION_DET_IMG_QUALITY=70
                fi
                if ! awk -v s="$VISION_DET_IMG_SCALE" 'BEGIN{exit !(s+0>=0.2 && s+0<=1)}'; then
                    VISION_DET_IMG_SCALE=1.0
                fi
                if validate_identity --soft; then
                    save_identity_conf
                    return 0
                fi
                echo "  身份有误，请按提示修正后再按 s 启动。"
                ;;
            b|B)
                return 1
                ;;
            *)
                echo "  无效选择"
                ;;
        esac
    done
}

# ── 检查前置条件 ──
check_prereq() {
    local missing=0
    
    if [[ ! -f "$NX_WHITELIST_XML" ]]; then
        err "NX whitelist XML 不存在: $NX_WHITELIST_XML"
        err "期望路径：scripts/board_configs/cyclonedds_bridge_whitelist_nx.xml（域100 绑 10.1.2.4）；"
        err "或用 NX_WHITELIST_XML=<绝对路径> 指定现场副本。"
        missing=1
    fi
    
    if [[ ! -f "$SUPPLEMENT_YAML" ]]; then
        # 3588 单桥形态下已不需要 supplement 映射，该文件只作 NX 单机/无板兜底用，
        # 缺失不再阻断启动。
        warn "supplement YAML 不存在（仅影响 NX 本地兜底桥）：$SUPPLEMENT_YAML"
    fi
    
    if [[ ! -x "$DOMAIN_BRIDGE" ]]; then
        err "domain_bridge 不存在: $DOMAIN_BRIDGE"
        missing=1
    fi
    
    if [[ $missing -eq 1 ]]; then
        exit 1
    fi
}

# ── 多实例检测（历史踩坑：手动再起一份 launch/bridge → 重复实例，
#    /robot/input/intent 出现双 publisher、话题频率翻倍；现已无桥，但仍防重复 launch）──
check_duplicates() {
    local found=0
    for pat in "[b]rain_zl_bridge_node" "[v]ision_node" "[b]rain_node" "[g]ame_controller_node" "[d]omain_bridge_supplement" "[r]ealsense2_camera_node" "[p]ose_reporter.py"; do
        local cnt
        # 注意：set -e + pipefail 下 `pgrep|wc` 在 pgrep 无匹配（正常情况）时
        # 管道退出码非零会直接杀死脚本（2026-10-16 实测 start 死在横幅后），
        # 必须 `|| true` 防护。
        cnt=$( { pgrep -f "$pat" || true; } | wc -l)
        if [[ $cnt -gt 1 ]]; then
            warn "检测到 $pat 有 $cnt 个实例（重复！）"
            found=1
        fi
    done
    if [[ $found -eq 1 ]]; then
        warn "重复实例会导致意图/话题双发，建议：bash $0 stop 后重新 start"
    fi
}

# ── 3588 就绪 gate 与 claim/release（NX 侧接管本体）────────────
# 背景：zl_robot 上电后 nav_mode 默认 manual、router 控制模式默认 RL，两者都是
# 进程内状态、不持久化。以前靠板端 board_ctl.sh prep 每次手工发两条意图；现在由
# NX 在 start 时自动 claim（nav auto + mode mix）、stop 第一步自动 release（nav manual）。
#
# 确认手段（互补，都不改 zl 源码）：
#   1) /robot/router/active_intent 回读——router 接受意图才发布，可读
#      source/priority/command/action；
#   2) 语音——rl_manager 的 _announce_config_intent 对 nav/mode 的 config 意图都会
#      播报（导航自动 / MIX / 手动 / RL），听到即代表 router 已放行。
# 行走模型判据：/robot/state 的 state=6(RL_ACTIVE) 且 active_rl_model 含 walk
# （active_rl_model 由 rl_manager/status.active_model 同步而来）。

interactive_tty() { [[ -t 0 && -t 1 ]]; }

# $1=问题 $2=默认(y|n)；非交互环境按默认值返回
ask_confirm() {
    local prompt="$1" def="${2:-y}" ans=""
    if ! interactive_tty; then
        info "$prompt → 非交互环境，按默认（$def）"
        if [[ "$def" == "y" ]]; then return 0; else return 1; fi
    fi
    read -r -p "$prompt [Y/n] " ans || true
    ans="${ans:-$def}"
    case "$ans" in
        y|Y|yes|YES) return 0 ;;
        *)           return 1 ;;
    esac
}

# 读 /robot/state → ZL_STATE / ZL_STATE_NAME / ZL_ACTIVE_MODEL / ZL_FAULT_REASON
# 返回非零 = 域100 读不到（3588 未起栈 / 桥未起 / DDS 不通）
# QoS 坑：板端 state 发布者是 BEST_EFFORT，而 ros2 topic echo 默认 RELIABLE，
# 二者在 DDS 中不兼容，echo 会永远收不到数据（2026-11-16 实测），
# 导致调用方无限重试看似“卡住”。best_effort 订阅可同时兼容 reliable 发布者。
probe_zl_state() {
    local out=""
    # 显式消息类型避免先等类型发现；保留错误，区分接口缺失与收不到数据。
    local probe_err="$COMBINE_ROOT/logs/tmp/joint_test/state_probe.stderr"
    mkdir -p "$(dirname "$probe_err")"
    out="$(timeout "${NX_PROBE_TIMEOUT}" ros2 topic echo --once --no-daemon --qos-reliability best_effort /robot/state robot_interfaces/msg/RobotState 2>"$probe_err" || true)"
    if [[ -z "$out" ]]; then
        [[ ! -s "$probe_err" ]] || warn "state 探测: $(tail -n 2 "$probe_err" | tr '\n' ' ')" >&2
        return 1
    fi
    ZL_STATE="$(printf '%s\n' "$out" | sed -n 's/^state: //p' | head -1 | tr -d '[:space:]')"
    ZL_STATE_NAME="$(printf '%s\n' "$out" | sed -n 's/^state_name: //p' | head -1 | tr -d '[:space:]')"
    ZL_ACTIVE_MODEL="$(printf '%s\n' "$out" | sed -n 's/^active_rl_model: //p' | head -1 | tr -d '[:space:]')"
    ZL_FAULT_REASON="$(printf '%s\n' "$out" | sed -n 's/^fault_reason: //p' | head -1)"
    ZL_FAULT_ACTIVE="$(printf '%s\n' "$out" | sed -n 's/^fault_active: //p' | head -1 | tr -d '[:space:]')"
    [[ -n "$ZL_STATE" ]]
}

# 发一条 config 意图（不改变运动状态），**只发一次**。
# 每次 ros2 topic pub 都是新的 DDS participant，冷发现 1~3s：-w 1 等匹配到订阅者再发，
# --keep-alive 0.5 让 publisher 多活一会儿，确保这一条真的送出去。
# 不连发：同值 config 意图会让 rl_manager 重复播报语音（导航自动/MIX/遥控），
# 且不提高可靠性（真正不可靠的是跨域回读，见 claim_zl / release_zl）。
# 发送失败时把 stderr 留在 PUB_LAST_ERROR，用于区分“没等到匹配订阅者（桥不在）”与其它错误。
PUB_LAST_ERROR=""
publish_intent() {  # $1=source $2=priority $3=command $4=action
    local src="$1" pri="$2" cmd="$3" act="$4" errf rc=0
    errf="$(mktemp 2>/dev/null || echo "/tmp/nx_ctl_pub.$$")"
    timeout "${NX_PUB_TIMEOUT}" ros2 topic pub --once -w 1 --keep-alive 0.5 \
        /robot/input/intent robot_interfaces/msg/RobotIntent \
        "{source: '$src', intent_type: 'config', command: '$cmd', action: '$act', priority: $pri}" \
        >/dev/null 2>"$errf" || rc=$?
    if (( rc == 124 )); then
        # timeout 杀掉 CLI 时 stderr 只会打印 "publisher's context is invalid"，无诊断价值
        PUB_LAST_ERROR="等待匹配订阅者超时（${NX_PUB_TIMEOUT}s）：域内没发现 /robot/input/intent 订阅者"
    elif (( rc != 0 )); then
        PUB_LAST_ERROR="$(tail -n 2 "$errf" 2>/dev/null | tr '\n' ' ' | cut -c1-200)"
    else
        PUB_LAST_ERROR=""
    fi
    rm -f "$errf" 2>/dev/null || true
    return $rc
}

# 发布一条 config 意图并等待 active_intent 回读匹配；匹配返回 0。
publish_and_match() {  # $1=source $2=priority $3=command $4=action
    local ok=0
    capture_start
    publish_intent "$1" "$2" "$3" "$4" || true
    if [[ -n "$PUB_LAST_ERROR" ]]; then
        warn "  发布告警：$PUB_LAST_ERROR"
    fi
    sleep 2
    if capture_match "$3" "$4"; then ok=1; fi
    capture_stop
    return $((1 - ok))
}

# 意图通道诊断：打印 /robot/input/intent 的发布/订阅者数（跨域是否通）。
intent_link_diag() {
    local raw=""
    raw="$(timeout "${NX_PROBE_TIMEOUT}" ros2 topic info --no-daemon /robot/input/intent 2>/dev/null || true)"
    if [[ -z "$raw" ]]; then
        warn "  诊断：域100 看不到 /robot/input/intent（3588 本体桥未起 / 网络不通）"
        return 0
    fi
    warn "  诊断：$(printf '%s' "$raw" | tr '\n' ' ')"
    return 0
}

# 回读通道诊断：active_intent 是事件型话题，源域（域10）还没发布过时，
# domain_bridge 不会在域100 建对应端点（与 recovery_state/ground_truth 同现象）。
active_intent_diag() {
    local raw=""
    raw="$(timeout "${NX_PROBE_TIMEOUT}" ros2 topic info --no-daemon /robot/router/active_intent 2>/dev/null || true)"
    if [[ -z "$raw" ]]; then
        warn "  回读诊断：域100 无 /robot/router/active_intent 端点（事件型话题，桥尚未建转发是正常现象）"
        return 0
    fi
    warn "  回读诊断：$(printf '%s' "$raw" | tr '\n' ' ')"
    return 0
}

# 本体状态诊断：intent 回读失败时区分「router 直接拒（FAULT）」与「跨域丢了这一条」。
# /robot/state 在 10→100 白名单内，无需上板。注意 active_control_source 在 zl_robot 里
# 恒为空串（从未更新），不能当判据，故不打印。
zl_state_diag() {
    DIAG_STATE=""
    DIAG_FAULT=""
    local out=""
    out="$(timeout "${NX_PROBE_TIMEOUT}" ros2 topic echo --once --no-daemon --qos-reliability best_effort /robot/state 2>/dev/null || true)"
    if [[ -z "$out" ]]; then
        warn "  状态诊断：域100 读不到 /robot/state（板侧栈未起 或桥未转发）"
        return 0
    fi
    local st stn fault reason
    st="$(printf '%s\n' "$out" | sed -n 's/^state: //p' | head -1 | tr -d '[:space:]')"
    stn="$(printf '%s\n' "$out" | sed -n 's/^state_name: //p' | head -1 | tr -d '[:space:]')"
    fault="$(printf '%s\n' "$out" | sed -n 's/^fault_active: //p' | head -1 | tr -d '[:space:]')"
    reason="$(printf '%s\n' "$out" | sed -n 's/^fault_reason: //p' | head -1)"
    DIAG_STATE="$st"
    DIAG_FAULT="$fault"
    warn "  状态诊断：state=${st:-?}${stn:+($stn)} fault_active=${fault:-?}${reason:+ reason=$reason}"
    if [[ "$fault" == "true" || "${st:-}" == "10" ]]; then
        warn "  → 本体处于 FAULT：router 会拒绝除 status/damp、reset/reset_fault 外的所有意图"
        warn "  → 处理：先停 NX 链路（stop --no-release），上板 board_ctl.sh reset 解除故障后重试"
    fi
    return 0
}

# ── active_intent 捕获（事件型话题，必须“先订阅、后发送”）──
# /robot/router/active_intent 只在 router 接受一条意图时发布一次，且不是 transient_local；
# 发送之后才起 echo --once 会错过那条消息，表现为“语音已经响了但回读失败、于是重复发”
# （2026-11-03 实测）。故：发送前后台起 echo（PYTHONUNBUFFERED 实时落盘），发送后从文件匹配。
capture_start() {
    CAP_FILE="$COMBINE_ROOT/logs/tmp/nx_ctl_active_intent.$$"
    mkdir -p "$(dirname "$CAP_FILE")" 2>/dev/null || true
    : > "$CAP_FILE"
    PYTHONUNBUFFERED=1 timeout "${NX_CAPTURE_TIMEOUT}" \
        ros2 topic echo --no-daemon /robot/router/active_intent \
        > "$CAP_FILE" 2>/dev/null &
    CAP_PID=$!
    sleep "${NX_CAPTURE_SETTLE}"
}

capture_stop() {
    if [[ -n "${CAP_PID:-}" ]]; then
        kill "$CAP_PID" 2>/dev/null || true
        wait "$CAP_PID" 2>/dev/null || true
        CAP_PID=""
    fi
    if [[ -n "${CAP_FILE:-}" ]]; then
        rm -f "$CAP_FILE" 2>/dev/null || true
        CAP_FILE=""
    fi
}

# $1=command $2=action：捕获文件中是否出现过该组合
capture_match() {
    local f="${CAP_FILE:-}"
    if [[ -z "$f" || ! -f "$f" ]]; then
        return 1
    fi
    awk -v cmd="$1" -v act="$2" '
        /^command:/ { c=$2 }
        /^action:/  { if (c == cmd && $2 == act) ok=1 }
        END { exit !ok }' "$f" 2>/dev/null
}

# ① 3588 就绪 gate：要求 zl 栈在线且已由手柄进入行走模型。
# 返回 0=通过/跳过，1=用户中止或 FAULT（start 应停止）。
walk_ready_gate() {
    local started=$SECONDS ans="" guided=0
    info "① 检查 3588 状态：要求已用手柄进入行走模型（state=RL_ACTIVE + model 含 walk）"
    while :; do
        if probe_zl_state; then
            if [[ "$ZL_STATE" == "6" && "$ZL_ACTIVE_MODEL" == *walk* && "$ZL_FAULT_ACTIVE" == "false" ]]; then
                info "  ✔ 3588 已进入行走模型：state=$ZL_STATE_NAME active_model=$ZL_ACTIVE_MODEL"
                return 0
            fi
            case "$ZL_STATE" in
                10) err "  state=FAULT（${ZL_FAULT_REASON:-原因未知}）→ 先在板端解除故障" ;;
                11) warn "  state=DAMP（阻尼）→ 手柄 ready(A) 后 walk(B)" ;;
                0|1) warn "  state=$ZL_STATE_NAME（板端仍在启动，等 IMU/模型加载）" ;;
                2|3|4|5|9) warn "  state=$ZL_STATE_NAME（尚未进入行走模型）" ;;
                7|8) warn "  state=$ZL_STATE_NAME（规则控制器）→ 手柄切回 RL 行走" ;;
                *)  warn "  state=${ZL_STATE:-?} ${ZL_STATE_NAME:-}（未进入行走模型）" ;;
            esac
            if [[ -n "$ZL_ACTIVE_MODEL" ]]; then
                info "  当前模型：$ZL_ACTIVE_MODEL"
            fi
        else
            err "  域100 尚未收到 /robot/state：需区分板端、桥、DDS 发现及消息接口，不能据此认定主控未启动"
        fi
        if [[ $guided -eq 0 ]]; then
            echo ""
            echo "  请在 3588 上完成（做完回来自动重测）："
            echo "    1) 先检查 systemctl status zl_robot.service；不要重复启动已有主控"
            echo "    2) 等 /robot/state 出现（IMU 就绪约 10~60s）"
            echo "    3) 手柄：A=ready 起立 → B=walk 进入行走模型"
            echo ""
            guided=1
        fi
        if interactive_tty; then
            read -r -t "$NX_GATE_POLL" -p "  [回车=立即重测  s=跳过检查  q=中止启动] " ans || true
            case "$ans" in
                q|Q) err "已中止启动（未动任何组件）"; return 1 ;;
                s|S) warn "已跳过 3588 gate（后续可能收不到本体反馈）"; return 0 ;;
            esac
        else
            if (( SECONDS - started >= NX_GATE_TIMEOUT )); then
                err "gate 等待超时（${NX_GATE_TIMEOUT}s），取消启动，未确认状态不自动放行"
                return 1
            fi
            sleep "$NX_GATE_POLL"
        fi
    done
}

# ② claim：按需下发 nav auto / mode mix（接管本体）。失败返回非 0，调用方自行决定是否继续。
# $1 = both|nav|mix（默认 both）：只发需要的项，确认与语音提示口径随之收窄。
claim_zl() {
    local want="${1:-both}" source="${NX_CLAIM_SOURCE}" pri="" want_nav=0 want_mix=0
    local nav_ok=0 mix_ok=0 voice="" hints="" what=""
    case "$want" in
        both) want_nav=1; want_mix=1; voice="导航自动 + MIX"; hints="导航自动（nav/auto）、MIX（mode/mix）" ;;
        nav)  want_nav=1;              voice="导航自动";        hints="导航自动（nav/auto）" ;;
        mix)  want_mix=1;              voice="MIX";             hints="MIX（mode/mix）" ;;
        *)    err "claim_zl 参数非法: $want（取 both|nav|mix）"; return 1 ;;
    esac
    case "$source" in
        teleop) pri=0 ;;
        api)    pri="${NX_CLAIM_PRIORITY}" ;;
        *)      err "NX_CLAIM_SOURCE 仅支持 teleop|api（当前：$source）"; return 1 ;;
    esac
    if (( want_nav && want_mix )); then what="nav/auto + mode/mix"
    elif (( want_nav )); then what="nav/auto（不发 mode/mix，保留当前控制模式）"
    else what="mode/mix（不发 nav/auto，本体保持 manual 由手柄调速）"; fi
    info "② claim：$what（source=$source priority=$pri）"
    info "   与板端 board_ctl.sh prep 的 teleop(0) 同口径；bridge 会跟随本会话优先级。"
    if (( ! want_nav && want_mix )); then
        info "   MIX 只覆盖头部：人控走路时脑可转头，肢体仍由 RL/手柄决定。"
    fi

    # 只发一次，不做重发：回读不可靠时重发只会多播几遍语音，不提高可靠性。
    # 两条连着发（与 board_ctl prep 一致），再统一等 3s 让桥建转发、消息到达。
    capture_start
    if (( want_nav )); then
        publish_intent "$source" "$pri" nav auto || true
        sleep 2
    fi
    if (( want_mix )); then
        publish_intent "$source" "$pri" mode mix || true
        sleep 3
    fi
    if (( want_nav )) && capture_match nav auto; then nav_ok=1; fi
    if (( want_mix )) && capture_match mode mix; then mix_ok=1; fi
    capture_stop

    if (( want_nav )) && [[ $nav_ok -eq 1 ]]; then
        info "   ✔ 话题确认：active_intent = nav/auto"
    fi
    if (( want_mix )) && [[ $mix_ok -eq 1 ]]; then
        info "   ✔ 话题确认：active_intent = mode/mix"
    fi

    local ok=1
    if (( want_nav )) && [[ $nav_ok -eq 0 ]]; then ok=0; fi
    if (( want_mix )) && [[ $mix_ok -eq 0 ]]; then ok=0; fi

    if (( ok == 0 )); then
        intent_link_diag
        active_intent_diag
        zl_state_diag
    fi

    if (( ok == 1 )); then
        if (( want_nav && want_mix )); then
            info "   预期听到两声语音：$voice（听到即确认 router 已放行）"
        else
            info "   预期听到一声语音：$voice（听到即确认 router 已放行）"
        fi
        return 0
    fi
    warn "   话题回读未全部确认（router 未就绪或意图被覆盖），改用语音判断"
    if ! interactive_tty; then
        warn "   非交互环境无法做语音确认：按“未确认”处理（需强制放行设 NX_ASSUME_CONFIRMED=1）"
        if [[ "${NX_ASSUME_CONFIRMED:-0}" == "1" ]]; then
            info "   NX_ASSUME_CONFIRMED=1：按已确认继续"
            return 0
        fi
        return 1
    fi
    echo "   预期语音提示：$hints"
    if ask_confirm "   是否听到上述语音提示？" y; then
        info "   按语音确认：claim 已生效"
        return 0
    fi
    warn "   未确认：可能是 state=FAULT / router 未就绪 / 会话已被更高优先级锁存"
    return 1
}

# release：默认只切 nav/manual（MIX 保留，与 board_ctl nav-manual 默认一致）。
# 必须在停 brain/bridge 之前发——意图要经 3588 的桥才能到本体。
release_zl() {
    local with_rl="${1:-${NX_RELEASE_WITH_RL}}" source="${NX_RELEASE_SOURCE}" pri=""
    local voice="遥控模式"
    case "$source" in
        teleop) pri=0 ;;
        api)    pri="${NX_RELEASE_PRIORITY}" ;;
        *)      err "NX_RELEASE_SOURCE 仅支持 teleop|api（当前：$source）"; return 1 ;;
    esac
    if [[ "$with_rl" == "1" ]]; then voice="遥控模式 + 模型模式"; fi
    info "release：nav/manual（source=$source priority=$pri）"

    # 只发一次 + 一次短回读。active_intent 是事件型话题、跨域回读不可靠，
    # 回读不到不代表没送达：改由语音确认（与 claim 同口径），不重发、不阻塞 stop。
    capture_start
    publish_intent "$source" "$pri" nav manual || true
    local ok=0
    if [[ -z "$PUB_LAST_ERROR" ]]; then
        sleep 2
        if capture_match nav manual; then ok=1; fi
    fi
    if [[ "$with_rl" == "1" ]]; then
        publish_intent "$source" "$pri" mode rl || true
    fi
    capture_stop

    if [[ $ok -eq 1 ]]; then
        info "  ✔ 已交还（active_intent = nav/manual）"
        return 0
    fi
    if [[ -n "$PUB_LAST_ERROR" ]]; then
        warn "  $PUB_LAST_ERROR"
        warn "  兜底：bash ~/robotcup_exp/board_ctl.sh nav-manual"
        return 1
    fi

    # 已送出但回读不到：语音确认（本体切 nav/manual 时会播报一次）
    info "  已发送 nav/manual；active_intent 为事件型话题，跨域回读可能丢一条"
    if ! interactive_tty; then
        warn "  非交互环境无法语音确认：按“未确认”返回"
        return 1
    fi
    if ask_confirm "  是否听到「$voice」语音？" y; then
        info "  ✔ 已交还（语音确认）"
        return 0
    fi
    warn "  未确认交还：本体可能仍在 nav auto（手柄速度会被忽略）"
    warn "    复核：3588 上 grep 'nav mode switched to' ~/robotcup_exp/zl_robot/logs/*/zl_robot.log | tail -1"
    warn "    兜底：bash ~/robotcup_exp/board_ctl.sh nav-manual"
    return 1
}

# teleop 模式的交还兜底：静默发一次 nav/manual。
# 不走 release_zl 的原因：本模式 start 未接管，本体通常已在 manual，rl_manager 对同值
# nav 切换静默忽略（既不产生 active_intent 回读也不播语音），按 release_zl 的口径会误报
# “未确认交还”。这里只保证「中途 claim 过 → 停 brain 后不会留在 nav auto」。
nudge_manual_nav() {
    case "$NX_RELEASE_SOURCE" in
        teleop) publish_intent teleop 0 nav manual || true ;;
        api)    publish_intent api "$NX_RELEASE_PRIORITY" nav manual || true ;;
        *)      return 0 ;;
    esac
    if [[ -n "$PUB_LAST_ERROR" ]]; then
        warn "  nav/manual 兜底发送失败：$PUB_LAST_ERROR"
        warn "  兜底：bash ~/robotcup_exp/board_ctl.sh nav-manual"
    else
        info "  已发送 nav/manual 兜底（本体已 manual 时同值忽略，不产生语音）"
    fi
    return 0
}

# ── 启动 supplement bridge ──
# 部署约定（domain_bridge_supplement.yaml 头注）：板子+NX 拓扑下该桥运行在 3588 侧，
# NX 不重复转发（2026-10-16 实测：nx_ctl 盲目拉起后与板子侧 47229 形成双实例）。
# 故先探测板子侧转发是否在场（域100 的 nav_all 有 publisher 即证据）；
# 仅在板子侧没拉（如单机/同机形态）时才在本机兑底拉起。
# 组件启动轮询：先检查再等待，超时只返回失败，不绕过后续状态/消息验收。
# 这里只检查启动条件；相机出流与 Brain 参数仍由 Fleet 后检确认。
wait_start_condition() {
    local budget="$1" started=$SECONDS
    shift
    while true; do
        if "$@"; then return 0; fi
        if (( SECONDS - started >= budget )); then return 1; fi
        sleep 0.2
    done
}

startup_log_ready() {
    local pattern="$1" log="$2" marker="$3"
    pgrep -f "$pattern" >/dev/null 2>&1 && grep -qE "$marker" "$log" 2>/dev/null
}

start_supplement_bridge() {
    if pgrep -f "[d]omain_bridge_supplement" >/dev/null 2>&1; then
        info "supplement bridge 已在运行"
        return 0
    fi

    # 板子侧转发探测：nav_all 在域100 有发布者 = 3588 侧桥在工作
    # 注意：|| true 必须在管道末尾（command substitution 内部的 || true 不能防护 pipefail）
    local nav_pub
    nav_pub=$( timeout 6 ros2 topic info /robot/imu/nav_all --no-daemon 2>/dev/null \
        | grep 'Publisher count:' | awk '{print $3}' || true)
    if [[ "${nav_pub:-0}" -gt 0 ]]; then
        info "supplement 转发已由板子侧承担（域100 nav_all 有发布者），NX 不重复拉起"
        return 0
    fi

    info "板子侧无 supplement 转发，NX 兑底拉起..."
    setsid nohup "$DOMAIN_BRIDGE" "$SUPPLEMENT_YAML" > /tmp/supplement_bridge.log 2>&1 < /dev/null &
    wait_start_condition 10 pgrep -f "[d]omain_bridge_supplement" >/dev/null || true

    if pgrep -f "[d]omain_bridge_supplement" >/dev/null 2>&1; then
        info "supplement bridge 启动成功 (PID: $( { pgrep -f '[d]omain_bridge_supplement' || true; } | head -1))"
    else
        err "supplement bridge 启动失败，检查日志: /tmp/supplement_bridge.log"
        return 1
    fi
}

# ── 桥工作区已退役：只做旧进程残留检查 ──
start_brain_zl_bridge() {
    # 2026-11-03：bridge_node / goal_pose_synth / ball_type_adapter 全部并入 brain_node，
    # 源码与工作区已从工程删除；这里不再启动任何东西，只拦住旧进程以免双发。
    if pgrep -f "[b]rain_zl_bridge_node" >/dev/null 2>&1; then
        err "检测到旧 brain_zl_bridge_node 在运行：会与 brain 内 I/O 双发指令"
        err "  先执行: pkill -f brain_zl_bridge_node  后再启动"
        return 1
    fi
    if pgrep -f "[b]all_type_adapter|[g]oal_pose_synth" >/dev/null 2>&1; then
        err "检测到旧适配节点（ball_type_adapter / goal_pose_synth）在运行：已并入 brain，需先杀掉"
        return 1
    fi
    info "zl 适配全部在 brain_node 内（I/O / 门位姿合成 / 球类型转换），无桥工作区可启"
    return 0
}

# 只起球检测类型转换节点（不依赖 bridge_node / brain）：ball 调试模式专用。
# 链路：vision /soccer/ball（vision_interface/Ball）→ 本节点 →
#       /soccer/ball_robot（robot_interfaces/Ball）→ 3588 本体桥 remap → 域10。
start_ball_adapter() {
    # 2026-11-03：实现已迁到 brain 包（ros2 run brain ball_fwd_node）。
    # 比赛链路由 brain_node 内的 BallFwd 完成；本函数只服务 ball 调试模式（不起 brain）。
    if pgrep -f "[b]all_fwd_node" >/dev/null 2>&1; then
        info "ball_fwd_node 已在运行"
        return 0
    fi
    info "启动 ball_fwd_node（vision_interface/Ball → robot_interfaces/Ball）..."
    ( cd "$COMBINE_ROOT" && \
      setsid nohup ros2 run brain ball_fwd_node > /tmp/ball_fwd.log 2>&1 < /dev/null & )
    wait_start_condition 10 pgrep -f "[/]ball_fwd_node( |$)" >/dev/null || true
    if pgrep -f "[b]all_fwd_node" >/dev/null 2>&1; then
        info "ball_fwd_node 启动成功"
        return 0
    fi
    err "ball_fwd_node 启动失败，检查日志: /tmp/ball_fwd.log"
    return 1
}

# ── 启动相机驱动（RealSense）──
# 列出 Intel RealSense(8086) 对应的 USB 设备节点（/dev/bus/usb/BBB/DDD）。
# 只读 /sys，不依赖 lsusb；相机未插时无输出。
realsense_usb_nodes() {
    local d vid bus dev
    for d in /sys/bus/usb/devices/*; do
        [[ -r "$d/idVendor" ]] || continue
        vid=$(cat "$d/idVendor" 2>/dev/null) || continue
        [[ "$vid" == "8086" ]] || continue
        # 排同厂商的非相机 USB 设备：能读到 product 名时要求含 RealSense
        if [[ -r "$d/product" ]] && ! grep -qi "realsense" "$d/product" 2>/dev/null; then
            continue
        fi
        bus=$(cat "$d/busnum" 2>/dev/null) || continue
        dev=$(cat "$d/devnum" 2>/dev/null) || continue
        if [[ -n "$bus" && -n "$dev" ]]; then
            printf '/dev/bus/usb/%03d/%03d\n' "$bus" "$dev"
        fi
    done
}

# 2026-10-16 实测：相机驱动独立于 vision launch，此前不在本脚本内（现场手动拉起，
# 挂掉后 vision 图像回调不触发、t_eye2foot 静默无输出）。话题命名与 vision.yaml
# 的 d-robotics/realsense 段一致（/camera/camera/...）。
# 2026-10-20 实测：D455 首次 open 设备节点会触发一次 USB 掉线重枚举（空闲时不掉），
# realsense2_camera_node 首轮 probe 常失败、每 10s 重试一轮；原实现 sleep 8 后只判
# 一次进程，会把「还在重试」误判为启动失败。改为轮询最多 90s，以日志出现
# "RealSense Node Is Up!" 为就绪判据。
# 2026-10-20 实测：D455 在当前 USB 链路余量下，裸启动会在 UVC 初始化时报
# VIDIOC_S_FMT EIO / UVCIOC_CTRL_QUERY Protocol error 并反复 USB 重枚举（110s 内
# 11 次）。用 strace 拉长 openat/ioctl 间隔即可稳定出流；-o /dev/null 保留节流
# 效果且不落盘。换原装短线/直插 USB3 口后可用 RS_STRACE=0 去掉这层 workaround。
# 按本轮独立进程组判断：启动器仍存活时包括 source/setup、launch 和设备初始化。
# 就绪日志必须来自本轮，且同一进程组中相机节点仍存活。
camera_wait_ready() {
    local camera_pid="$1" camera_budget="$2" camera_log="$3" camera_first_line="$4"
    local camera_waited=0 camera_started=$SECONDS camera_interval="${CAM_WAIT_POLL_SEC:-1}"
    [[ "$camera_interval" =~ ^[1-9][0-9]*$ ]] || camera_interval=1
    while true; do
        camera_waited=$((SECONDS-camera_started))
        if ! kill -0 "$camera_pid" 2>/dev/null; then
            warn "相机启动器已退出（等待 ${camera_waited}s）"
            return 1
        fi
        if tail -n "+$camera_first_line" "$camera_log" 2>/dev/null | grep -q 'RealSense Node Is Up!' && \
           ps -eo pgid=,stat=,args= | awk -v id="$camera_pid" \
             '$1 == id && $2 !~ /^Z/ && $0 ~ /[r]ealsense2_camera_node/ {found=1} END {exit !found}'; then
            info "相机节点已就绪（等待 ${camera_waited}s）"
            return 0
        fi
        (( camera_waited >= camera_budget )) && break
        if (( camera_waited % 5 == 0 )); then
            info "相机环境加载或节点初始化中... ${camera_waited}s"
        fi
        local camera_step=$camera_interval
        (( camera_step > camera_budget-camera_waited )) && camera_step=$((camera_budget-camera_waited))
        sleep "$camera_step"
    done
    warn "相机启动超时（${camera_budget}s）"
    return 1
}

# 只清理本轮 setsid 创建的进程组，避免终止其他会话启动的相机。
camera_stop_attempt() {
    local camera_pid="$1"
    # 即便启动器已退出，组内可能仍有它派生的进程。
    if ps -eo pgid= | awk -v id="$camera_pid" '$1 == id {found=1} END {exit !found}'; then
        kill -TERM -- "-$camera_pid" 2>/dev/null || true
        sleep 2
        kill -KILL -- "-$camera_pid" 2>/dev/null || true
    elif kill -0 "$camera_pid" 2>/dev/null; then
        warn "相机启动器进程组不匹配，跳过清理和等待；请检查残留进程 PID=$camera_pid"
        return 1
    fi
    wait "$camera_pid" 2>/dev/null || true
}

start_camera() {
    if pgrep -f "[r]ealsense2_camera_node" >/dev/null 2>&1; then
        info "相机驱动已在运行"
        return 0
    fi

    # RS_STRACE 三态归一化：非法值按 auto，避免一次笔误让相机裸跑且无提示
    case "$RS_STRACE" in
        1|0|auto) ;;
        *) warn "RS_STRACE 取值非法（$RS_STRACE），按 auto 处理"; RS_STRACE=auto ;;
    esac

    # RSUSB 专用驱动环境（Jetson 缺 IIO 内核驱动时靠它出 IMU / 稳定出流）。
    # 2026-11-11 实测：在本 shell 里 source 会污染后续 vision/brain 的
    # AMENT_PREFIX_PATH / LD_LIBRARY_PATH —— brain_node 链到 RS 工作区里的旧
    # robot_interfaces，启动即报 undefined symbol ...get_message_type_support_handle<
    # robot_interfaces::msg::Ball_>，exit 127。故只把它塞进相机子进程（bash -c），
    # 父 shell 环境保持干净，vision/brain 仍用本仓构建的接口包。
    local rs_setup="${RS_WS_SETUP:-}"
    if [[ -n "$rs_setup" && ! -f "$rs_setup" ]]; then
        warn "未找到 RSUSB 驱动环境: $rs_setup（Jetson 缺 IIO 内核驱动时 IMU 不可用；彩色/深度不受影响）"
        rs_setup=""
    elif [[ -n "$rs_setup" ]]; then
        info "相机子进程将加载 RSUSB 驱动环境: $rs_setup（不影响 brain/vision）"
    fi

    # ── RSUSB 权限自检：缺 udev 规则时直接拦下，不要让用户白等 3 分钟 ──
    if [[ -n "$rs_setup" && "${CAM_RSUSB_GUARD:-1}" == "1" ]]; then
        local nodes=() n bad=0
        while IFS= read -r n; do nodes+=("$n"); done < <(realsense_usb_nodes)
        if (( ${#nodes[@]} == 0 )); then
            info "USB 权限自检：未检测到 Intel RealSense(8086) 设备（相机未插？跳过自检）"
        else
            for n in "${nodes[@]}"; do
                [[ -w "$n" ]] || bad=1
            done
            if (( bad == 0 )); then
                info "USB 权限自检通过：${nodes[*]} 当前用户可写"
            else
                warn "USB 权限自检失败：${nodes[*]} 当前用户不可写（RSUSB/libusb 需写权限）"
                warn "  修法：sudo bash $COMBINE_ROOT/scripts/joint_test/install_rs_udev.sh（一次即可）"
                if [[ "${CAM_RSUSB_FALLBACK:-1}" == "1" ]]; then
                    warn "  本次自动回退到 apt 版 realsense2_camera（v4l2，可用但无相机 IMU）"
                    rs_setup=""
                else
                    warn "  CAM_RSUSB_FALLBACK=0：仍按 RSUSB 启，预计报 RS2_USB_STATUS_ACCESS"
                fi
            fi
        fi
    fi

    export ROS_DOMAIN_ID=100
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

    # rs_launch 参数：基础四项固定，其余按 CAM_* 开关拼装（逐项可回退）
    local rs_args=(
        align_depth.enable:=true
        enable_sync:=true
        rgb_camera.color_profile:=640x480x30
        depth_module.depth_profile:=640x480x30
        "depth_module.emitter_enabled:=${CAM_EMITTER}"
    )
    if [[ "$CAM_IMU" == "1" ]]; then
        rs_args+=( enable_accel:=true enable_gyro:=true unite_imu_method:=2 )
    else
        rs_args+=( enable_accel:=false enable_gyro:=false )
    fi
    if [[ "$CAM_GLOBAL_TIME" == "1" ]]; then
        rs_args+=( depth_module.global_time_enabled:=true
                   rgb_camera.global_time_enabled:=true )
        # motion 模块只在 IMU 开着时才存在，否则该参数无对应 sensor
        if [[ "$CAM_IMU" == "1" ]]; then
            rs_args+=( motion_module.global_time_enabled:=true )
        fi
    fi
    if [[ "$CAM_INITIAL_RESET" == "1" ]]; then
        rs_args+=( initial_reset:=true )
    fi

    info "启动 RealSense 相机驱动（640x480@30，aligned depth，emitter=${CAM_EMITTER}，imu=${CAM_IMU}，global_time=${CAM_GLOBAL_TIME}，initial_reset=${CAM_INITIAL_RESET}）..."

    # 最小参数集（安全模式）：回到旧脚本的四项，去掉全部新开关，用于最后一轮兜底。
    # 新参数（emitter/IMU/global_time/initial_reset）若在特定固件/USB 状态下不兼容，
    # 这一轮仍能出流，至少不断视觉链路。
    local safe_args=(
        align_depth.enable:=true
        enable_sync:=true
        rgb_camera.color_profile:=640x480x30
        depth_module.depth_profile:=640x480x30
    )

    # 轮次编排（mode=bare|strace / set=full|safe / 预算秒）：
    #   auto: 裸启动 60s → strace 90s → strace+最小参数 90s
    #   1   : strace 90s → strace+最小参数 90s
    #   0   : 裸启动 90s → 裸启动+最小参数 90s
    # 2026-11-12 现场日志：首轮只给 30s 就 pkill 时，第二轮常 5s 内就退出（重枚举
    # 周期约 10s，30s 正卡在恢复中途，端点未回收就重开直接 EIO）。故首轮预算
    # 提到 60s，失败后多等 5s 再重拉，并加一轮最小参数全回退。
    local modes=() sets=() budgets=()
    case "$RS_STRACE" in
        0) modes=(bare bare);       sets=(full safe); budgets=(90 90) ;;
        1) modes=(strace strace);   sets=(full safe); budgets=(90 90) ;;
        *) modes=(bare strace strace); sets=(full full safe); budgets=(60 90 90) ;;
    esac

    : > /tmp/camera.log 2>/dev/null || true
    local i=0 n=${#modes[@]}
    while (( i < n )); do
        local mode="${modes[$i]}" set_name="${sets[$i]}" budget="${budgets[$i]}"
        i=$((i + 1))
        local rs_prefix=() rs_tag="" rs_use=("${rs_args[@]}")
        if [[ "$mode" == "strace" ]]; then
            # 优先系统 strace；离线安装在用户目录时无需依赖交互 shell 的 PATH。
            local strace_bin
            strace_bin=$(command -v strace || true)
            if [[ -z "$strace_bin" && -x "$HOME/.local/bin/strace" ]]; then
                strace_bin="$HOME/.local/bin/strace"
            fi
            if [[ -z "$strace_bin" ]]; then
                warn "未找到 strace；请安装系统包或放置可执行文件到 ~/.local/bin/strace"
                continue
            fi
            rs_prefix=("$strace_bin" -f -e trace=openat,ioctl -o /dev/null)
            rs_tag="，strace 节流"
        fi
        if [[ "$set_name" == "safe" ]]; then
            rs_use=("${safe_args[@]}")
            rs_tag="${rs_tag}，最小参数"
        fi

        local camera_first_line
        camera_first_line=$(( $(wc -l < /tmp/camera.log) + 1 ))
        echo "===== 第 ${i}/${n} 轮（${mode}/${set_name}，预算 ${budget}s，$(date '+%F %T')）参数: ${rs_use[*]} =====" >> /tmp/camera.log
        if (( i > 1 )); then
            info "相机重试 ${i}/${n}：${mode}/${set_name}，预算 ${budget}s"
        fi

        # 用 bash -c 包裹：RSUSB 的 AMENT_PREFIX_PATH/LD_LIBRARY_PATH 只存在于
        # 相机子进程；source 后立即把域/RMW/CYCLONEDDS_URI 复位，防被 RS 工作区覆盖。
        setsid nohup "${rs_prefix[@]}" bash -c '
            set +u
            if [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi
            if [ -n "$1" ] && [ -f "$1" ]; then source "$1"; fi
            export ROS_DOMAIN_ID=100
            export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
            if [ -n "$2" ]; then export CYCLONEDDS_URI="$2"; fi
            shift 2
            exec "$@"
        ' _ "$rs_setup" "${CYCLONEDDS_URI:-}" \
            ros2 launch realsense2_camera rs_launch.py "${rs_use[@]}" \
            >> /tmp/camera.log 2>&1 < /dev/null &

        local camera_pid=$!
        if camera_wait_ready "$camera_pid" "$budget" /tmp/camera.log "$camera_first_line"; then
            info "相机驱动启动成功（第 ${i}/${n} 轮 ${mode}/${set_name}${rs_tag}，日志: /tmp/camera.log）"
            return 0
        fi
        # 只收回本轮进程组，等待退出后再重试。
        camera_stop_attempt "$camera_pid"
        if (( i >= n )); then
            break
        fi
        # 放开设备后必须留时间给 USB 端点回收；2s 不够，下一轮常立刻报 EIO 退出
        sleep 5
    done

    warn "相机启动失败（已尝试 ${n} 轮），最近日志："
    tail -20 /tmp/camera.log 2>/dev/null | sed 's/^/    /' || true
    warn "排查：dmesg | tail -30 看是否 USB 掉线/重枚举；换原装短线或直插 USB3 口后再试（RS_STRACE=0）"
    if grep -q "RS2_USB_STATUS_ACCESS\|failed to set power state" /tmp/camera.log 2>/dev/null; then
        warn "日志含 USB 权限/供电错误：先跑 sudo bash $COMBINE_ROOT/scripts/joint_test/install_rs_udev.sh"
    fi
}

# ── 启动 vision ──
# 2026-10-22 实测：show_det / show_seg 会触发 vision_node 的 cv::imshow，OpenCV 首次
# 建窗口需初始化 GTK 后端。SSH 会话（无 DISPLAY / WAYLAND_DISPLAY）下直接抛
# cv::Exception 并 abort（exit code -6），日志报 "Can't initialize GTK backend"，
# 表现为 vision 启动即死。故默认关闭可视化；确需在 NX 本地桌面看检测框时用
# VISION_SHOW=1 启动（纯 SSH 场景还得 ssh -X 或先把 DISPLAY 指到桌面会话）。
start_vision() {
    if pgrep -f "[v]ision_node" >/dev/null 2>&1; then
        info "vision 已在运行"
        return 0
    fi

    # 注意：vision 的 launch.py 未声明 real_robot 参数（传入会被静默忽略，接口文档
    # §3-P3）；实机话题配置走包默认 vision.yaml / vision_local.yaml，无需传参。
    # save_data:=false 覆盖 launch 默认的 true（默认每秒存 2 帧图像，长跑会写满 盘）。
    # vision.yaml 的模型路径为 ./src/vision/model/...（相对 robocup_demo 根目录），
    # 必须在子 shell 中 cd 到该目录再拉起，否则模型加载失败。
    local show_args=()
    if [[ "${VISION_SHOW:-0}" == "1" ]]; then
        if [[ -n "${DISPLAY:-}" || -n "${WAYLAND_DISPLAY:-}" ]]; then
            show_args=(show_det:=true)
        else
            warn "VISION_SHOW=1 但无 DISPLAY/WAYLAND_DISPLAY，已跳过 imshow（否则 GTK 初始化崩溃）"
        fi
    fi

    # 数据留存开关（默认关，避免长跑写满盘）：
    #   VISION_SAVE_DATA=1  把采集帧存到 ~/Workspace/vision_log/<时间串>/，
    #                       含 color_<stamp>.jpg / pose_<stamp>.yaml / vision_local.yaml 快照。
    #   VISION_SAVE_FPS     每秒存几帧（默认 5；launch 默认 2 对失败段采样太稀）。
    #   VISION_SAVE_DEPTH=1 同时存深度 png（定位只用像素射线，一般不需要）。
    # 静止时是否存帧由 vision.yaml 的 misc.save_data_nonstationary 控制（默认 true =
    # 只在头动时存，静止看标记的关键段会漏帧，定位复盘建议改 false）。
    local save_args=( save_data:=false )
    if [[ "${VISION_SAVE_DATA:-0}" == "1" ]]; then
        # launch 的覆盖值会被 rcl 按 YAML 推断类型，bool 参数必须传 true/false
        # 字面量（传 "0"/"1" 会推断成 int 而报类型不匹配）。
        local depth_arg="false"
        if [[ "${VISION_SAVE_DEPTH:-0}" == "1" ]]; then depth_arg="true"; fi
        save_args=( save_data:=true save_depth:="${depth_arg}" save_fps:="${VISION_SAVE_FPS:-5}" )
        info "vision 数据留存已开：save_fps=${VISION_SAVE_FPS:-5} save_depth=${depth_arg}"
    fi

    info "启动 vision..."
    # 带框图像发布（误检排查）：与 show_det 解耦，无需 DISPLAY。
    local det_img_args=( publish_det_img:=false )
    if [[ "${VISION_DET_IMG:-0}" == "1" ]]; then
        det_img_args=( publish_det_img:=true
            publish_det_img_fps:="${VISION_DET_IMG_FPS:-15}"
            publish_det_img_quality:="${VISION_DET_IMG_QUALITY:-70}"
            publish_det_img_scale:="${VISION_DET_IMG_SCALE:-1.0}" )
        info "误检排查带框图像已开：/soccer/debug/detection_img（~${VISION_DET_IMG_FPS:-15} fps，q${VISION_DET_IMG_QUALITY:-70}，scale ${VISION_DET_IMG_SCALE:-1.0}）"
    fi

    # stdbuf：让子进程 stdout 变行缓冲。否则进程被 kill 时 std::cout 缓冲随进程丢失，
    # /tmp/vision.log 里只剩 stderr（2026-10-28 实测：整轮日志中 "objects segmented" /
    # "create sub for segmentor" / "seg: p_eye2foot" 一行都查不到，无法判断线段链路）。
    ( cd "$COMBINE_ROOT" && \
      setsid nohup stdbuf -oL -eL ros2 launch vision launch.py "${show_args[@]}" "${save_args[@]}" "${det_img_args[@]}" > /tmp/vision.log 2>&1 < /dev/null & )
    wait_start_condition 20 pgrep -f "[/]vision_node( |$)" >/dev/null || true

    if pgrep -f "[v]ision_node" >/dev/null 2>&1; then
        info "vision 启动成功"
    elif grep -q "Can't initialize GTK backend" /tmp/vision.log 2>/dev/null; then
        err "vision 启动失败：无可用图形后端（show_det 需 DISPLAY）。去掉 VISION_SHOW 后重启"
    else
        warn "vision 启动失败（可能无相机），检查日志: /tmp/vision.log"
    fi
}

# ── 启动 brain ──
start_brain() {
    if pgrep -f "[b]rain_node" >/dev/null 2>&1; then
        info "brain 已在运行"
        local live_speed
        live_speed=$(speed_profile_from_live)
        if [[ "$SPEED_PROFILE" != config && -n "$live_speed" && "$live_speed" != "$SPEED_PROFILE" ]]; then
            warn "请求速度档位=$SPEED_PROFILE，运行中速度上限对应=$live_speed；需 restart-brain 才能切换"
        fi
        local live_odom
        live_odom=$(odom_source_from_live)
        if [[ -n "$live_odom" && "$live_odom" != "$ODOM_SOURCE" ]]; then
            warn "请求里程计=$ODOM_SOURCE，运行中=$live_odom；需 restart-brain 才能切换"
        fi
        # 身份只在 launch 时生效（UDP 单播端口与行为树 player_role 都在初始化时定下），
        # 已在运行时再传新身份/开关不会自动应用，必须重启 brain。
        if (( IDENTITY_SPECIFIED == 1 )); then
            warn "本次指定的身份（${IDENTITY_ARGS[*]}）不会生效：brain 未重启"
            warn "如需切换: bash $0 restart-brain ${IDENTITY_ARGS[*]}"
        fi
        local live_ak
        live_ak=$(auto_kick_from_param)
        if [[ -n "$live_ak" && "$live_ak" != "$AUTO_VISUAL_KICK" ]]; then
            warn "视觉踢本次设置=$(auto_kick_label "$AUTO_VISUAL_KICK") 与运行中=$(auto_kick_label "$live_ak") 不一致：需 bash $0 restart-brain 生效"
        fi
        local live_av
        live_av=$(avoid_from_param)
        if [[ -n "$AVOIDANCE" && -n "$live_av" && "$live_av" != "$AVOIDANCE" ]]; then
            warn "避障本次设置=$(auto_kick_label "$AVOIDANCE") 与运行中=$(auto_kick_label "$live_av") 不一致：需 bash $0 restart-brain 生效"
        fi
        return 0
    fi
    
    local id_desc="沿用 config.yaml"
    if (( IDENTITY_SPECIFIED == 1 )); then id_desc="${IDENTITY_ARGS[*]}"; fi
    info "启动 brain...（身份: $id_desc；视觉踢: $(auto_kick_label "$AUTO_VISUAL_KICK")；避障: $(avoid_label "$AVOIDANCE")；里程计: $ODOM_SOURCE）"
    # ${IDENTITY_ARGS[@]+...} 防护：bash < 4.4 下空数组在 set -u 时展开会报 unbound variable
    setsid nohup ros2 launch brain launch.py real_robot:=true ${IDENTITY_ARGS[@]+"${IDENTITY_ARGS[@]}"} \
        > /tmp/brain.log 2>&1 < /dev/null &
    wait_start_condition 20 pgrep -f "[/]brain_node( |$)" >/dev/null || true
    
    if pgrep -f "[b]rain_node" >/dev/null 2>&1; then
        save_odom_source
        save_speed_profile
        local vx vy vt
        if [[ "${NX_DEFER_SPEED_CHECK:-0}" == "1" ]]; then
            info "运行期速度及其他参数由 Fleet 启动后统一验收"
        else
        vx=$(identity_param robot.vx_limit); vy=$(identity_param robot.vy_limit); vt=$(identity_param robot.vtheta_limit)
        if [[ -n "$vx$vy$vt" ]]; then
            info "运行期速度上限: vx=$vx m/s vy=$vy m/s vtheta=$vt rad/s（请求档位=$SPEED_PROFILE）"
            if [[ "$SPEED_PROFILE" == high && "$vx/$vy/$vt" != 2.2/0.6/1.6 ]] ||
               [[ "$SPEED_PROFILE" == standard && "$vx/$vy/$vt" != 1.2/0.4/1.2 ]]; then
                warn "运行期上限未匹配所选档位，请检查 launch 和配置；此检查仅涉及三项上限"
            fi
        else
            warn "未读取到运行期速度参数，请稍后用 ros2 param get 核验"
        fi
        fi
        info "brain 启动成功（身份: $id_desc；视觉踢: $(auto_kick_label "$AUTO_VISUAL_KICK")；避障: $(avoid_label "$AVOIDANCE")）"
    else
        err "brain 启动失败，检查日志: /tmp/brain.log"
        return 1
    fi
}

# ── 启动 game_controller ──
start_game_controller() {
    if pgrep -f "[/]game_controller_node( |$)" >/dev/null 2>&1; then
        info "game_controller 已在运行"
        return 0
    fi
    
    info "启动 game_controller..."
    setsid nohup ros2 launch brain game_controller.launch.py > /tmp/gc.log 2>&1 < /dev/null &
    wait_start_condition 10 pgrep -f "[/]game_controller_node( |$)" >/dev/null || true
    
    if pgrep -f "[/]game_controller_node( |$)" >/dev/null 2>&1; then
        info "game_controller 启动成功"
    else
        err "game_controller 启动失败，检查日志: /tmp/gc.log"
        return 1
    fi
}

# ── 位姿上报（裁判机位置监视，只读）──
# 身份取本次启动生效的 team/player（CLI/菜单 > config.yaml），与 brain 一致；
# real_robot launch 不会改 game.team_id/player_id，故此处解析值即运行期值。
start_pose_reporter() {
    if [[ "$POSE_REPORTER" != "1" ]]; then
        info "位姿上报已关闭（NX_POSE_REPORTER=0）"
        return 0
    fi
    if pgrep -f "[p]ose_reporter.py" >/dev/null 2>&1; then
        info "位姿上报器已在运行"
        return 0
    fi
    local entry="$COMBINE_ROOT/scripts/pose_reporter.py"
    if [[ ! -f "$entry" ]]; then
        warn "未找到 $entry（仓库未同步到 NX），跳过位姿上报"
        return 0
    fi
    local target="${POSE_TARGET:-$(pose_target_default)}"
    if [[ -z "$target" || "$target" == "127.0.0.1" ]]; then
        warn "未配置裁判机 IP（game_control_ip=${target:-空}），跳过位姿上报"
        warn "  设 NX_POSE_TARGET=<裁判机IP>，或改 brain config_local.yaml 的 game_control_ip"
        return 0
    fi
    local t p
    t="${TEAM_ID:-$(brain_config_default team_id)}"
    p="${PLAYER_ID:-$(brain_config_default player_id)}"
    t="${t:-29}"; p="${p:-1}"
    info "启动位姿上报（裁判机 $target:$POSE_PORT，team=$t player=$p）..."
    setsid nohup python3 "$entry" --target "$target" --port "$POSE_PORT" \
        --team-id "$t" --player-id "$p" > /tmp/pose_reporter.log 2>&1 < /dev/null &
    wait_start_condition 10 pgrep -f "[p]ose_reporter.py" >/dev/null || true
    if pgrep -f "[p]ose_reporter.py" >/dev/null 2>&1; then
        info "位姿上报器启动成功（日志: /tmp/pose_reporter.log）"
    else
        warn "位姿上报器启动失败，检查日志: /tmp/pose_reporter.log"
    fi
    return 0
}

stop_pose_reporter() {
    pgrep -f "[p]ose_reporter.py" >/dev/null 2>&1 || return 0
    info "停止位姿上报器..."
    pkill -f "[p]ose_reporter.py" 2>/dev/null || true
    local round=0
    while (( round < 3 )); do
        pgrep -f "[p]ose_reporter.py" >/dev/null 2>&1 || return 0
        sleep 1
        round=$((round + 1))
    done
    pkill -9 -f "[p]ose_reporter.py" 2>/dev/null || true
    return 0
}

# ── 调试看图（det_view：带框 JPEG -> MJPEG HTTP，纯调试、不影响控制链路）──
# 开发机浏览器地址：WiFi 地址排前（10.1.2.x 有线口在开发机 WiFi 不可达）。
det_view_url_hint() {
    local ip
    ip=$( { hostname -I 2>/dev/null || true; } | tr ' ' '\n' \
          | grep -E '^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$' | grep -v '^10\.1\.2\.' | head -1 )
    if [[ -n "$ip" ]]; then printf 'http://%s:%s/' "$ip" "$1"; else printf 'http://<NX-IP>:%s/' "$1"; fi
}

start_det_view() {
    if [[ "${VISION_DET_VIEW:-0}" != "1" ]]; then
        return 0
    fi
    if pgrep -f "[d]et_view.py" >/dev/null 2>&1; then
        info "调试看图已在运行：$(det_view_url_hint "$VISION_DET_VIEW_PORT")（PID $( { pgrep -f '[d]et_view.py' || true; } | head -1)）"
        return 0
    fi
    # 端口占用只在启动后才发现会误导排障，这里先探测
    if ss -ltn 2>/dev/null | awk '{print $4}' | grep -q ":${VISION_DET_VIEW_PORT}$"; then
        err "端口 ${VISION_DET_VIEW_PORT} 已被其他进程占用，调试看图未启动（菜单 11 或 VISION_DET_VIEW_PORT 改端口）"
        return 0
    fi
    # 看图依赖 vision 的 publish_det_img；不提醒的话表现就是"页面打开但空白"
    local live
    live=$(vision_det_img_live)
    if [[ "$live" == "0" ]]; then
        warn "vision 当前未发布带框图（publish_det_img:=false），看图会一直空白；菜单 8 开启后需重启 vision"
    elif [[ -z "$live" && "${VISION_DET_IMG:-0}" != "1" ]]; then
        warn "vision 未运行或未开带框图像，看图可能一直空白"
    fi

    local log=/tmp/det_view.log
    setsid nohup python3 "$COMBINE_ROOT/scripts/joint_test/det_view.py" \
        --port "$VISION_DET_VIEW_PORT" > "$log" 2>&1 < /dev/null &
    wait_start_condition 10 startup_log_ready "[d]et_view.py" "$log" "MJPEG ready" || true
    if startup_log_ready "[d]et_view.py" "$log" "MJPEG ready"; then
        info "调试看图已启动：$(det_view_url_hint "$VISION_DET_VIEW_PORT")（日志 $log）"
    else
        err "调试看图启动失败，检查日志: $log"
    fi
}

stop_det_view() {
    pkill -f "[d]et_view.py" 2>/dev/null || true
}

start_det_dump() {
    if [[ "${VISION_DET_SAVE:-0}" != "1" ]]; then
        return 0
    fi
    if pgrep -f "[d]et_dump.py" >/dev/null 2>&1; then
        info "保存带框图已在运行（PID $( { pgrep -f '[d]et_dump.py' || true; } | head -1)，目录 $VISION_DET_SAVE_DIR）"
        return 0
    fi
    local live
    live=$(vision_det_img_live)
    if [[ "$live" == "0" ]]; then
        warn "vision 当前未发布带框图（publish_det_img:=false），保存会拿到 0 帧；菜单 8 开启后需重启 vision"
    elif [[ -z "$live" && "${VISION_DET_IMG:-0}" != "1" ]]; then
        warn "vision 未运行或未开带框图像，保存可能一直拿不到帧"
    fi
    if ! mkdir -p "$VISION_DET_SAVE_DIR"; then
        err "保存目录不可写: $VISION_DET_SAVE_DIR（改 VISION_DET_SAVE_DIR）"
        return 0
    fi
    local max_args=()
    if [[ "${VISION_DET_SAVE_MAX:-0}" != "0" ]]; then
        max_args=( --max "$VISION_DET_SAVE_MAX" )
    fi
    local log=/tmp/det_dump.log
    setsid nohup python3 "$COMBINE_ROOT/scripts/joint_test/det_dump.py" \
        --out "$VISION_DET_SAVE_DIR" "${max_args[@]}" > "$log" 2>&1 < /dev/null &
    wait_start_condition 10 grep -qE "listening |total .* frames" "$log" || true
    if pgrep -f "[d]et_dump.py" >/dev/null 2>&1; then
        if [[ "${VISION_DET_SAVE_MAX:-0}" == "0" ]]; then
            info "保存带框图已启动：$VISION_DET_SAVE_DIR（不限帧数，日志 $log）"
        else
            info "保存带框图已启动：$VISION_DET_SAVE_DIR（收满 ${VISION_DET_SAVE_MAX} 帧后自动退出，日志 $log）"
        fi
    elif grep -q "total .* frames" "$log" 2>/dev/null; then
        # 上限很小（如 2 帧）时进程可能在 sleep 内就已收满退出，这不是启动失败
        info "保存带框图已完成：$( { grep -o 'total [0-9]* frames' "$log" | tail -1; } ) -> $VISION_DET_SAVE_DIR"
    else
        err "保存带框图启动失败，检查日志: $log"
    fi
}

stop_det_dump() {
    pkill -f "[d]et_dump.py" 2>/dev/null || true
}

# ── 启动全部 ──
cmd_start() {
    # 身份子菜单：真终端下先选队号/号码/角色/视觉踢（回车=预填值）；管道/脚本调用自动跳过
    if identity_menu_enabled; then
        identity_menu || { info "已取消启动（未做任何改动）"; return 1; }
    fi
    # 菜单/记忆文件可能改了身份与视觉踢，必须重建 IDENTITY_ARGS（与 restart-brain 同口径）
    validate_identity

    check_prereq
    setup_env
    
    info "========================================="
    info " NX 侧启动（域100）"
    info "========================================="
    if (( IDENTITY_SPECIFIED == 1 )); then
        info " 本机身份: ${IDENTITY_ARGS[*]}"
    else
        info " 本机身份: 沿用 config.yaml 的 game.*；视觉踢=$(auto_kick_label "$AUTO_VISUAL_KICK")；避障=$(avoid_label "$AVOIDANCE")"
    fi
    case "$CLAIM_NAV$CLAIM_MIX" in
        11) info " 控制方式: 全部接管（claim: nav/auto + mode/mix）" ;;
        01) info " 控制方式: 只跳过导航、保留混控——人控走 + 脑可转头（本体 nav manual）" ;;
        10) warn " 控制方式: 只跳过混控——脑控行走，但头部交回 RL 锁定（相机恒低角度）" ;;
        *)  info " 控制方式: 全部跳过——本体 manual/RL，速度与转头全归手柄" ;;
    esac
    
    # 启动前先检查重复实例（历史踩坑：手动 + 脚本双重启动）
    check_duplicates

    # ① 3588 就绪 gate：先确认本体已起栈且由手柄进入行走模型，再做任何启动
    if [[ "$NX_START_GATE" == "1" ]]; then
        if ! walk_ready_gate; then
            err "已取消启动（3588 状态未就绪）"
            return 1
        fi
    else
        info "① 跳过 3588 状态检查（NX_START_GATE=0）"
    fi
    
    start_camera
    start_supplement_bridge
    start_brain_zl_bridge
    start_vision
    start_det_view
    start_det_dump

    # ② claim：必须在 start_brain 之前——brain 一上线就下发 /cmd_vel，
    #    若此刻仍是 manual，速度会被 rl_manager 静默丢弃（表现为开局不动）。
    if (( CLAIM_NAV == 0 && CLAIM_MIX == 0 )); then
        warn "② 全部跳过接管（--teleop / NX_TELEOP_ONLY=1）：不发 nav/auto + mode/mix"
        warn "   本体保持 manual/RL：手柄仍可调速/转向/立起，脑侧速度与转头被忽略（预期）"
        warn "   若本体此前已被切到 nav auto（上次未正常 stop），手柄会失效：先 bash $0 release"
        info "   想交给脑控：bash $0 claim（链路已全起，无需重启）"
    else
        local claim_kind=both
        if (( CLAIM_NAV == 0 )); then
            claim_kind=mix
            info "   只跳过导航：本体 nav manual（手柄调速），混控照发——脑仍可转头"
        elif (( CLAIM_MIX == 0 )); then
            claim_kind=nav
            warn "   只跳过混控：nav/auto 照发（脑控行走），头部将交回 RL 锁定（相机恒低角度）"
        fi
        if ! claim_zl "$claim_kind"; then
            if [[ "$claim_kind" == "mix" ]]; then
                warn "MIX 未确认：头部可能仍被 RL 锁定（相机恒低角度、brain 转头失效）"
            else
                warn "claim 未确认：本体可能仍在 manual/RL，脑侧速度与转头不会生效"
            fi
            if ! interactive_tty || ! ask_confirm "仍要继续启动 brain 吗？" n; then
                err "已中止启动（准备好后重跑，或只补一次：bash $0 claim）"
                return 1
            fi
        fi
    fi

    start_brain
    start_game_controller
    start_pose_reporter

    # 记模式：stop 据此决定走 release_zl（已接管 nav）还是静默补发
    case "$CLAIM_NAV$CLAIM_MIX" in
        11) write_mode full ;;
        01) write_mode nav-manual ;;
        10) write_mode mix-manual ;;
        *)  write_mode teleop ;;
    esac
    
    echo ""
    info "========================================="
    info " NX 侧启动完成"
    info "========================================="
    echo ""
    info "下一步："
    info "  1) bash scripts/joint_test/check_robot_ready.sh --board-ip 10.1.2.3"
    info "  2) 裁判机面板：http://<裁判机IP>:8090 看「位置」卡（需 NX_POSE_REPORTER=1）"
    case "$CLAIM_NAV$CLAIM_MIX" in
        11) info "  3) 改 nav/mode 无需上板：bash $0 claim | release（start/stop 已自动调用）" ;;
        01) info "  3) 混控已开、导航未接管：人控走 + 脑转头；全交给脑控用 bash $0 claim" ;;
        10) info "  3) 导航已接管、混控未开：头部被 RL 锁定；要脑转头用 bash $0 claim" ;;
        *)  info "  3) 本次全部跳过接管（纯手柄）：交给脑控用 bash $0 claim" ;;
    esac
    if [[ "$VISION_DET_VIEW" == "1" ]]; then
        info "  4) 调试看图（带框 MJPEG）：$(det_view_url_hint "$VISION_DET_VIEW_PORT")"
    fi
    if [[ "$VISION_DET_SAVE" == "1" ]]; then
        info "  5) 保存带框图：$VISION_DET_SAVE_DIR（$(det_save_max_label "$VISION_DET_SAVE_MAX")，日志 /tmp/det_dump.log）"
    fi
}

# ── 只发球位置（踢球调试）：不启动 brain/GC、不发任何 intent、不改变本体状态 ──
# 链路：相机 → vision（/soccer/ball, vision_interface/Ball, 域100）
#       → ball_type_adapter（/soccer/ball_robot, robot_interfaces/Ball, 域100）
#       → 3588 本体桥 remap → /soccer/ball（域10）→ rl_manager 踢球模型消费。
# 与 start 的区别：不做 3588 gate、不 claim、不起 brain / game_controller / pose_reporter。
cmd_ball() {
    check_prereq
    setup_env

    info "========================================="
    info " NX 侧「只发球位置」模式（本体踢球调试）"
    info "========================================="
    info " 不启动 brain / game_controller，不发送任何 intent，不改变本体 nav/mode"

    if pgrep -f "[b]rain_node" >/dev/null 2>&1 || pgrep -f "[b]rain_zl_bridge_node" >/dev/null 2>&1; then
        warn "检测到 brain/bridge 仍在运行：本模式只追加球链路；"
        warn "  需要纯净调试请先 bash $0 stop（会按当前模式决定是否交还控制权）"
    fi

    check_duplicates
    start_camera
    start_ball_adapter
    start_vision
    start_det_view
    start_det_dump

    write_mode ball

    echo ""
    info "已启动：相机 + vision + ball_type_adapter（未接管本体）"
    echo "  NX 侧验证：  ros2 topic hz /soccer/ball_robot   # 应 ~30Hz"
    echo "  3588 侧验证：ros2 topic hz /soccer/ball         # 桥 remap 后应 ~30Hz"
    echo ""
    warn "注意：本模式不起 brain，无 /soccer/robot_pose，goal_pose_synth 无法合成门位姿，"
    warn "      本体 t4_kicking 会用「基座正前 3m」假门；只验球感知/触发条件时足够。"
    info "结束：bash $0 stop（标记为 ball，不会向本体发 nav/mode 意图）"
}

# ── 停止全部 ──
cmd_stop() {
    local no_release="${STOP_NO_RELEASE:-0}"
    local mode=""
    local manual_confirmed=0
    mode="$(read_mode || true)"

    # 装域100 环境：release 要经 3588 的桥才能到本体。
    # 缺这一步时 ros2 topic pub 用调用者 shell 的默认域/XML（常见是域10 + localhost），
    # 意图发不到域100——表现为“stop 时 release 永远失败、本体仍留在 nav auto”。
    # cmd_start / cmd_status / cmd_restart_brain 都调了 setup_env，唯独这里漏了（2026-11-03 修）。
    setup_env
    info "release 环境：ROS_DOMAIN_ID=${ROS_DOMAIN_ID}  DDS=$(basename "${CYCLONEDDS_URI#file://}")"
    if [[ "${ROS_DOMAIN_ID:-}" != "100" ]]; then
        warn "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-空}（应为 100）：release 可能发不到 3588"
    fi
    if [[ ! -f "$NX_WHITELIST_XML" ]]; then
        warn "NX whitelist XML 不存在：$NX_WHITELIST_XML（release 很可能发不到域100）"
    fi

    # ① 先交还控制权（nav/manual，MIX 保留）——必须在停 brain/bridge 之前发：
    #    意图要经 3588 的 domain_bridge 才能到本体，桥一停就再也发不进去。
    if [[ "$no_release" == "1" ]]; then
        warn "① 跳过 release（--no-release）"
    elif [[ "$mode" == "ball" ]] && ! pgrep -f "[b]rain_node" >/dev/null 2>&1; then
        info "① ball 模式未接管本体：跳过 release"
    elif [[ "$mode" == "teleop" || "$mode" == "nav-manual" ]]; then
        # 这两种模式 start 未接管导航（nav 仍 manual），不做完整 release（同值 nav 切换被忽略，
        # 回读/语音确认必然误报），只静默补发一次 nav/manual 兜底：
        # 覆盖「中途 claim 过」——直接跳过会让停掉 brain 后的本体留在 nav auto，
        # 既没 cmd_vel 又不认手柄，机器人就彻底不可控了。混控不撤（与 full 档 stop 一致）。
        if [[ "$NX_RELEASE" == "1" ]]; then
            info "① $mode 模式未接管导航：补发 nav/manual 兜底（不做回读确认）"
            nudge_manual_nav
        else
            warn "① 跳过交还（NX_RELEASE=0）：若中途 claim 过，本体可能仍在 nav auto（手柄失效）"
        fi
    elif [[ "$NX_RELEASE" == "1" ]]; then
        if release_zl; then
            manual_confirmed=1
        else
            warn "release 未确认（详见上）；stop 继续执行"
        fi
    else
        warn "① 跳过 release（NX_RELEASE=0）"
    fi

    info "停止 NX 侧所有组件..."

    # 先杀 launch 包装进程（setsid 拉起，命令行含 "ros2 launch <pkg>"）：
    # 只杀 node 不杀 launch 的话，launch 进程会残留（2026-10-16 实测 stop 后
    # brain/GC 各残留 1 个实例）。注意 "ros2 launch brain" 会同时匹配
    # brain_zl_bridge 的 launch，故 brain 的模式带 "launch.py" 后缀精确定位。
    pkill -f "[r]os2 launch realsense2_camera" 2>/dev/null || true
    pkill -f "[r]os2 launch brain_zl_bridge" 2>/dev/null || true
    pkill -f "[r]os2 launch vision" 2>/dev/null || true
    pkill -f "[r]os2 launch brain launch.py" 2>/dev/null || true
    pkill -f "[r]os2 launch brain game_controller.launch.py" 2>/dev/null || true
    sleep 1

    # 再杀各 node 本体（含可能被其它途径拉起的实例）
    pkill -f "[r]ealsense2_camera_node" 2>/dev/null || true
    pkill -f "[b]rain_zl_bridge_node" 2>/dev/null || true
    pkill -f "[b]all_type_adapter" 2>/dev/null || true
    pkill -f "[g]oal_pose_synth" 2>/dev/null || true
    pkill -f "[d]omain_bridge_supplement" 2>/dev/null || true
    pkill -f "[v]ision_node" 2>/dev/null || true
    pkill -f "[b]rain_node" 2>/dev/null || true
    pkill -f "[g]ame_controller" 2>/dev/null || true
    pkill -f "[p]ose_reporter.py" 2>/dev/null || true
    pkill -f "[d]et_view.py" 2>/dev/null || true
    pkill -f "[d]et_dump.py" 2>/dev/null || true

    # 复查最多 3 轮：仍有残留则强杀（-9）
    local round=0
    local left=0
    while (( round < 3 )); do
        sleep 1
        left=0
        for pat in "[r]ealsense2_camera_node" "[b]rain_zl_bridge_node" "[b]all_type_adapter" "[g]oal_pose_synth" "[d]omain_bridge_supplement" "[v]ision_node" "[b]rain_node" "[g]ame_controller_node" "[p]ose_reporter.py" "[d]et_view.py" "[d]et_dump.py"; do
            if pgrep -f "$pat" >/dev/null 2>&1; then
                pkill -9 -f "$pat" 2>/dev/null || true
                left=1
            fi
        done
        if (( left == 0 )); then
            break
        fi
        round=$((round + 1))
    done

    # 最后一轮强杀后再查一次；报告进程真实退出结果，不把已发送信号等同于退出。
    left=0
    local pat
    for pat in "[r]os2 launch realsense2_camera" "[r]os2 launch brain_zl_bridge" "[r]os2 launch vision" "[r]os2 launch brain launch.py" "[r]os2 launch brain game_controller.launch.py" "[r]ealsense2_camera_node" "[b]rain_zl_bridge_node" "[b]all_type_adapter" "[g]oal_pose_synth" "[d]omain_bridge_supplement" "[v]ision_node" "[b]rain_node" "[g]ame_controller_node" "[p]ose_reporter.py" "[d]et_view.py" "[d]et_dump.py"; do
        if pgrep -f "$pat" >/dev/null 2>&1; then
            warn "停止后仍有进程：$pat"
            left=1
        fi
    done
    if (( left == 0 )); then
        info "已停止（残留检查通过）"
    else
        warn "已停止（仍有残留，请手动 pgrep 确认）"
    fi
    clear_mode
    # Fleet 非交互调用需要区分组件退出与手柄控制确认；原有命令行输出保持可用。
    if [[ "${NX_STOP_REPORT:-0}" == "1" ]]; then
        python3 - "$left" "$manual_confirmed" <<'PY_STOP_RESULT'
import json, sys
print('FLEET_STOP_RESULT=' + json.dumps({
    'components_stopped': sys.argv[1] == '0',
    'manual_confirmed': sys.argv[2] == '1',
    'navigation_requested': 'manual', 'mix_preserved': True,
}))
PY_STOP_RESULT
    fi
}

# ── 仅重启 brain（切换身份用，不动相机/桥/vision/GC）──
cmd_restart_brain() {
    setup_env

    if identity_menu_enabled; then
        # 预填运行中的真值：避免「不填就直接重启」悄悄退回 config.yaml 默认身份/视觉踢
        prefill_from_live_brain
        identity_menu || { info "已取消（brain 未改动）"; return 1; }
    else
        # 非交互调用（管道/脚本）：同样优先保持运行中的身份与视觉踢开关。
        prefill_from_live_brain
        if (( IDENTITY_SPECIFIED == 1 )); then
            info "非交互：沿用运行中 brain 身份 team=${TEAM_ID:-?} player=${PLAYER_ID:-?} role=${ROLE:-?}"
        else
            info "非交互：视觉踢沿用运行中值（$(auto_kick_label "$AUTO_VISUAL_KICK")），避障=$(avoid_label "$AVOIDANCE")，身份按 config.yaml"
        fi
    fi
    validate_identity   # 重建 IDENTITY_ARGS（菜单/预填后必须刷新）

    if ! pgrep -f "[b]rain_node" >/dev/null 2>&1 && ! pgrep -f "[r]os2 launch brain launch.py" >/dev/null 2>&1; then
        info "brain 未运行，直接拉起"
    else
        info "停止旧 brain..."
        # 先杀 launch 包装再杀节点，避免 launch 残留把节点重新拉起
        pkill -f "[r]os2 launch brain launch.py" 2>/dev/null || true
        pkill -f "[b]rain_node" 2>/dev/null || true
        local round=0
        while (( round < 5 )); do
            pgrep -f "[b]rain_node" >/dev/null 2>&1 || break
            sleep 1
            round=$((round + 1))
        done
        if pgrep -f "[b]rain_node" >/dev/null 2>&1; then
            warn "旧 brain 未在 5s 内退出，强杀（-9）"
            pkill -9 -f "[b]rain_node" 2>/dev/null || true
            sleep 1
        fi
    fi

    start_brain
    # 身份可能变化（restart 就是为了切身份）：上报器的 team/player 在启动时固定，
    # 必须重建，否则面板会把新号码的机器人标成旧号码。
    stop_pose_reporter
    start_pose_reporter
}

# ── 状态检查 ──
cmd_status() {
    setup_env
    
    echo "========================================="
    echo " NX 侧状态检查"
    echo "========================================="
    echo ""
    
    echo "1. 进程状态："
    local n
    n=$( { pgrep -f '[r]ealsense2_camera_node' || true; } | wc -l)
    echo "   camera(RealSense): $([[ $n -gt 0 ]] && echo "✅ 运行中 x$n" || echo '❌ 未运行')"
    n=$( { pgrep -f '[d]omain_bridge_supplement' || true; } | wc -l)
    if [[ $n -gt 0 ]]; then
        echo "   supplement bridge: ✅ 运行中 x$n"
    else
        # 板子+NX 拓扑下该桥由 3588 侧承担（start_supplement_bridge 的探测逻辑），
        # 探 nav_all 有无发布者区分「板子侧承担」与「真没拉」。
        local nav_pub
        nav_pub=$( timeout 6 ros2 topic info /robot/imu/nav_all --no-daemon 2>/dev/null \
            | grep 'Publisher count:' | awk '{print $3}' || true)
        if [[ "${nav_pub:-0}" -gt 0 ]]; then
            echo "   supplement bridge: ✅ 由 3588 板子侧承担（nav_all 有发布者）"
        else
            echo "   supplement bridge: ❌ 未运行（板子侧也无转发）"
        fi
    fi
    n=$( { pgrep -f '[b]rain_zl_bridge_node|[g]oal_pose_synth|[b]all_type_adapter' || true; } | wc -l)
    echo "   zl 适配:           已并入 brain_node $([[ $n -gt 0 ]] && echo "⚠ 仍有旧桥进程 x$n，会双发！")"
    n=$( { pgrep -f '[b]all_fwd_node|[b]all_type_adapter' || true; } | wc -l)
    echo "   ball_fwd:          $([[ $n -gt 0 ]] && echo "✅ 独立进程 x$n（ball 模式）" || echo '内置于 brain_node') "
    echo "   goal_targets:      内置于 brain_node（zl_io.kick_targets_enable）"
    n=$( { pgrep -f '[v]ision_node' || true; } | wc -l)
    echo "   vision:            $([[ $n -gt 0 ]] && echo "✅ 运行中 x$n" || echo '❌ 未运行')"
    n=$( { pgrep -f '[b]rain_node' || true; } | wc -l)
    echo "   brain:             $([[ $n -gt 0 ]] && echo "✅ 运行中 x$n" || echo '❌ 未运行')"
    n=$( { pgrep -f '[g]ame_controller_node' || true; } | wc -l)
    echo "   game_controller:   $([[ $n -gt 0 ]] && echo "✅ 运行中 x$n" || echo '❌ 未运行')"
    n=$( { pgrep -f '[p]ose_reporter.py' || true; } | wc -l)
    if [[ $n -gt 0 ]]; then
        local rep_info
        rep_info=$( { pgrep -af '[p]ose_reporter.py' || true; } | head -1 \
            | sed -E 's/^[0-9]+ \S+ \S+ //' || true)
        echo "   pose_reporter:     ✅ 运行中 x$n（$rep_info）"
    elif [[ "$POSE_REPORTER" == "1" ]]; then
        echo "   pose_reporter:     ⚠ 未运行（裁判机面板无场地位置；日志 /tmp/pose_reporter.log）"
    else
        echo "   pose_reporter:     ➖ 已关闭（NX_POSE_REPORTER=0）"
    fi
    n=$( { pgrep -f '[d]et_view.py' || true; } | wc -l)
    if [[ $n -gt 0 ]]; then
        # 端口以实际进程为准（菜单记录可能已改但未重启）
        local dport
        dport=$( { pgrep -af '[d]et_view.py' || true; } | grep -o -- '--port [0-9]*' | head -1 | awk '{print $2}' )
        echo "   det_view(调试看图):✅ 运行中 x$n（$(det_view_url_hint "${dport:-$VISION_DET_VIEW_PORT}")）"
    elif [[ "$VISION_DET_VIEW" == "1" ]]; then
        echo "   det_view(调试看图):⚠ 未运行（菜单 10 已开；日志 /tmp/det_view.log）"
    else
        echo "   det_view(调试看图):➖ 已关闭（菜单 10 / VISION_DET_VIEW=0）"
    fi
    n=$( { pgrep -f '[d]et_dump.py' || true; } | wc -l)
    if [[ $n -gt 0 ]]; then
        local ddir
        ddir=$( { pgrep -af '[d]et_dump.py' || true; } | grep -o -- '--out [^ ]*' | head -1 | awk '{print $2}' )
        echo "   det_dump(保存带框图):✅ 运行中 x$n（${ddir:-$VISION_DET_SAVE_DIR}，$(det_save_max_label "$VISION_DET_SAVE_MAX")）"
    elif [[ "$VISION_DET_SAVE" == "1" ]]; then
        echo "   det_dump(保存带框图):➖ 未运行（菜单 12 已开；设有上限时收满会自动退出；日志 /tmp/det_dump.log）"
    else
        echo "   det_dump(保存带框图):➖ 已关闭（菜单 12 / VISION_DET_SAVE=0）"
    fi
    local run_mode
    run_mode="$(read_mode || true)"
    case "$run_mode" in
        full)       echo "   启动模式:          full（全部接管：nav auto + MIX）" ;;
        nav-manual) echo "   启动模式:          nav-manual（只跳过导航、保留混控：人控走 + 脑转头）" ;;
        mix-manual) echo "   启动模式:          mix-manual（只跳过混控：脑控走 + 头部归 RL）" ;;
        teleop)     echo "   启动模式:          teleop（全部跳过：组件全起，本体全归手柄）" ;;
        ball)       echo "   启动模式:          ball（只发球位置）" ;;
        *)          echo "   启动模式:          无标记（未 start / 已 stop）" ;;
    esac
    echo ""
    
    echo "2. 本机 brain 身份、开关和里程计（运行期参数真值）："
    if pgrep -f "[b]rain_node" >/dev/null 2>&1; then
        # 参数名与 brain_config.cpp 读取的键一致；--no-daemon 防过时 daemon 返回旧节点
        local pname val
        for pname in game.team_id game.player_id game.player_role RLVisionKick.enableAutoVisualKick obstacle_avoidance.avoid_during_chase zl_io.odom_topic zl_io.odom_convention zl_io.consistent_odom_max_age_sec; do
            val=$( { timeout 8 ros2 param get /brain_node "$pname" --no-daemon --hide-type 2>/dev/null || true; } | tail -1 )
            echo "   ${pname}: ${val:-读取失败（节点未响应，可重试）}"
        done
    else
        local expect="沿用 config.yaml"
        if (( IDENTITY_SPECIFIED == 1 )); then expect="${IDENTITY_ARGS[*]}"; fi
        echo "   brain 未运行（若现在 start：身份=$expect；视觉踢=$(auto_kick_label "$AUTO_VISUAL_KICK")；避障=$(avoid_label "$AVOIDANCE")）"
    fi
    echo ""

    echo "3. 域100 关键话题（--no-daemon 直连发现，防过时 daemon 误导）："
    local topics=("/robot/state" "/low_state" "/robot/input/intent" "/robot/head_pose" "/robot/head_to_base" "/camera/camera/color/image_raw" "/soccer/ball_robot")
    for topic in "${topics[@]}"; do
        local pub_count
        # timeout/ros2/grep 任一失败（话题不存在、daemon 异常）都会因 pipefail
        # 触发 set -e，`|| true` 防护（无发布者时走下面的 ❌ 分支）。
        pub_count=$( { timeout 6 ros2 topic info "$topic" --no-daemon 2>/dev/null || true; } | grep "Publisher count:" | awk '{print $3}')
        pub_count=${pub_count:-0}
        if [[ "$pub_count" -gt 0 ]]; then
            local dup=""
            [[ "$pub_count" -gt 1 ]] && dup=" ⚠️多发布者（疑似重复实例）"
            echo "   $topic: ✅ $pub_count 个发布者$dup"
        else
            echo "   $topic: ❌ 无发布者"
        fi
    done
    echo ""
    
    echo "4. 环境："
    echo "   ROS_DOMAIN_ID: $ROS_DOMAIN_ID"
    echo "   CYCLONEDDS_URI: $CYCLONEDDS_URI"
}

# ── 帮助 ──
usage() {
    cat <<'EOF'
NX 侧一键启动脚本

用法：bash nx_ctl.sh [命令] [身份选项] [--skip-nav|--teleop]

命令：
  start          启动全部组件（相机 + vision + brain + GC + 位姿上报；zl 适配在 brain 内）
                 └ 真终端先进入「本机身份」子菜单（队号/号码/角色/视觉踢/避障/带框图像/接管档位）
                 └ 启动前先检查 3588（必须已起栈 + 手柄进入行走模型），再按需 claim 接管本体
                 └ 接管可分三档（菜单 14 循环 / --skip-nav / --teleop）：
                   · 全部接管（默认）：nav/auto + mode/mix —— 脑控走 + 脑转头
                   · 只跳过导航：mode/mix 照发 —— 人控走 + 脑转头（调导航常用）
                   · 全部跳过：两者都不发 —— 本体 manual/RL，全归手柄
  restart-brain  仅重启 brain（切身份/切视觉踢/切避障用，不动其他组件；同样先进 子菜单）
  stop           停止全部组件（第一步先 release：nav/manual，MIX 保留，交还手柄；
                 加 --no-release 时跳过 release；ball 模式也不动本体 nav/mode）
  claim          手动接管本体：nav auto + mode mix（source=teleop priority=0）
  release        手动交还控制：nav manual（默认 MIX 保留；加 --with-rl 一并撤销 MIX）
  ball           只发球位置（本体踢球调试）：相机 + vision + ball_type_adapter；
                 不做 3588 gate、不 claim、不起 brain/GC——不改变本体 nav/mode
  status         检查状态（含 brain 运行期身份、视觉踢与避障开关）
  help           显示帮助

接管流程（start 内自动执行，手工可用 claim / release）：
  ① 检查 3588：读 /robot/state，要求 state=RL_ACTIVE(6) 且 active_rl_model 含 walk；
     不满足时会指引先去 3588 起 run.sh 并用手柄 A=ready → B=walk，重测/跳过/中止可选。
  ② claim：发 nav/auto + mode/mix（teleop 0），话题回读 active_intent 确认；
     回读不到时改问“是否听到两声语音（导航自动 / MIX）”。
  ③ 确认通过后才起 brain——brain 一上线就下发 /cmd_vel，manual 下会被静默丢弃。
  stop 时先 release（nav/manual）再停 brain/bridge；交还未确认会二次确认后再停。

跳过导航模式设置（只调导航、保留混控）：
  速度与头部是两条不同的门控，务必分开看：
    速度 ← nav_mode：manual 下 rl_manager 只认意图自带速度（手柄），忽略外部 /cmd_vel；
    头部 ← router control_mode：RL 丢弃外部指令，只有 MIX 才放行 head_control（仅头部）。
  所以“不切导航”= 人控走，而“不发混控”会让头部被 RL 锁在 0 位（相机恒 36° 下俯、
  brain 转头静默失效）。两者独立，可组合四档（菜单 14 循环前三档）：
   ① 全部接管              nav/auto + mode/mix   脑控走 + 脑转头（默认）
   ② 只跳过导航、保留混控    mode/mix            人控走 + 脑转头（推荐：调导航/看感知）
   ③ 全部跳过（纯手柄）      都不发              本体 manual/RL，速度与转头全归手柄
   ④ 只跳过混控（罕见）      nav/auto            脑控走，但头部归 RL（仅 NX_CLAIM_MIX=0）
  组件（相机/vision/brain/GC/位姿上报）在三种主档下均照常全部拉起；跳过导航时 stop
  仍静默补发一次 nav/manual 兜底，避免“中途 claim 过 → 停 brain 后留在 nav auto、
  既无 cmd_vel 又不认手柄”。后续想接管：bash nx_ctl.sh claim（无需重启）。

本机身份子菜单（真终端下 start / restart-brain 自动进入，不需要背诵参数）：
  1) 队号 team_id   2) 队员号码 player_id   3) 角色 role
  4) 上场人数 num_players   5) 恢复 config.yaml 默认
  6) 视觉踢 开/关（RLVisionKick.enableAutoVisualKick，默认关）
  7) 避障 开/关/沿用配置（obstacle_avoidance.avoid_during_chase，默认沿用 config.yaml）
  8) 带框图像发布 开/关（误检排查用 JPEG 话题，默认关）
  9) 带框图像帧率 1~30（默认 15 fps，仅选项 8 为开时生效）
 10) 调试看图服务 开/关（start 时顺带拉起 det_view 的 MJPEG，默认关）
 11) 调试看图端口 1024~65535（默认 8080）
 12) 保存带框图 开/关（start 时拉起 det_dump，默认关）
 13) 保存帧数上限（0=不限，默认 0）
 14) 导航/混控接管 档位循环（默认全部接管；→ 只跳过导航保留混控 → 全部跳过；仅 start 生效）
  15) 里程计来源：autoodom（V27）→ vio（视觉）→ legacy（原版）
  16) 速度档位：config（沿用配置）→ standard（标准）→ high（高速）
  s) 按当前设置启动    b) 取消（直接回车 = s）
  预填优先级：运行中的 brain（restart-brain）> 环境变量 NX_* > 上次启动记录 > config.yaml
  选择会记入 logs/tmp/joint_test/nx_identity.conf，下次自动预填；选 5 则队号/号码/角色不向 launch 传参。
  里程计选择另存 nx_odom_source.conf；也可用 --odom-source 或 NX_ODOM_SOURCE 显式指定。
  速度选择另存 nx_speed_profile.conf；也可用 --speed-profile 或 NX_SPEED_PROFILE 指定。
  改速度档位需 restart-brain；标准/高速覆盖速度、加减速及对应避障等共 16 项。

视觉踢（菜单 6 / NX_AUTO_VISUAL_KICK=1）：
  实机上只能通过 launch 参数打开（real_robot 分支会覆盖 config_local.yaml）。
  开启前提：门感知就绪（bridge goal_pose_synth 在跑、板侧 ball 桥已重载），
  否则策略会按“基座正前 3 m 假门”方向踢。运行中 brain 改开关需 restart-brain。

避障（菜单 7 / NX_AVOIDANCE=1/0）：
  控制 brain 的 obstacle_avoidance.avoid_during_chase（Chase/Assist 基于深度栅格的近距离绕行）。
  菜单为三态：开 / 关 / 沿用配置。选“沿用配置”不向 launch 传参，直接读 config.yaml
  （当前为开）；这样脚本默认值不会静默关掉已在跑的绕行。
  运行中 brain 改开关需 restart-brain；status 第 2 项会显示运行期真值。

带框图像（菜单 8/9 / VISION_DET_IMG=1 + VISION_DET_IMG_FPS=N）：
  仅 start 时传给 vision（publish_det_img / publish_det_img_fps），不改 YAML、不需图形界面。
  话题：/soccer/debug/detection_img（JPEG，与 /soccer/detection 同源、同 header stamp）。
  菜单改完需重启 vision 才生效：先 stop 再 start（菜单会提示“运行中”与本次的差异）。
  开发机查看：NX 上跑 scripts/joint_test/det_view.py 起 MJPEG，浏览器开 http://<NX WiFi IP>:8080/
  （只需 TCP，不依赖跨机 DDS）；或用 det_dump.py 落盘后 rsync 拉回。

调试看图（菜单 10/11 / VISION_DET_VIEW=1 + VISION_DET_VIEW_PORT=N）：
  选 10 开时，start 会在 vision 之后自动拉起 det_view.py（日志 /tmp/det_view.log），
  stop 一并关闭；开发机浏览器直接开打印出的 MJPEG 地址（WiFi 地址优先）。
  看图需要 vision 同时开着带框图像（菜单 8）；否则页面能开、但一直空白（start 会告警）。
  端口被其它进程占用时不会启动，并提示改端口（菜单 11）。
  与菜单 8/9 一样只在 start 时生效；restart-brain 不动 vision 与 det_view。

保存带框图（菜单 12/13 / VISION_DET_SAVE=1）：
  start 在 det_view 之后拉起 det_dump.py（日志 /tmp/det_dump.log），stop 一并关闭。
  目录默认 ~/det_debug，可用 VISION_DET_SAVE_DIR 覆盖；菜单 13 设帧数上限，0=不限。
  文件名 det_<sec>_<nsec>.jpg，时间戳与 /soccer/detection 同源，可离线逐帧对齐。

带宽调节（菜单 9 / 环境变量）：
  默认 15 fps + JPEG quality 70，640x480 约 0.5~0.9 MB/s；WiFi 卡时依次考虑：
  菜单 9 降帧 → VISION_DET_IMG_QUALITY=55 → VISION_DET_IMG_SCALE=0.75（480x360）。

非交互/自动化（管道、脚本调用不弹菜单）可用显式选项或环境变量：
  --team-id N       队号，1~255，须与裁判机队号一致
  --player-id N     队员号码，1~11，须与裁判机名单号码一致
  --role R          striker | goal_keeper
  --num-players N   本队上场人数，1~11（单台 1；多台同队必须传全队人数，如 3）
  --skip-nav        只跳过导航模式设置：不发 nav/auto，但照发 mode/mix
                    （人控走 + 脑可转头；等价 NX_SKIP_NAV=1，菜单 14 第二档）
  --teleop          全部跳过接管（别名 --no-claim）：nav/auto 与 mode/mix 都不发
                    （本体 manual/RL，速度与转头全归手柄；等价 NX_TELEOP_ONLY=1）

  注意：队友单播端口 = 30000 + teamId + playerId，队号/号码错会收不到队友与球；
        role 写错会使 game.xml 两个子树都不命中，机器人站着不动；
        num_players 小于实际人数会被每台 brain 误判为缺员（反复重分配角色/门将）。
        运行中的 brain 不会因再次 start 而改身份，需 stop 后 start 或 restart-brain。

示例：
  bash nx_ctl.sh start                       # 进入子菜单（推荐，回车即用预填值）
  bash nx_ctl.sh restart-brain               # 菜单预填当前运行身份/视觉踢，回车即重启
  bash nx_ctl.sh start --team-id 30 --player-id 2 --role striker   # 非交互/自动化用法
  bash nx_ctl.sh start --team-id 29 --player-id 2 --num-players 3   # 多台同队（每台号码不同）
  NX_AUTO_VISUAL_KICK=1 bash nx_ctl.sh start # 非交互直接开视觉踢
  NX_AVOIDANCE=0 bash nx_ctl.sh start        # 非交互直接关闭避障
  bash nx_ctl.sh start --skip-nav           # 只跳过导航：人控走 + 脑转头（调导航常用）
  bash nx_ctl.sh start --teleop             # 全跳过：本体全归手柄（纯手柄调试）
  bash nx_ctl.sh status                      # 含队号/号码/角色、视觉踢与避障开关
  bash nx_ctl.sh stop                        # 停止

前置条件：
  1. 三个工作区已构建
  2. NX whitelist XML 存在：~/robotcup_combine/scripts/board_configs/cyclonedds_bridge_whitelist_nx.xml
     （仓库自带；异网段用 NX_WHITELIST_XML=<path> 覆盖）
  3. 3588 侧 zl 栈已由板端维护方启动（run.sh，bridge 形态；本体白名单已含足球赛 21 条映射，
     不再需要 supplement/ball 两个独立桥）
  4. 本体已由手柄进入行走模型（A=ready → B=walk）；start 会在起组件前先检查

环境变量：
  VISION_SHOW=1  开 NX 本机 cv::imshow 检测窗口（需 DISPLAY/WAYLAND_DISPLAY；纯 SSH 会 abort）
  VISION_DET_IMG=1  发布带框 JPEG 话题 /soccer/debug/detection_img（不需要图形会话，
                可用 rqt_image_view 远程看，或用 det_dump.py 落盘），默认 0 关
  VISION_DET_IMG_FPS  带框图发布帧率（默认 15）
  VISION_DET_IMG_QUALITY  JPEG 质量 1~100（默认 70；低一点更省带宽）
  VISION_DET_IMG_SCALE  缩图比例 0.2~1.0（默认 1.0；弱 WiFi 可用 0.75）
  VISION_DET_SAVE=1   start 时顺带保存带框图（det_dump），默认 0 关
  VISION_DET_SAVE_MAX  保存帧数上限（0=不限，默认 0）
  VISION_DET_SAVE_DIR  保存目录（默认 ~/det_debug）
  VISION_DET_VIEW=1   start 时顺带拉起调试看图 det_view（MJPEG，不需图形会话），默认 0 关
  VISION_DET_VIEW_PORT  调试看图 HTTP 端口（默认 8080；开发机浏览器访问用）
  VISION_SAVE_DATA=1  落盘原始帧到 ~/Workspace/vision_log/<时间串>/（默认关，长跑会占盘）
  NX_AUTO_VISUAL_KICK=1  开视觉踢（等价菜单选 6）；=0 关（默认）；下次启动记入记忆文件
  NX_AVOIDANCE=1/0  强制开/关避障（等价菜单选 7）；不设则沿用 config.yaml
  NX_POSE_REPORTER=0  关闭位姿上报（默认 1，随 start 拉起）
  NX_POSE_TARGET=<IP>  覆盖裁判机 IP（默认取 brain config_local.yaml 的 game_control_ip）
  NX_POSE_PORT=<端口>  裁判机监听端口（默认 3940）
  NX_CLAIM=0   全部跳过接管（等价 --teleop；默认 1=按 nav/mix 两项开关决定）
  NX_CLAIM_NAV=0  只跳过导航（仍发 mode/mix，脑可转头）
  NX_CLAIM_MIX=0  只跳过混控（仍发 nav/auto，但头部被 RL 锁定）
  NX_SKIP_NAV=1   同 --skip-nav / NX_CLAIM_NAV=0（保留混控）
  NX_TELEOP_ONLY=1 同 --teleop（两项都跳过，纯手柄）
  NX_RELEASE=0 stop 时不自动交还控制权（默认 1）
  NX_START_GATE=0  跳过「3588 已进入行走模型」检查（无板环境/自动化；默认 1）
  NX_CLAIM_SOURCE=api  claim/release 改用 api 源（优先级默认 50；默认 teleop/0）
  NX_RELEASE_WITH_RL=1  交还时同时发 mode/rl（全身脱控，默认 0=仅 nav/manual）
  RS_STRACE=auto  相机 strace 三态（默认）：裸启动 60s → strace 90s → strace+最小参数 90s
  RS_STRACE=1   强制用 strace：strace 90s → strace+最小参数 90s
  RS_STRACE=0   强制关闭 strace：裸启动 90s → 裸启动+最小参数 90s
  RS_WS_SETUP=<path>  RSUSB 专用驱动工作区 setup.bash（默认 /home/zl/robotics/install_arm/setup.bash；
                     不存在只告警；置空=跳过加载）
  CAM_EMITTER=0|1      红外投射器（默认 0=关；深度/球位精度差时试 1）
  CAM_IMU=0|1          相机 accel/gyro + 合并 IMU（默认 1）
  CAM_GLOBAL_TIME=0|1  相机硬件时间戳（默认 1；球位丢失且疑似时钟不同源时置 0）
  CAM_INITIAL_RESET=0|1 每次启动复位相机（默认 0；频繁 stop/start 时保持 0 更稳）
  CAM_RSUSB_GUARD=0|1  加载 RSUSB 前自检 USB 节点可写性（默认 1）
  CAM_RSUSB_FALLBACK=0|1 自检不可写时自动回退 apt 版 v4l2（默认 1；=0 则硬启 RSUSB）

位姿上报（pose_reporter，默认随 start 拉起）：
  只读订阅 /soccer/robot_pose 并发 UDP 3940，供裁判机面板画场地位置；
  不改 brain/桥接/zl 链路，启动失败仅告警不阻断。目标默认取 game_control_ip，
  故需先在 NX 上把 brain 的 game_control_ip 指向裁判机，或临时设 NX_POSE_TARGET。
  裁判机侧需放行入向 UDP 3940（与 3939 同理，见 docs/05_tooling_ui/referee_ui.md）。
  restart-brain 会重建上报器（身份切换后号码同步）；stop 一并关闭。
EOF
}

# ── 主入口（命令与身份选项可任意顺序）──
CMD=""
STOP_NO_RELEASE="${STOP_NO_RELEASE:-0}"
while (( $# > 0 )); do
    case "$1" in
        start|stop|status|restart-brain|ball|claim|release|help|-h|--help)
            CMD="$1"
            ;;
        --no-release)
            STOP_NO_RELEASE=1
            ;;
        --with-rl)
            NX_RELEASE_WITH_RL=1
            ;;
        --skip-nav)
            CLAIM_NAV=0              # 只跳过导航，保留混控（人控走 + 脑转头）
            CLAIM_SPEC_ENV_SET=1     # 命令行显式指定：菜单不再用记忆文件覆盖
            ;;
        --teleop|--no-claim)
            CLAIM_NAV=0
            CLAIM_MIX=0              # 全部跳过（纯手柄）
            CLAIM_SPEC_ENV_SET=1
            ;;
        --source)
            if (( $# < 2 )); then
                err "$1 缺少参数值"
                usage
                exit 1
            fi
            NX_CLAIM_SOURCE="$2"
            NX_RELEASE_SOURCE="$2"
            shift
            ;;
        --odom-source)
            if (( $# < 2 )); then
                err "$1 缺少参数值（autoodom、vio 或 legacy）"
                exit 1
            fi
            ODOM_SOURCE="$2"
            ODOM_SOURCE_EXPLICIT=1
            shift
            ;;
        --speed-profile)
            if (( $# < 2 )); then err "$1 缺少参数值（config、high 或 standard）"; exit 1; fi
            SPEED_PROFILE="$2"
            SPEED_PROFILE_EXPLICIT=1
            shift
            ;;
        --team-id|--player-id|--role|--num-players)
            if (( $# < 2 )); then
                err "$1 缺少参数值"
                usage
                exit 1
            fi
            case "$1" in
                --team-id)      TEAM_ID="$2" ;;
                --player-id)    PLAYER_ID="$2" ;;
                --role)         ROLE="$2" ;;
                --num-players)  NUM_PLAYERS="$2" ;;
            esac
            IDENTITY_CLI_GIVEN=1
            shift
            ;;
        *)
            err "未知参数: $1"
            usage
            exit 1
            ;;
    esac
    shift
done

case "${CMD:-help}" in
    start)         validate_identity; cmd_start ;;
    restart-brain) validate_identity; cmd_restart_brain ;;
    stop)
        if [[ -n "$TEAM_ID$PLAYER_ID$ROLE" ]]; then
            warn "stop 不使用身份选项，已忽略（仅 start / restart-brain 生效）"
        fi
        cmd_stop ;;
    claim)         check_prereq; setup_env; claim_zl ;;
    release)       check_prereq; setup_env; release_zl ;;
    ball)          cmd_ball ;;
    status)        validate_identity; cmd_status ;;
    help|-h|--help) usage ;;
esac
