#!/bin/bash

ROOT="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
cd "$ROOT" || exit 1

source /opt/ros/humble/setup.bash || exit 1

# 2026-11-03：brain 直接对接 zl_robot（依赖 robot_interfaces / yesense_interface）。
# 2026-11-04：zl_robot 已从根仓库解绑，仅作本地参考副本。接口依赖默认走
#   third_party/zl_interfaces 冻结接口包，使仓库在"只有仓库代码"的环境下可自编译。
#   ZL_IFACE_USE_ZL_ROBOT=1 可显式改用同仓 zl_robot/install（仅排障用）。
#   两份 install 不可同时生效：同名包不同消息版本会导致运行期反序列化不兼容，
#   因此冻结模式会主动剔除继承环境里的 zl_robot/install 前缀。
ZL_HOME="$PWD/zl_robot"
ZLIF_HOME="$PWD/third_party/zl_interfaces"
ZL_IFACE_SRC=""

if [ "${ZL_IFACE_USE_ZL_ROBOT:-0}" = "1" ] && [ -f "$ZL_HOME/install/setup.bash" ]; then
  source "$ZL_HOME/install/setup.bash"
  ZL_IFACE_SRC="zl_robot"
elif [ -f "$ZLIF_HOME/install/setup.bash" ]; then
  source "$ZLIF_HOME/install/setup.bash"
  ZL_IFACE_SRC="frozen"
elif [ -d "$ZLIF_HOME/src/robot_interfaces" ]; then
  echo "[INFO] 冻结接口包未构建，先构建 third_party/zl_interfaces ..." >&2
  if ! bash "$ZLIF_HOME/build.sh"; then
    echo "[ERR] 冻结接口包构建失败，brain 无法编译。" >&2
    exit 1
  fi
  source "$ZLIF_HOME/install/setup.bash"
  ZL_IFACE_SRC="frozen"
fi

case "$ZL_IFACE_SRC" in
  zl_robot)
    echo "[WARN] ZL_IFACE_USE_ZL_ROBOT=1：使用同仓 zl_robot/install（排障模式，非仓库默认）。" >&2
    ;;
  frozen)
    # 剔除继承环境里的 zl_robot/install 前缀，保证 find_package/rosidl 命中冻结包
    _strip_zl_prefix() {
      local var="$1" out="" p
      local -a parts
      IFS=':' read -r -a parts <<< "${!var:-}"
      for p in "${parts[@]}"; do
        case "$p" in
          *"/zl_robot/install"*) continue ;;
        esac
        out="${out:+$out:}$p"
      done
      printf -v "$var" '%s' "$out"
      export "$var"
    }
    _strip_zl_prefix AMENT_PREFIX_PATH
    _strip_zl_prefix CMAKE_PREFIX_PATH
    _strip_zl_prefix LD_LIBRARY_PATH
    _strip_zl_prefix PYTHONPATH
    unset -f _strip_zl_prefix
    ;;
  *)
    echo "[ERR] 缺少 robot_interfaces / yesense_interface，brain 无法编译。二选一：" >&2
    echo "[ERR]   ① bash third_party/zl_interfaces/build.sh（仓库默认，冻结接口包）；" >&2
    echo "[ERR]   ② ZL_IFACE_USE_ZL_ROBOT=1（需先构建同仓 zl_robot，仅排障用）。" >&2
    exit 1
    ;;
esac

# 按包构建时加载本工作区已安装依赖；全量构建仍按colcon拓扑生成依赖。
for arg in "$@"; do
  if [ "$arg" = "--packages-select" ] && [ -f "$PWD/install/local_setup.bash" ]; then
    source "$PWD/install/local_setup.bash"
    break
  fi
done

export PYTHONWARNINGS="ignore::DeprecationWarning,ignore::UserWarning,ignore::FutureWarning"

# Use --base-paths to only build packages in src directory
# 只构建 src 下的包，避免外部框架目录引入的重名包
colcon build  --symlink-install --base-paths src "$@"
build_status=$?

if [ "$build_status" -eq 0 ]; then
  espeak "build complete" >/dev/null 2>&1 || true
  echo "Build complete"
else
  echo "Build failed (colcon exit code: $build_status)" >&2
fi
exit "$build_status"
