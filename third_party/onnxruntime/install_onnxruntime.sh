#!/bin/bash
# 安装 ONNX Runtime C++ 库到 /usr/local（vision 的 NO_CUDA 构建需要）。
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
VERSION=1.23.2
case "$(uname -m)" in
  x86_64)
    PKG="onnxruntime-linux-x64-$VERSION"
    SHA256=1fa4dcaef22f6f7d5cd81b28c2800414350c10116f5fdd46a2160082551c5f9b
    ;;
  aarch64)
    PKG="onnxruntime-linux-aarch64-$VERSION"
    SHA256=7c63c73560ed76b1fac6cff8204ffe34fe180e70d6582b5332ec094810241e5c
    ;;
  *) echo "[ERR] 不支持的架构: $(uname -m)" >&2; exit 1 ;;
esac

CACHE="$ROOT/.local/deps/onnxruntime"
TARBALL="$CACHE/$PKG.tgz"
mkdir -p "$CACHE"
TMP="$(mktemp -d "$CACHE/.install.XXXXXXXX")"
trap 'rm -rf "$TMP"' EXIT

verify_archive() {
  printf '%s  %s\n' "$SHA256" "$1" | sha256sum --check --status
}

if [[ ! -f "$TARBALL" ]]; then
  # 旧版发布包镜像。校验和来自仓库原先随包提供的文件。
  MIRROR="https://huggingface.co/csukuangfj/onnxruntime-libs/resolve/a0df02c5bc9e712256cbaaaf764db73964525478"
  echo "下载 $PKG ..."
  curl --fail --location --silent --show-error --retry 2 \
    "$MIRROR/$VERSION/$PKG.tgz" --output "$TMP/$PKG.tgz"
  if ! verify_archive "$TMP/$PKG.tgz"; then
    echo "[ERR] 下载文件的 SHA-256 不匹配: $PKG.tgz" >&2
    exit 1
  fi
  mv "$TMP/$PKG.tgz" "$TARBALL"
elif ! verify_archive "$TARBALL"; then
  echo "[ERR] 缓存文件的 SHA-256 不匹配: $TARBALL" >&2
  exit 1
fi

echo "解压 $PKG ..."
tar -xzf "$TARBALL" -C "$TMP"

echo "安装到 /usr/local ..."
sudo cp -r "$TMP/$PKG/include/"* /usr/local/include/
sudo cp -r "$TMP/$PKG/lib/"* /usr/local/lib/
sudo ldconfig

echo "[OK] 已安装："
ls -lh /usr/local/include/onnxruntime_cxx_api.h
ls -lh /usr/local/lib/libonnxruntime.so*
echo "现在可用 ./build_no_cuda.sh 构建（x86_64 仿真 / 无 CUDA 环境）。"
