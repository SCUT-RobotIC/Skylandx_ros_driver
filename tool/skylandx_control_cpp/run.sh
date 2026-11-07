#!/usr/bin/env bash
set -euo pipefail

# 从脚本自身位置定位源码，允许用户在任意工作目录调用；参数中的相对路径仍按调用目录解析。
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# 默认按用户隔离临时构建目录，避免在源码树中生成产物，也允许显式指定构建目录。
if [[ -n "${SKYLANDX_CONTROL_BUILD_DIR:-}" ]]; then
    BUILD_DIR="$SKYLANDX_CONTROL_BUILD_DIR"
else
    BUILD_DIR="${TMPDIR:-/tmp}/skylandx_control_cpp_${UID}"
fi
# 普通使用不依赖 Python 测试环境；构建日志写到 stderr，stdout 留给程序结果和报文。
cmake -S "$SCRIPT_DIR" -B "$BUILD_DIR" -DBUILD_TESTING=OFF >&2
cmake --build "$BUILD_DIR" --target skylandx_control_cpp -j"$(nproc)" >&2
# 原样透传命令行参数，保留带空格的配置路径，并让程序退出码直接成为脚本退出码。
exec "$BUILD_DIR/skylandx_control_cpp" "$@"
