#!/usr/bin/env bash
# 查询雷达外参矩阵，结果自动保存到同目录 config.yaml
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "$DIR/query_extrinsic.py" "$@"
