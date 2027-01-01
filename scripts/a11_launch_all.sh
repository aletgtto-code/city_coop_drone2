#!/usr/bin/env bash
# 默认重放 Z1 的 W1 越顶和 W2 北侧绕行，沿用 A09 同步机载双视角。
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case_id=z1
if [[ "${1:-}" == --case ]]; then
  case_id="${2:?请指定 A11 案例名}"
  shift 2
fi
exec bash "$root/a08_launch_all.sh" --witness-case "$case_id" "$@"
