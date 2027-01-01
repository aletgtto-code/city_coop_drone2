#!/usr/bin/env bash
# 摄像头标定入口，默认演示 Z1。透传开关给同一套会话管理器。
set -euo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
zone=z1
if [[ "${1:-}" == --zone ]]; then
  zone="${2:?缺少区号}"
  shift 2
fi
exec bash "$script_dir/a08_launch_all.sh" --camera-zone "$zone" "$@"
