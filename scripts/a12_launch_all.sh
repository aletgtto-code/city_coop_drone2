#!/usr/bin/env bash
# Gazebo 与 RViz 同时加载，默认展示完整街区，等待终端输入 y。
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
task=full
if [[ "${1:-}" == --task ]]; then
  task="${2:?请指定 A12 任务}"
  shift 2
fi
exec bash "$root/a08_launch_all.sh" --release-task "$task" "$@"
