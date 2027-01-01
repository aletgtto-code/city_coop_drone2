#!/usr/bin/env bash
# 默认并排展示下穿板底的安全、间距不足和实体接触夹具。
set -euo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
fixture=slab_underside
if [[ "${1:-}" == --fixture ]]; then
  fixture="${2:?需要夹具名称}"
  shift 2
fi
exec bash "$script_dir/a08_launch_all.sh" --contact-fixture "$fixture" "$@"
