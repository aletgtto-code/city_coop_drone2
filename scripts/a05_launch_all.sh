#!/usr/bin/env bash
# ==============================================================================
# 文件名称：scripts/a05_launch_all.sh
# 所属步骤：A05（场景二，倾斜悬空楼板和不规则下穿通道）
# 功能说明：单条 Ubuntu 命令一键启动 Gazebo 场景二 + 全窗口 RViz2(use_sim_time:=true)，
#           默认暂停等待终端输入 y 才开始仿真，退出时递归回收全部子孙进程树零残留。
# ==============================================================================
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORLD_FILE="${PROJECT_ROOT}/world/zones/slab.sdf"
RVIZ_CONFIG="${PROJECT_ROOT}/rviz/a05_slab.rviz"
BRIDGE_BIN="/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge"
WORLD_NAME="subject2_a05_slab"
HEADLESS=0; AUTO_START=0; DURATION=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless) HEADLESS=1; shift ;;
    --auto-start) AUTO_START=1; shift ;;
    --duration) DURATION="${2:-0}"; shift 2 ;;
    *) echo "[A05][错误] 未知参数：$1" >&2; exit 2 ;;
  esac
done
set +u; source /opt/ros/humble/setup.bash; set -u
export IGN_GAZEBO_RESOURCE_PATH="${PROJECT_ROOT}/world:${PROJECT_ROOT}/world/assets:${IGN_GAZEBO_RESOURCE_PATH:-}"
PIDS=()
collect_descendants() { local p="$1" c; for c in $(pgrep -P "${p}" 2>/dev/null || true); do collect_descendants "${c}"; echo "${c}"; done; }
signal_tree() { local s="$1" r="$2" d; for d in $(collect_descendants "${r}"); do kill "-${s}" "${d}" 2>/dev/null || true; done; kill "-${s}" "${r}" 2>/dev/null || true; }
cleanup() {
  local ec=$?; trap - EXIT INT TERM
  echo ""; echo "[A05] 正在递归关闭所有仿真、桥接与可视化进程树..."
  for pid in "${PIDS[@]:-}"; do [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null && signal_tree TERM "${pid}"; done
  for _ in $(seq 1 25); do
    local alive=0
    for pid in "${PIDS[@]:-}"; do [[ -n "${pid}" ]] && (kill -0 "${pid}" 2>/dev/null || [[ -n "$(collect_descendants "${pid}")" ]]) && { alive=1; break; }; done
    [[ "${alive}" -eq 0 ]] && break; sleep 0.1
  done
  for pid in "${PIDS[@]:-}"; do [[ -n "${pid}" ]] && signal_tree KILL "${pid}"; done
  wait 2>/dev/null || true; echo "[A05] 进程树清理完成。"; exit "${ec}"
}
trap cleanup EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
if [[ "${HEADLESS}" -eq 1 ]]; then ign gazebo -s -v 2 "${WORLD_FILE}" >/tmp/subject2_a05_gz.log 2>&1 &
else ign gazebo -v 2 "${WORLD_FILE}" >/tmp/subject2_a05_gz.log 2>&1 & fi
GZ_PID=$!; PIDS+=("${GZ_PID}")
READY=0
for _ in $(seq 1 50); do
  ign service -l 2>/dev/null | grep -q "/world/${WORLD_NAME}/control" && { READY=1; break; }
  kill -0 "${GZ_PID}" 2>/dev/null || exit 1; sleep 0.3
done
[[ "${READY}" -eq 1 ]] || exit 1
"${BRIDGE_BIN}" \
  "/world/${WORLD_NAME}/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock" \
  "/a05/cam/top_pos@sensor_msgs/msg/Image[ignition.msgs.Image" \
  "/a05/cam/low_pos@sensor_msgs/msg/Image[ignition.msgs.Image" \
  --ros-args -r "/world/${WORLD_NAME}/clock:=/clock" >/tmp/subject2_a05_bridge.log 2>&1 &
PIDS+=("$!")
if [[ "${HEADLESS}" -eq 0 ]]; then
  rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true >/tmp/subject2_a05_rviz.log 2>&1 &
  PIDS+=("$!"); sleep 1.5
fi
if [[ "${AUTO_START}" -eq 0 ]]; then
  echo "========================================================================"
  echo "  [A05] Gazebo 悬空楼板场景与全窗口 RViz2 已打开，当前处于【暂停状态】。"
  echo "  >>> 请输入 y 并按回车开始仿真（输入 q 退出）："
  echo "========================================================================"
  while true; do
    IFS= read -r INP || exit 0
    case "${INP}" in y|Y) break ;; q|Q) exit 0 ;; *) echo "[A05] 仍暂停中，请输入 y 或 q：" ;; esac
  done
fi
ign service -s "/world/${WORLD_NAME}/control" --reqtype ignition.msgs.WorldControl --reptype ignition.msgs.Boolean --timeout 5000 --req 'pause: false' >/dev/null
echo "[A05] 场景二仿真已启动！按 Ctrl+C 退出并回收全部进程。"
if [[ "${DURATION}" -gt 0 ]]; then sleep "${DURATION}"; exit 0; fi
wait "${GZ_PID}"
