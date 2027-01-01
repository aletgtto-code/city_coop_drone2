#!/usr/bin/env bash
# ==============================================================================
# 文件名称：scripts/a04_launch_all.sh
# 所属步骤：A04（场景一，断墙、倾斜墙体与高大碎石路障）
# 功能说明：
#   单条 Ubuntu 终端命令一键打开 A04 全部仿真与可视化软件：
#   1. 暂停态启动 Ignition Gazebo Fortress Ogre2 加载 world/zones/wall.sdf；
#   2. 直启 parameter_bridge 桥接 /clock 与 L 墙前受阻 / H 换位可见两路实时相机图像；
#   3. 以 use_sim_time:=true 打开预配置全窗口 RViz2（rviz/a04_wall.rviz）；
#   4. 保持暂停待用户在终端输入 y 并回车后才开始仿真与推流；
#   5. 退出（q / Ctrl+C / SIGTERM / --duration）时递归清理全部子孙进程树，零残留。
# ==============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORLD_FILE="${PROJECT_ROOT}/world/zones/wall.sdf"
RVIZ_CONFIG="${PROJECT_ROOT}/rviz/a04_wall.rviz"
BRIDGE_BIN="/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge"
WORLD_NAME="subject2_a04_wall"

HEADLESS=0
AUTO_START=0
DURATION=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless) HEADLESS=1; shift ;;
    --auto-start) AUTO_START=1; shift ;;
    --duration) DURATION="${2:-0}"; shift 2 ;;
    *) echo "[A04][错误] 未知参数：$1" >&2; exit 2 ;;
  esac
done

set +u; source /opt/ros/humble/setup.bash; set -u
export IGN_GAZEBO_RESOURCE_PATH="${PROJECT_ROOT}/world:${PROJECT_ROOT}/world/assets:${IGN_GAZEBO_RESOURCE_PATH:-}"

PIDS=()
collect_descendants() {
  local p="$1" c
  for c in $(pgrep -P "${p}" 2>/dev/null || true); do
    collect_descendants "${c}"
    echo "${c}"
  done
}
signal_tree() {
  local sig="$1" root="$2" d
  for d in $(collect_descendants "${root}"); do kill "-${sig}" "${d}" 2>/dev/null || true; done
  kill "-${sig}" "${root}" 2>/dev/null || true
}
cleanup() {
  local ec=$?
  trap - EXIT INT TERM
  echo ""; echo "[A04] 正在递归关闭全部仿真、桥接与可视化进程树..."
  for pid in "${PIDS[@]:-}"; do [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null && signal_tree TERM "${pid}"; done
  for _ in $(seq 1 25); do
    local alive=0
    for pid in "${PIDS[@]:-}"; do
      if [[ -n "${pid}" ]] && (kill -0 "${pid}" 2>/dev/null || [[ -n "$(collect_descendants "${pid}")" ]]); then
        alive=1; break
      fi
    done
    [[ "${alive}" -eq 0 ]] && break
    sleep 0.1
  done
  for pid in "${PIDS[@]:-}"; do [[ -n "${pid}" ]] && signal_tree KILL "${pid}"; done
  wait 2>/dev/null || true
  echo "[A04] 进程树清理完成。"
  exit "${ec}"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "[A04] 正在以【暂停待命态】启动 Ignition Gazebo Fortress 场景一（断墙/高墙/碎石路障）..."
if [[ "${HEADLESS}" -eq 1 ]]; then
  ign gazebo -s -v 2 "${WORLD_FILE}" >/tmp/subject2_a04_gz.log 2>&1 &
else
  ign gazebo -v 2 "${WORLD_FILE}" >/tmp/subject2_a04_gz.log 2>&1 &
fi
GZ_PID=$!; PIDS+=("${GZ_PID}")

READY=0
for _ in $(seq 1 50); do
  if ign service -l 2>/dev/null | grep -q "/world/${WORLD_NAME}/control"; then READY=1; break; fi
  kill -0 "${GZ_PID}" 2>/dev/null || { echo "[A04][错误] Gazebo 退出" >&2; exit 1; }
  sleep 0.3
done
[[ "${READY}" -eq 1 ]] || { echo "[A04][错误] 等待控制服务超时" >&2; exit 1; }

"${BRIDGE_BIN}" \
  "/world/${WORLD_NAME}/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock" \
  "/a04/cam/l_front_blocked@sensor_msgs/msg/Image[ignition.msgs.Image" \
  "/a04/cam/h_shifted_visible@sensor_msgs/msg/Image[ignition.msgs.Image" \
  --ros-args -r "/world/${WORLD_NAME}/clock:=/clock" \
  >/tmp/subject2_a04_bridge.log 2>&1 &
PIDS+=("$!")

if [[ "${HEADLESS}" -eq 0 ]]; then
  echo "[A04] 正在打开预配置全窗口 RViz2 (${RVIZ_CONFIG}，use_sim_time:=true)..."
  rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true >/tmp/subject2_a04_rviz.log 2>&1 &
  PIDS+=("$!")
  sleep 1.5
fi

if [[ "${AUTO_START}" -eq 0 ]]; then
  echo ""
  echo "========================================================================"
  echo "  [A04] 所有仿真软件（Gazebo 断墙场景）与可视化软件（RViz2 全窗口）已打开！"
  echo "  [A04] 当前仿真处于【暂停状态】，请输入 y 并按回车开始仿真（输入 q 退出）："
  echo "========================================================================"
  while true; do
    IFS= read -r INP || exit 0
    case "${INP}" in
      y|Y) echo "[A04] 已收到 'y'，解除暂停并开启场景一仿真与双路相机推流..."; break ;;
      q|Q) echo "[A04] 已收到 'q'，正在安全退出..."; exit 0 ;;
      *) echo "[A04] 仍处于【暂停状态】，请输入 y 开始仿真或 q 退出：" ;;
    esac
  done
fi

ign service -s "/world/${WORLD_NAME}/control" \
  --reqtype ignition.msgs.WorldControl --reptype ignition.msgs.Boolean \
  --timeout 5000 --req 'pause: false' >/dev/null

echo "[A04] 场景一仿真已启动！按 Ctrl+C 退出并回收全部进程。"
if [[ "${DURATION}" -gt 0 ]]; then sleep "${DURATION}"; exit 0; fi
wait "${GZ_PID}"
