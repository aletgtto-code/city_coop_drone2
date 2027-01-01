#!/usr/bin/env bash
# ==============================================================================
# 文件名称：scripts/a03_launch_all.sh
# 所属步骤：A03（完成道路、建筑和灾损资产样板）
# 功能说明：
#   单条 Ubuntu 终端命令一键启动 A03 全部仿真与可视化软件：
#   1. 默认以【暂停待命态】（不传 -r）启动 Ignition Gazebo Fortress Ogre2 渲染引擎，
#      加载 world/a03_asset_showcase.sdf 展示全部带 PBR 材质的道路、立面与灾损资产样板；
#   2. 直接拉起 /opt/ros/humble/lib/ros_gz_bridge/parameter_bridge 桥接 /clock 与
#      机载斜视/断口近景两路实时 RGB 相机话题到 ROS 2；
#   3. 以 use_sim_time:=true 打开预配置全窗口 RViz2（rviz/a03_assets.rviz），展开全部面板；
#   4. 启动后保持暂停，在终端等待用户输入 y 并回车后才正式解除暂停开始仿真推流；
#   5. 退出（q / Ctrl+C / SIGTERM / --duration）时递归清理全部子孙进程树，零残留。
# ==============================================================================

set -euo pipefail

# ==================== 第一部分：路径与参数解析 ====================
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORLD_FILE="${PROJECT_ROOT}/world/a03_asset_showcase.sdf"
RVIZ_CONFIG="${PROJECT_ROOT}/rviz/a03_assets.rviz"
BRIDGE_BIN="/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge"
WORLD_NAME="subject2_a03_assets"

HEADLESS=0
AUTO_START=0
DURATION=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless)
      HEADLESS=1
      shift
      ;;
    --auto-start)
      AUTO_START=1
      shift
      ;;
    --duration)
      DURATION="${2:-0}"
      shift 2
      ;;
    *)
      echo "[A03][错误] 未知参数：$1" >&2
      exit 2
      ;;
  esac
done

for req in "${WORLD_FILE}" "${RVIZ_CONFIG}"; do
  if [[ ! -f "${req}" ]]; then
    echo "[A03][错误] 缺少必需文件：${req}（请先运行 python3 scripts/a03_generate_assets.py）" >&2
    exit 1
  fi
done
if [[ ! -x "${BRIDGE_BIN}" ]]; then
  echo "[A03][错误] 未找到 parameter_bridge：${BRIDGE_BIN}" >&2
  exit 1
fi

# ==================== 第二部分：环境加载与递归进程树零残留回收 ====================
set +u
source /opt/ros/humble/setup.bash
set -u

export IGN_GAZEBO_RESOURCE_PATH="${PROJECT_ROOT}/world:${PROJECT_ROOT}/world/assets:${IGN_GAZEBO_RESOURCE_PATH:-}"

PIDS=()

collect_descendants() {
  local parent_pid="$1"
  local child_pid
  for child_pid in $(pgrep -P "${parent_pid}" 2>/dev/null || true); do
    collect_descendants "${child_pid}"
    echo "${child_pid}"
  done
}

signal_tree() {
  local sig="$1"
  local root_pid="$2"
  local desc
  for desc in $(collect_descendants "${root_pid}"); do
    kill "-${sig}" "${desc}" 2>/dev/null || true
  done
  kill "-${sig}" "${root_pid}" 2>/dev/null || true
}

cleanup() {
  local exit_code=$?
  trap - EXIT INT TERM
  echo ""
  echo "[A03] 正在递归关闭所有仿真、桥接与可视化进程树..."
  for pid in "${PIDS[@]:-}"; do
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
      signal_tree TERM "${pid}"
    fi
  done
  for _ in $(seq 1 25); do
    local any_alive=0
    for pid in "${PIDS[@]:-}"; do
      if [[ -n "${pid}" ]]; then
        if kill -0 "${pid}" 2>/dev/null || [[ -n "$(collect_descendants "${pid}")" ]]; then
          any_alive=1
          break
        fi
      fi
    done
    [[ "${any_alive}" -eq 0 ]] && break
    sleep 0.1
  done
  for pid in "${PIDS[@]:-}"; do
    if [[ -n "${pid}" ]]; then
      signal_tree KILL "${pid}"
    fi
  done
  wait 2>/dev/null || true
  echo "[A03] 进程树清理完成。"
  exit "${exit_code}"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# ==================== 第三部分：暂停态启动 Ignition Gazebo 样板世界 ====================
echo "[A03] 正在以【暂停待命态】启动 Ignition Gazebo Fortress 资产样板世界..."
if [[ "${HEADLESS}" -eq 1 ]]; then
  ign gazebo -s -v 2 "${WORLD_FILE}" >/tmp/subject2_a03_gz.log 2>&1 &
else
  ign gazebo -v 2 "${WORLD_FILE}" >/tmp/subject2_a03_gz.log 2>&1 &
fi
GZ_PID=$!
PIDS+=("${GZ_PID}")

READY=0
for _ in $(seq 1 50); do
  if ign service -l 2>/dev/null | grep -q "/world/${WORLD_NAME}/control"; then
    READY=1
    break
  fi
  if ! kill -0 "${GZ_PID}" 2>/dev/null; then
    echo "[A03][错误] Gazebo 启动异常退出，请查 /tmp/subject2_a03_gz.log" >&2
    exit 1
  fi
  sleep 0.3
done
if [[ "${READY}" -ne 1 ]]; then
  echo "[A03][错误] 等待 Gazebo 控制服务超时。" >&2
  exit 1
fi

# ==================== 第四部分：桥接时钟与相机话题 + 启动全窗口 RViz2 ====================
"${BRIDGE_BIN}" \
  "/world/${WORLD_NAME}/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock" \
  "/a03/cam/airborne_oblique@sensor_msgs/msg/Image[ignition.msgs.Image" \
  "/a03/cam/closeup_fracture@sensor_msgs/msg/Image[ignition.msgs.Image" \
  --ros-args -r "/world/${WORLD_NAME}/clock:=/clock" \
  >/tmp/subject2_a03_bridge.log 2>&1 &
PIDS+=("$!")

if [[ "${HEADLESS}" -eq 0 ]]; then
  echo "[A03] 正在打开预配置全窗口 RViz2 (${RVIZ_CONFIG}，use_sim_time:=true)..."
  rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true >/tmp/subject2_a03_rviz.log 2>&1 &
  PIDS+=("$!")
  sleep 1.5
fi

# ==================== 第五部分：暂停等待用户在终端输入 y 后开始仿真 ====================
if [[ "${AUTO_START}" -eq 0 ]]; then
  echo ""
  echo "========================================================================"
  echo "  [A03] 所有仿真软件（Ignition Gazebo 资产样板）与可视化软件（RViz2 全窗口）已打开！"
  echo "  [A03] 当前仿真处于【暂停状态】，相机推流与仿真时钟尚未推进。"
  echo "  >>> 请检查资产质感与界面后，输入 y 并按回车开始仿真（输入 q 退出）："
  echo "========================================================================"
  while true; do
    if ! IFS= read -r USER_INPUT; then
      echo "[A03] 标准输入结束，安全退出。"
      exit 0
    fi
    case "${USER_INPUT}" in
      y|Y)
        echo "[A03] 已收到 'y'，解除仿真暂停并开启渲染相机推流..."
        break
        ;;
      q|Q)
        echo "[A03] 已收到 'q'，正在安全退出..."
        exit 0
        ;;
      *)
        echo "[A03] 仿真仍处于【暂停状态】。请输入 y 开始仿真，或输入 q 退出："
        ;;
    esac
  done
fi

ign service -s "/world/${WORLD_NAME}/control" \
  --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean \
  --timeout 5000 \
  --req 'pause: false' >/dev/null

echo "[A03] 仿真与相机渲染已正式启动！按 Ctrl+C 退出并回收全部进程。"
if [[ "${DURATION}" -gt 0 ]]; then
  sleep "${DURATION}"
  exit 0
fi
wait "${GZ_PID}"
