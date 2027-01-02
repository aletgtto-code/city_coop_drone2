#!/usr/bin/env bash
# ==============================================================================
# 文件名称：scripts/a02_launch_all.sh
# 所属步骤：A02（确定街区总图、道路高程与路线族）
# 功能说明：
#   单条 Ubuntu 终端命令一键启动 A02 全部仿真软件与可视化软件：
#   1. 以【暂停待命态】（不传 -r）启动 Ignition Gazebo Fortress GUI 加载 160x120 m
#      三维街区总图世界 world/a02_site_layout.sdf；
#   2. 直接拉起 /opt/ros/humble/lib/ros_gz_bridge/parameter_bridge 桥接仿真时钟 /clock；
#   3. 启动 scripts/a02_viz_node.py 向 RViz2 发布建筑、道路、四类灾损区、恢复段、
#      L1–L5 2m 高度基准路线（含坡道起伏）、双机初位与 P1/P2 冲突风险点；
#   4. 以 use_sim_time:=true 打开预配置全窗口 RViz2（rviz/a02_site_layout.rviz）；
#   5. 打开后保持仿真暂停，终端明确提示并等待用户输入 y 才解除暂停开始仿真；
#   6. 任意退出方式（q、Ctrl+C/SIGINT、SIGTERM、--duration）均递归回收全部子孙进程树，
#      确保系统零残留进程。
# ==============================================================================

set -euo pipefail

# ==================== 第一部分：路径定义与参数解析 ====================
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORLD_FILE="${PROJECT_ROOT}/world/a02_site_layout.sdf"
RVIZ_CONFIG="${PROJECT_ROOT}/rviz/a02_site_layout.rviz"
BRIDGE_BIN="/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge"
WORLD_NAME="subject2_a02_site"
# Gazebo 从工程内的 world 目录解析可移植 OBJ 相对路径。
export IGN_GAZEBO_RESOURCE_PATH="${PROJECT_ROOT}/world${IGN_GAZEBO_RESOURCE_PATH:+:${IGN_GAZEBO_RESOURCE_PATH}}"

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
      echo "[A02][错误] 未知参数：$1" >&2
      exit 2
      ;;
  esac
done

for req_file in "${WORLD_FILE}" "${RVIZ_CONFIG}"; do
  if [[ ! -f "${req_file}" ]]; then
    echo "[A02][错误] 缺少必需文件：${req_file}（请先运行 python3 scripts/a02_build_site_and_routes.py）" >&2
    exit 1
  fi
done
if [[ ! -x "${BRIDGE_BIN}" ]]; then
  echo "[A02][错误] 未找到 parameter_bridge：${BRIDGE_BIN}" >&2
  exit 1
fi

# ==================== 第二部分：ROS 2 环境与递归进程树零残留回收 ====================
set +u
source /opt/ros/humble/setup.bash
set -u

PIDS=()

# 每个持久进程都独立成组。Gazebo 的 server 与 GUI 分开启动，
# 以便直接回收两者，避免 Fortress 双进程包装器先退出而留下孤儿。
cleanup() {
  local exit_code=$?
  trap - EXIT INT TERM
  local pid
  for pid in "${PIDS[@]}"; do
    kill -TERM -- "-${pid}" 2>/dev/null || true
  done
  for _ in $(seq 1 35); do
    local any_alive=0
    for pid in "${PIDS[@]}"; do
      if kill -0 -- "-${pid}" 2>/dev/null; then
        any_alive=1
        break
      fi
    done
    [[ "${any_alive}" -eq 0 ]] && break
    sleep .1
  done
  for pid in "${PIDS[@]}"; do
    kill -KILL -- "-${pid}" 2>/dev/null || true
    wait "${pid}" 2>/dev/null || true
  done
  echo "[A02] 仿真、桥接与可视化进程组已回收。"
  exit "${exit_code}"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# ==================== 第三部分：暂停态启动 Ignition Gazebo 街区总图世界 ====================
echo "[A02] 正在以【暂停待命态】启动 Ignition Gazebo Fortress 加载 160x120 m 街区总图..."
setsid ign gazebo -s -v 2 "${WORLD_FILE}" >/tmp/subject2_a02_gz.log 2>&1 &
GZ_PID=$!
PIDS+=("${GZ_PID}")

READY=0
for _ in $(seq 1 45); do
  if ign service -l 2>/dev/null | grep -q "/world/${WORLD_NAME}/control"; then
    READY=1
    break
  fi
  if ! kill -0 "${GZ_PID}" 2>/dev/null; then
    echo "[A02][错误] Ignition Gazebo 启动异常退出，请查看 /tmp/subject2_a02_gz.log" >&2
    exit 1
  fi
  sleep 0.3
done
if [[ "${READY}" -ne 1 ]]; then
  echo "[A02][错误] 等待 Gazebo 控制服务 /world/${WORLD_NAME}/control 超时。" >&2
  exit 1
fi
echo "[A02] Ignition Gazebo 已就绪且保持【暂停状态】。"

# ==================== 第四部分：启动时钟桥接、总图可视化节点与全窗口 RViz2 ====================
setsid "${BRIDGE_BIN}" \
  "/world/${WORLD_NAME}/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock" \
  --ros-args -r "/world/${WORLD_NAME}/clock:=/clock" \
  >/tmp/subject2_a02_bridge.log 2>&1 &
PIDS+=("$!")

setsid python3 "${PROJECT_ROOT}/scripts/a02_viz_node.py" >/tmp/subject2_a02_viz.log 2>&1 &
PIDS+=("$!")

if [[ "${HEADLESS}" -eq 0 ]]; then
  # 服务端保持暂停，再分别挂接两个可视化进程。
  setsid ign gazebo -g -v 2 "${WORLD_FILE}" >/tmp/subject2_a02_gui.log 2>&1 &
  PIDS+=("$!")
  echo "[A02] 正在打开预配置全窗口 RViz2 (${RVIZ_CONFIG}，use_sim_time:=true)..."
  setsid rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true >/tmp/subject2_a02_rviz.log 2>&1 &
  PIDS+=("$!")
  sleep 1.5
fi

# ==================== 第五部分：暂停等待用户输入 y 才正式开始仿真 ====================
if [[ "${AUTO_START}" -eq 0 ]]; then
  echo ""
  echo "========================================================================"
  echo "  [A02] 所有仿真软件（Ignition Gazebo 街区总图）与可视化软件（RViz2 全窗口）已打开！"
  echo "  [A02] 当前仿真处于【暂停状态】，仿真时钟尚未推进。"
  echo "  >>> 请检查 160x120m 街区、坡道、四区与路线后，输入 y 并按回车开始仿真（输入 q 退出）："
  echo "========================================================================"
  while true; do
    if ! IFS= read -r USER_INPUT; then
      echo "[A02] 标准输入结束，保持暂停并退出。"
      exit 0
    fi
    case "${USER_INPUT}" in
      y|Y)
        echo "[A02] 已收到确认指令 'y'，正在解除仿真暂停并开始仿真..."
        break
        ;;
      q|Q)
        echo "[A02] 已收到退出指令 'q'，正在安全退出..."
        exit 0
        ;;
      *)
        echo "[A02] 仿真仍处于【暂停状态】。请输入 y 开始仿真，或输入 q 退出："
        ;;
    esac
  done
else
  echo "[A02] 检测到 --auto-start 参数，自动解除仿真暂停..."
fi

ign service -s "/world/${WORLD_NAME}/control" \
  --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean \
  --timeout 5000 \
  --req 'pause: false' >/dev/null

echo "[A02] 仿真已正式开始运行！按 Ctrl+C 结束并自动回收全部进程。"

if [[ "${DURATION}" -gt 0 ]]; then
  sleep "${DURATION}"
  exit 0
fi

# 运行中也读取 q，终端关闭后继续等待服务进程退出。
while kill -0 "${GZ_PID}" 2>/dev/null; do
  if IFS= read -r -t .25 USER_INPUT; then
    case "${USER_INPUT}" in q|Q) exit 0 ;; esac
  elif [[ $? -eq 1 ]]; then
    break
  fi
done
wait "${GZ_PID}"
