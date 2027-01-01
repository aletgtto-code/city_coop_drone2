#!/usr/bin/env bash
# ==============================================================================
# 文件名称：scripts/a01_launch_all.sh
# 所属步骤：A01（冻结任务边界、工程入口与技术假设）
# 功能说明：
#   提供单条 Ubuntu 终端命令一键启动 A01 全部仿真软件与可视化软件：
#   1. 加载 ROS 2 Humble 环境，并定位 subject2 工程目录（严格隔离，不访问其他工程）；
#   2. 默认以【暂停状态】启动 Ignition Gazebo Fortress 6.18.0（含 GUI 窗口）加载
#      world/a01_empty_engine.sdf；
#   3. 启动 ros_gz_bridge 将 Gazebo 仿真时钟 /world/subject2_a01_empty/clock 桥接至 ROS 2 /clock；
#   4. 启动 scripts/a01_clock_viz_node.py 实时向 RViz2 广播 ENU 2m 基准与仿真状态；
#   5. 启动预配置全窗口的 RViz2（rviz/a01_empty_engine.rviz），一次性展开全部面板；
#   6. 打开后仿真保持暂停不运行，在终端明确提示并等待用户输入 y 后，才调用
#      WorldControl 服务正式解除暂停、开始推进仿真时钟；
#   7. 退出（Ctrl+C 或输入 q）时自动清理所有后台进程，确保无残留仿真/可视化进程。
#
# 可选参数（仅用于自动化测试与独立复核，默认直接运行严格遵循交互式 y 启动）：
#   --headless     无 GUI 模式启动（跳过 Gazebo GUI 与 RViz2 窗口，仅用于自动化验证）
#   --auto-start   跳过 y 键盘等待直接解除暂停（仅用于非交互式脚本回归）
#   --duration N   自动模式下运行 N 秒后自动退出（默认 0 表示持续运行直至手动退出）
# ==============================================================================

set -euo pipefail

# ==================== 第一部分：路径解析与命令行参数处理 ====================
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORLD_FILE="${PROJECT_ROOT}/world/a01_empty_engine.sdf"
RVIZ_CONFIG="${PROJECT_ROOT}/rviz/a01_empty_engine.rviz"
WORLD_NAME="subject2_a01_empty"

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
      echo "[A01][错误] 未知参数：$1" >&2
      exit 2
      ;;
  esac
done

# 核验关键工程文件存在
if [[ ! -f "${WORLD_FILE}" ]]; then
  echo "[A01][错误] 未找到空引擎世界文件：${WORLD_FILE}" >&2
  exit 1
fi
if [[ ! -f "${RVIZ_CONFIG}" ]]; then
  echo "[A01][错误] 未找到 RViz2 配置文件：${RVIZ_CONFIG}" >&2
  exit 1
fi

# ==================== 第二部分：ROS 2 环境加载与子进程回收钩子 ====================
set +u
source /opt/ros/humble/setup.bash
set -u

PIDS=()

# 统一退出清理函数：无论正常退出还是 Ctrl+C，均回收所有已启动进程，杜绝残留
cleanup() {
  trap - EXIT INT TERM
  echo ""
  echo "[A01] 正在关闭所有仿真与可视化进程..."
  for pid in "${PIDS[@]:-}"; do
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
      kill -TERM "${pid}" 2>/dev/null || true
    fi
  done
  sleep 0.6
  for pid in "${PIDS[@]:-}"; do
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
      kill -KILL "${pid}" 2>/dev/null || true
    fi
  done
  wait 2>/dev/null || true
  echo "[A01] 清理完成，已无残留进程。"
}
trap cleanup EXIT INT TERM

# ==================== 第三部分：暂停态启动 Ignition Gazebo ====================
# 注意：严格不传入 -r 参数，使世界加载完毕后默认保持暂停态（sim_time = 0.000 s）
echo "[A01] 工程根目录：${PROJECT_ROOT}"
echo "[A01] 正在以【暂停待命态】启动 Ignition Gazebo Fortress 6.18.0..."

if [[ "${HEADLESS}" -eq 1 ]]; then
  ign gazebo -s -v 2 "${WORLD_FILE}" >/tmp/subject2_a01_gz.log 2>&1 &
else
  ign gazebo -v 2 "${WORLD_FILE}" >/tmp/subject2_a01_gz.log 2>&1 &
fi
GZ_PID=$!
PIDS+=("${GZ_PID}")

# 等待 WorldControl 控制服务上线，确保仿真器核心已完全就绪
echo "[A01] 等待 Ignition Gazebo 控制服务 /world/${WORLD_NAME}/control 就绪..."
READY=0
for _ in $(seq 1 40); do
  if ign service -l 2>/dev/null | grep -q "/world/${WORLD_NAME}/control"; then
    READY=1
    break
  fi
  if ! kill -0 "${GZ_PID}" 2>/dev/null; then
    echo "[A01][错误] Ignition Gazebo 启动异常退出，请查看 /tmp/subject2_a01_gz.log" >&2
    exit 1
  fi
  sleep 0.3
done

if [[ "${READY}" -ne 1 ]]; then
  echo "[A01][错误] 等待 Gazebo 控制服务超时。" >&2
  exit 1
fi
echo "[A01] Ignition Gazebo 已就绪且当前保持【暂停状态】（未开始仿真）。"

# ==================== 第四部分：启动 ROS 2 时钟桥接与可视化全窗口 ====================
# 4.1 桥接 Gazebo 时钟到 ROS 2 /clock 话题
echo "[A01] 启动 ros_gz_bridge 桥接仿真时钟..."
ros2 run ros_gz_bridge parameter_bridge \
  "/world/${WORLD_NAME}/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock" \
  --ros-args -r "/world/${WORLD_NAME}/clock:=/clock" \
  >/tmp/subject2_a01_bridge.log 2>&1 &
BRIDGE_PID=$!
PIDS+=("${BRIDGE_PID}")

# 4.2 启动 A01 时钟状态与 2m 基准面可视化节点
echo "[A01] 启动 A01 RViz2 状态标注节点..."
python3 "${PROJECT_ROOT}/scripts/a01_clock_viz_node.py" >/tmp/subject2_a01_viz.log 2>&1 &
VIZ_PID=$!
PIDS+=("${VIZ_PID}")

# 4.3 在非 headless 模式下，一次性打开预配置好全窗口的 RViz2
if [[ "${HEADLESS}" -eq 0 ]]; then
  echo "[A01] 正在打开预配置全窗口 RViz2 (${RVIZ_CONFIG})..."
  rviz2 -d "${RVIZ_CONFIG}" >/tmp/subject2_a01_rviz.log 2>&1 &
  RVIZ_PID=$!
  PIDS+=("${RVIZ_PID}")
  sleep 1.5
fi

# ==================== 第五部分：暂停等待用户在终端输入 y 才开始仿真 ====================
if [[ "${AUTO_START}" -eq 0 ]]; then
  echo ""
  echo "========================================================================"
  echo "  [A01] 所有仿真软件（Ignition Gazebo）与可视化软件（RViz2 全窗口）已打开！"
  echo "  [A01] 当前仿真处于【暂停状态】，仿真时钟尚未推进。"
  echo "  >>> 请确认界面后，在终端输入 y 并按回车开始仿真（输入 q 退出）："
  echo "========================================================================"
  while true; do
    if ! IFS= read -r USER_INPUT; then
      echo "[A01] 标准输入已结束，保持暂停并退出。"
      exit 0
    fi
    case "${USER_INPUT}" in
      y|Y)
        echo "[A01] 已收到确认指令 'y'，正在解除仿真暂停并开始推进仿真..."
        break
        ;;
      q|Q)
        echo "[A01] 已收到退出指令 'q'，正在安全退出..."
        exit 0
        ;;
      *)
        echo "[A01] 仿真仍处于【暂停状态】。请输入 y 开始仿真，或输入 q 退出："
        ;;
    esac
  done
else
  echo "[A01] 检测到 --auto-start 参数，自动解除仿真暂停..."
fi

# 调用 Ignition Gazebo WorldControl 服务，正式解除暂停（pause: false）
ign service -s "/world/${WORLD_NAME}/control" \
  --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean \
  --timeout 5000 \
  --req 'pause: false' >/dev/null

echo "[A01] 仿真已正式开始运行！可按 Ctrl+C 结束并自动关闭所有软件窗口。"

# ==================== 第六部分：运行保持与定时退出控制 ====================
if [[ "${DURATION}" -gt 0 ]]; then
  sleep "${DURATION}"
  echo "[A01] 已完成设定的 ${DURATION} s 运行时长，正在退出..."
  exit 0
fi

# 持续守护，直到用户按 Ctrl+C 或 Gazebo 主进程退出
wait "${GZ_PID}"
