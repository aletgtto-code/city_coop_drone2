#!/usr/bin/env bash
# A08 一键打开双机 Gazebo 与预配置 RViz。仿真前等待 y，退出关停本次进程组。
set -euo pipefail
project="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
headless=0
auto=0
duration=0
profile=demo
output=""
while (($#)); do
  case "$1" in
    --headless) headless=1; shift ;;
    --auto-start) auto=1; shift ;;
    --duration) duration="${2:?需要持续秒数}"; shift 2 ;;
    --profile) profile="${2:?需要用例名称}"; shift 2 ;;
    --output) output="${2:?需要输出目录}"; shift 2 ;;
    *) echo "[A08] 未知参数 $1" >&2; exit 2 ;;
  esac
done
[[ "$duration" =~ ^[0-9]+$ ]] || { echo "[A08] --duration 使用非负整数秒" >&2; exit 2; }
if [[ -z "$output" ]]; then
  output="$(mktemp -d "${TMPDIR:-/tmp}/subject2-a08.XXXXXXXX")"
else
  mkdir -p "$output"
  output="$(realpath "$output")"
  [[ ! -e "$output/open_field.sdf" ]] || { echo "[A08] 请用新的证据目录 $output" >&2; exit 2; }
fi

# 独立缓存只保存可重建的编译产物。并发时用文件锁保护首轮编译配置。
build="${XDG_CACHE_HOME:-$HOME/.cache}/subject2/a08-flight"
mkdir -p "$build"
(
  flock 9
  cmake -S "$project/src/flight" -B "$build" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$build" -j 2
) 9>"$build/build.lock" >"$output/build.log" 2>&1 || { cat "$output/build.log" >&2; exit 1; }

# ROS 与 Ignition 使用本轮隔离的时钟/主题。路径留在进程记录供复核重放。
set +u
source /opt/ros/humble/setup.bash
set -u
export IGN_GAZEBO_RESOURCE_PATH="$project/models/airframe:$project/world:${IGN_GAZEBO_RESOURCE_PATH:-}"
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$build:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}"
export IGN_PARTITION="${IGN_PARTITION:-subject2-a08-$$}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$((20 + $$ % 70))}"
printf '%s\n' "$IGN_PARTITION" >"$output/ign_partition"
printf '%s\n' "$ROS_DOMAIN_ID" >"$output/ros_domain_id"
printf '[A08] 本次运行记录 %s\n' "$output"
python3 "$project/scripts/a08_world.py" --profile "$profile" --output "$output"

# 每个子系统有自己的进程组，只回收本次启动的 Gazebo、桥、RViz 和诊断进程。
groups=()
roots=()
declare -A group_recorded=()
record_group() {
  local name="$1" pg="$2"
  if [[ -z "${group_recorded[$pg]+tracked}" ]]; then
    groups+=("$pg")
    group_recorded["$pg"]=1
    printf '%s,%s\n' "$name" "$pg" >>"$output/process_groups.csv"
  fi
}
record_gazebo_children() {
  local parent="$1" child pg
  # Fortress 的 Ruby 入口把 server/GUI 放入额外进程组，需递归登记。
  while read -r child pg; do
    [[ -n "${child:-}" && -n "${pg:-}" ]] || continue
    if [[ "$child" == "$pg" ]]; then record_group gazebo "$pg"; fi
    record_gazebo_children "$child"
  done < <(ps -o pid=,pgid= --ppid "$parent" || true)
}
cleanup() {
  local status=$?
  trap - EXIT INT TERM
  if (("${#roots[@]}")); then record_gazebo_children "${roots[0]}"; fi
  for ((i=${#groups[@]}-1; i>=0; --i)); do
    kill -TERM -- "-${groups[i]}" 2>/dev/null || true
  done
  for _ in {1..30}; do
    local alive=0
    for p in "${groups[@]}"; do
      kill -0 -- "-$p" 2>/dev/null && alive=1
    done
    ((alive)) || break
    sleep 0.1
  done
  for p in "${groups[@]}"; do kill -KILL -- "-$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start() {
  local log="$1"
  shift
  setsid "$@" >"$output/$log.log" 2>&1 &
  roots+=("$!")
  record_group "$log" "$!"
}

world=subject2_a08_open
control="/world/$world/control"
gz_args=(gazebo -v 2)
if ((headless)); then gz_args+=(-s); fi
start gazebo ign "${gz_args[@]}" "$output/open_field.sdf"
gazebo_pid="${roots[0]}"
# 使用 Ubuntu 基础命令查找精确服务名，不依赖开发环境工具。
ready=0
for _ in {1..80}; do
  if services="$(ign service -l 2>/dev/null)" && grep -Fxq -- "$control" <<<"$services"; then
    ready=1
    break
  fi
  kill -0 "$gazebo_pid" 2>/dev/null || break
  sleep 0.25
done
((ready)) || { cat "$output/gazebo.log" >&2; exit 1; }
start bridge /opt/ros/humble/lib/ros_gz_bridge/parameter_bridge \
  "/world/$world/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock" \
  "/L/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry" \
  "/H/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry" \
  --ros-args -r "/world/$world/clock:=/clock"
if ((!headless)); then
  start viz python3 "$project/scripts/a08_viz.py" --ros-args -p use_sim_time:=true
  start rviz rviz2 -d "$project/rviz/a08_dual.rviz" --ros-args -p use_sim_time:=true
  sleep 2
  for p in "${roots[@]}"; do kill -0 "$p" 2>/dev/null || { echo "[A08] 启动失败，请查 $output" >&2; exit 1; }; done
fi
record_gazebo_children "$gazebo_pid"
if ((!auto)); then
  echo "[A08] 仿真保持暂停。请输入 y 并回车开始，或输入 q 退出。"
  while IFS= read -r answer; do
    case "$answer" in
      y) break ;;
      q) exit 0 ;;
      *) echo "[A08] 仍暂停。请输入 y 或 q。" ;;
    esac
  done
  [[ "${answer:-}" == y ]] || exit 0
fi
# 只有 WorldControl 确认成功后才报告仿真推进。
reply="$(ign service -s "$control" --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean --timeout 5000 --req 'pause: false')"
grep -Fxq 'data: true' <<<"$reply" || { echo "[A08] Gazebo 未确认解除暂停" >&2; exit 1; }
echo "[A08] 仿真已开始。输入 q 或按 Ctrl+C 退出。"
deadline=$((SECONDS+duration))
while kill -0 "$gazebo_pid" 2>/dev/null; do
  if ((duration && SECONDS >= deadline)); then exit 0; fi
  if IFS= read -r -t .2 answer && [[ "$answer" == q ]]; then exit 0; fi
  sleep .1
done
wait "$gazebo_pid"
