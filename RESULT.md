# Subject2 实施结果与终端运行指南（RESULT.md）

> **说明**：本文件随每小步实施同步更新，记录改动文件清单、简要实测结果、运行方式以及可直接复制执行的单条 Ubuntu 终端命令（一键启动全部仿真与可视化软件，并在有仿真过程时默认暂停等待终端输入 `y` 后才正式开始仿真）。

---

## 当前完成步骤：A01（R02）— 冻结任务边界、工程入口与技术假设

### 1. 本步改动与新增文件清单（均隔离于 `/home/a/city_coop_drone/execute/subject2/` 与 `/home/a/city_coop_drone/review/subject2_review/A01/R02/`）

- **计划文档更新（V1.0 → V1.1）**：
  - `/home/a/city_coop_drone/plans/subject2_plans/城市灾后高低空双无人机协同巡线导航实施与验收计划.md`（新增第 1.2 节第 6 条：逐块中文代码注释、单条终端命令一键打开全套仿真与可视化软件、打开后先暂停待输入 `y` 才开始仿真、`RESULT.md` 输出及每步验收通过后即时推送 `city_coop_drone2`）
- **工程冻结配置与文档**：
  - `/home/a/city_coop_drone/execute/subject2/.gitignore`
  - `/home/a/city_coop_drone/execute/subject2/docs/scope.md`
  - `/home/a/city_coop_drone/execute/subject2/docs/methods/A01.md`
  - `/home/a/city_coop_drone/execute/subject2/config/criteria.yaml`
  - `/home/a/city_coop_drone/execute/subject2/env/versions.lock`
  - `/home/a/city_coop_drone/execute/subject2/RESULT.md`
- **仿真世界、全窗口可视化配置与脚本（全部逐块中文注释）**：
  - `/home/a/city_coop_drone/execute/subject2/world/a01_empty_engine.sdf`
  - `/home/a/city_coop_drone/execute/subject2/rviz/a01_empty_engine.rviz`
  - `/home/a/city_coop_drone/execute/subject2/scripts/a01_clock_viz_node.py`
  - `/home/a/city_coop_drone/execute/subject2/scripts/a01_launch_all.sh`
  - `/home/a/city_coop_drone/execute/subject2/scripts/a01_verify_engine.py`
- **A01 R02 验收证据（保留 R01 历史证据不动）**：
  - `/home/a/city_coop_drone/review/subject2_review/A01/R02/startup.log`
  - `/home/a/city_coop_drone/review/subject2_review/A01/R02/hardware_matrix.csv`
  - `/home/a/city_coop_drone/review/subject2_review/A01/R02/checks.csv`
  - `/home/a/city_coop_drone/review/subject2_review/A01/R02/manifest.yaml`
  - `/home/a/city_coop_drone/review/subject2_review/A01/R02/request.md`

### 2. 简要实测结果（与 `A01/R02/startup.log` 及 `checks.csv` 逐项严格一致）

1. **目录与范围隔离**：扫描工程目录 `10` 个文本文件，零旧工程目录引用、零旧 26×26 双桥入口、零默认全向点云或云台学习依赖。
2. **仿真引擎锁定**：锁定 **Ignition Gazebo Fortress 6.18.0 + ROS 2 Humble + RViz2 11.2.29**（附与 Gazebo Harmonic 等价路径/命令映射表），GPU 为 NVIDIA RTX 3050 Ti（4096 MiB VRAM，Driver 595.112.13），磁盘可用 90 GiB。
3. **空引擎双次冷启动实测**：
   - Cold Start #1：暂停初态时钟 `0.000 s` → 解除暂停推进至 `[0.41, 0.81, 1.21, 1.61, 2.02] s`（累计推进 `1.610 s`）→ 重置后单步探针 `0.010 s` → 再推进至 `0.650 s`（PASS）；
   - Cold Start #2：暂停初态时钟 `0.000 s` → 解除暂停推进至 `[0.42, 0.82, 1.21, 1.61, 2.01] s`（累计推进 `1.590 s`）→ 重置后单步探针 `0.010 s` → 再推进至 `0.650 s`（PASS）。
4. **`y` 键触发启动机制与三路径零残留清理实测（R02 整改核心）**：
   - 路径 1（`y` 键触发 + 仅向 `bash` 主进程发 `SIGINT`）：输入 `n` 时仿真时钟保持 `0.000 s`，输入 `y` 后时钟推进至 `0.820 s`，`SIGINT` 退出码 `130`，递归清理后残留进程数 `0`（PASS）；
   - 路径 2（输入 `q` 退出）：退出码 `0`，递归清理后残留进程数 `0`（PASS）；
   - 路径 3（`--headless --auto-start --duration 2` 自然退出）：退出码 `0`，递归清理后残留进程数 `0`（PASS）；
   - GUI 实测：直接调用 `parameter_bridge` 可执行文件并以 `use_sim_time:=true` 启动全窗口 RViz2，`q` 与 `SIGINT` 退出后均零残留进程。

### 3. 单条 Ubuntu 终端运行命令（A01）

> **运行效果**：直接一条命令同时打开 **Ignition Gazebo Fortress GUI** 与 **预配置全窗口 RViz2**（启用 `use_sim_time:=true`，默认展开 Displays、Selection、Tool Properties、Views、Time 面板及 3D ENU/2m 基准标牌）。打开后仿真默认保持**暂停状态**，请在终端输入 `y` 并按回车后再正式开始仿真（输入 `q` 或按 `Ctrl+C` 一键安全退出并递归清理全部进程树）。

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a01_launch_all.sh
```

### 4. 独立自动化验收复核命令（供 Reviewer 复测）

```bash
cd /home/a/city_coop_drone/execute/subject2 && python3 scripts/a01_verify_engine.py --log /home/a/city_coop_drone/review/subject2_review/A01/R02/startup.log
```
