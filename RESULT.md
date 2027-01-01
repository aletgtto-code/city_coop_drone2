# Subject2 实施结果与终端运行指南（RESULT.md）

> **说明**：本文件随每小步实施同步更新，记录改动文件清单、简要实测结果、运行方式以及可直接复制执行的单条 Ubuntu 终端命令（一键启动全部仿真与可视化软件，并在有仿真过程时默认暂停等待终端输入 `y` 后才正式开始仿真）。

---

## 最新完成步骤：A02（R01）— 确定街区总图、道路高程与路线族

### 1. 本步新增与改动文件清单（均隔离于 `/home/a/city_coop_drone/execute/subject2/` 与 `/home/a/city_coop_drone/review/subject2_review/A02/R01/`）

- **灾前路面高程、街区与路线族资产**：
  - `/home/a/city_coop_drone/execute/subject2/world/base/road_surface.npz`（0.5 m 分辨率 `241×321` 灾前路面高程与道路掩码）
  - `/home/a/city_coop_drone/execute/subject2/world/base/road_surface.yaml`（高程网格格式与光滑坡道解析公式元数据）
  - `/home/a/city_coop_drone/execute/subject2/world/zones.yaml`（160×120 m 路网、14 栋建筑、四类灾损区、4 处等待区、3 处恢复段、起终缓冲、双机初位与 P1/P2 冲突对）
  - `/home/a/city_coop_drone/execute/subject2/routes/anchors.yaml`（L1–L5 开发路线与 L6 隔离未见路线生成器）
- **三维街区总图、全窗口 RViz2 与逐块注释代码**：
  - `/home/a/city_coop_drone/execute/subject2/world/a02_site_layout.sdf`
  - `/home/a/city_coop_drone/execute/subject2/rviz/a02_site_layout.rviz`
  - `/home/a/city_coop_drone/execute/subject2/scripts/a02_build_site_and_routes.py`
  - `/home/a/city_coop_drone/execute/subject2/scripts/a02_viz_node.py`
  - `/home/a/city_coop_drone/execute/subject2/scripts/a02_launch_all.sh`
  - `/home/a/city_coop_drone/execute/subject2/scripts/a02_verify_layout.py`
  - `/home/a/city_coop_drone/execute/subject2/docs/methods/A02.md`
  - `/home/a/city_coop_drone/execute/subject2/RESULT.md`
- **A02 R01 验收证据**：
  - `/home/a/city_coop_drone/review/subject2_review/A02/R01/site_plan.png`
  - `/home/a/city_coop_drone/review/subject2_review/A02/R01/split_manifest.csv`
  - `/home/a/city_coop_drone/review/subject2_review/A02/R01/verify_a02.log`
  - `/home/a/city_coop_drone/review/subject2_review/A02/R01/checks.csv`
  - `/home/a/city_coop_drone/review/subject2_review/A02/R01/manifest.yaml`
  - `/home/a/city_coop_drone/review/subject2_review/A02/R01/request.md`

### 2. A02 简要实测结果（与 `A02/R01/verify_a02.log` 及 `checks.csv` 严格一致）

1. **街区与灾前道路高程**：构建 `160 m × 120 m` 城市街区（2 条平行主干道 + 3 条横向连接路 + 1 条中东支路 + 14 栋 19–28 m 建筑），东连接路光滑坡道峰值 `1.60 m`、`road_surface.npz`（`241×321`）相邻步最大高差 `[0.0832, 0.0523] m`，`world/a02_site_layout.sdf` 校验 `Valid.`。
2. **走廊净空与不穿楼**：全部 17 条路线（L1–L5 + 12 条 L6 未见路线）至建筑最小水平距离 `8.0 m`，兼容 5.0 m 最大走廊半宽变体后仍余 `3.0 m` 安全余量。
3. **四区与路线划分零重复**：`site_plan.png`（`281,553` 字节）清晰标定四区（`Z1_WALL`～`Z4_SEQUENCE`）、等待区、恢复段、双机初位（`L z=2 m / H z=20 m`）及全部路线终点；`split_manifest.csv` 中 L1–L5 开发集（5 条）与 L6 隔离测试集（12 条，种子 `6001..6012`）拓扑签名零重合、全唯一。
4. **三维视线遮挡冲突证明**：在 H 合法高度带 `15–25 m`（建筑外扩 2 m）穷举扫描 `2,689` 个合法机位，仅见 `P1` 共 `443` 个、仅见 `P2` 共 `704` 个、**同时见 `P1` 与 `P2` 为 `0` 个**。
5. **一键全窗口可视化、`y` 键触发与三退出路径零残留**：`scripts/a02_launch_all.sh` 打开 Gazebo 街区总图 + `use_sim_time:=true` 全窗口 RViz2 后保持暂停（输入 `n` 时钟 `0.0 s`），输入 `y` 后推进仿真；`SIGINT`、`q`、`--duration 2` 及 GUI 退出后残留进程数均为 `0`。

### 3. 单条 Ubuntu 终端运行命令（A02）

> **运行效果**：一条命令同时打开 **Ignition Gazebo Fortress 160×120 m 三维街区总图** 与 **预配置全窗口 RViz2**（启用 `use_sim_time:=true`，默认展开全部 5 个面板并显示 14 栋建筑、四类灾损区、恢复段、L1–L5 三维 2 m 基准路线与 P1/P2 冲突点）。打开后保持**暂停状态**，在终端输入 `y` 并按回车后才正式开始仿真（输入 `q` 或 `Ctrl+C` 一键递归清理全部进程）。

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a02_launch_all.sh
```

### 4. A02 独立自动化验收复核命令（供 Reviewer 复测）

```bash
cd /home/a/city_coop_drone/execute/subject2 && python3 scripts/a02_verify_layout.py --log /home/a/city_coop_drone/review/subject2_review/A02/R01/verify_a02.log
```

---

## 已通过并归档步骤历史

- **A01（R02，已通过验收并推送 `city_coop_drone2` · 提交 `333c2cf` · 标签 `step-A01-R02`）**：冻结任务边界、三目录隔离、Ignition Gazebo Fortress 6.18.0 引擎选型、`config/criteria.yaml`、`env/versions.lock`、硬件待核实矩阵及空引擎双次冷启动/三退出路径零残留。
  - A01 单条终端运行命令：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a01_launch_all.sh`
