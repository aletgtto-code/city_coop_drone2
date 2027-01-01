# Subject2 实施结果与终端运行指南（RESULT.md）

---

## 最新完成步骤：A06（R01）— 场景三，相对完整道路上的移动人员和车辆

- **单条 Ubuntu 终端一键运行命令（Gazebo 动态人车场景 + 全窗口 RViz2 `use_sim_time:=true`，打开先暂停待输入 `y` 才开始仿真）**：
```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a06_launch_all.sh
```
- **事件/轨迹/对照视频生成与校验命令**：
```bash
cd /home/a/city_coop_drone/execute/subject2 && python3 scripts/a06_generate_traffic.py
```
- **关键文件**：`world/events/traffic.yaml`、`world/zones/traffic.sdf`、`rviz/a06_traffic.rviz`、`scripts/a06_{generate_traffic,traffic_driver}.py`、`scripts/a06_launch_all.sh`、`docs/methods/A06.md`；证据：`/home/a/city_coop_drone/review/subject2_review/A06/R01/{traffic_tracks.csv,entry_timeline.mp4,verify_a06.log,checks.csv,manifest.yaml}`。

---

## 已通过并归档步骤历史

- **A05（R01 · `e50a0e4` / `step-A05-R01`）**：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a05_launch_all.sh`
- **A04（R02 · `1974713` / `step-A04-R02`）**：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a04_launch_all.sh`
- **A03（R01 · `cde455c` / `step-A03-R01`）**：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a03_launch_all.sh`
- **A02（R01 · `094f1b2` / `step-A02-R01`）**：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a02_launch_all.sh`
- **A01（R02 · `333c2cf` / `step-A01-R02`）**：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a01_launch_all.sh`
