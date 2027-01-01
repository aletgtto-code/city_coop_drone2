# Subject2 实施结果与终端运行指南（RESULT.md）

> **说明**：本文件随每小步实施同步更新，记录改动文件清单、简要实测结果、运行方式以及可直接复制执行的单条 Ubuntu 终端命令（一键启动全部仿真与可视化软件，并在有仿真过程时默认暂停等待终端输入 `y` 后才正式开始仿真）。

---

## 最新完成步骤：A03（R01）— 完成道路、建筑和灾损资产样板

### 1. 本步新增与改动文件清单（均隔离于 `/home/a/city_coop_drone/execute/subject2/` 与 `/home/a/city_coop_drone/review/subject2_review/A03/R01/`）

- **资产库、台账与光照基准**：
  - `/home/a/city_coop_drone/execute/subject2/world/assets/textures/`（13 套 × 3 通道 = 39 张 512×512 PBR 贴图）
  - `/home/a/city_coop_drone/execute/subject2/world/assets/meshes/`（21 个带 UV 与顶点法线的非方块 OBJ 网格）
  - `/home/a/city_coop_drone/execute/subject2/world/assets/catalog.csv`（14 类资产米制台账，显式分离碰撞与遮挡几何）
  - `/home/a/city_coop_drone/execute/subject2/world/lighting.yaml`（日照、阴影、环境与曝光基准）
- **样板世界、全窗口 RViz2 与逐块注释代码**：
  - `/home/a/city_coop_drone/execute/subject2/world/a03_asset_showcase.sdf`
  - `/home/a/city_coop_drone/execute/subject2/rviz/a03_assets.rviz`
  - `/home/a/city_coop_drone/execute/subject2/scripts/a03_generate_assets.py`
  - `/home/a/city_coop_drone/execute/subject2/scripts/a03_launch_all.sh`
  - `/home/a/city_coop_drone/execute/subject2/scripts/a03_capture_and_verify.py`
  - `/home/a/city_coop_drone/execute/subject2/docs/methods/A03.md`
  - `/home/a/city_coop_drone/execute/subject2/RESULT.md`
- **A03 R01 验收证据**：
  - `/home/a/city_coop_drone/review/subject2_review/A03/R01/materials/{top_down,closeup_fracture,closeup_curb_road,airborne_oblique}.png`
  - `/home/a/city_coop_drone/review/subject2_review/A03/R01/scale_overlay.png`
  - `/home/a/city_coop_drone/review/subject2_review/A03/R01/verify_a03.log`
  - `/home/a/city_coop_drone/review/subject2_review/A03/R01/checks.csv`
  - `/home/a/city_coop_drone/review/subject2_review/A03/R01/manifest.yaml`
  - `/home/a/city_coop_drone/review/subject2_review/A03/R01/request.md`

### 2. A03 简要实测结果（与 `A03/R01/verify_a03.log` 及 `checks.csv` 严格一致）

1. **资产台账、贴图与接地校验**：`catalog.csv` 共 `14` 类资产（来源/许可/尺寸/碰撞与遮挡分离几何全齐）；`21` 个 OBJ 网格全部合法且独立落地资产 `floating_or_sunk=[]`；`39` 张 PBR 贴图零纯色退化。
2. **米制参照尺寸误差（门槛 ≤5%）**：道路宽 `12.000 m (0.00%)`、路缘高 `0.180 m (0.00%)`、门洞宽 `1.200 m (0.00%)`、门洞高 `2.200 m (0.00%)`、参考车长 `4.580 m (1.778%)`、车宽 `1.800 m (0.00%)`、车高 `1.500 m (0.00%)`。
3. **Ignition Gazebo Ogre2 实景渲染**：4 视角原图清晰呈现沥青骨料裂缝、斑马线/双黄线、0.18 m 倒角路缘石、真三维凹入玻璃窗与 1.2×2.2 m 门洞、锯齿断裂残墙与弯曲锈蚀钢筋、支墩支撑的倾斜断板、分级碎石粉尘堆、参考轿车、行道树与阴影；平均亮度 `[87.25, 118.68, 91.27, 106.79]`，洋红缺贴图 `0.00000`，过曝 `0.0%`。
4. **一键全窗口启动、`y` 键触发与零残留**：输 `n` 时 `0.0 s` 保持暂停，输 `y` 后推进至 `1.32 s`；`SIGINT (130)`、`q (0)`、`--duration 2 (0)` 及 GUI 退出后残留进程数均为 `0`。

### 3. 单条 Ubuntu 终端运行命令（A03）

> **运行效果**：一条命令同时打开 **Ignition Gazebo Fortress 资产样板（Ogre2 实景 PBR 材质）** 与 **预配置全窗口 RViz2**（含 5 个面板及两路实时 Gazebo 相机画面）。打开后保持**暂停状态**，在终端输入 `y` 并按回车后才正式解除暂停开始仿真（输入 `q` 或 `Ctrl+C` 一键递归清理全部进程）。

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a03_launch_all.sh
```

### 4. A03 独立自动化复核命令

```bash
cd /home/a/city_coop_drone/execute/subject2 && python3 scripts/a03_capture_and_verify.py --log /home/a/city_coop_drone/review/subject2_review/A03/R01/verify_a03.log
```

---

## 已通过并归档步骤历史

- **A02（R01，已通过验收并推送 `city_coop_drone2` · 提交 `094f1b2` · 标签 `step-A02-R01`）**：160×120 m 街区总图、光滑坡道高程场、四类灾损区/等待/恢复段、L1–L5 与 L6 零重复签名划分及三维遮挡冲突证明。
  - A02 单条终端运行命令：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a02_launch_all.sh`
- **A01（R02，已通过验收并推送 `city_coop_drone2` · 提交 `333c2cf` · 标签 `step-A01-R02`）**：任务边界冻结、引擎选型、起步参数表、硬件矩阵与空引擎冷启动/三退出路径零残留。
  - A01 单条终端运行命令：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a01_launch_all.sh`
