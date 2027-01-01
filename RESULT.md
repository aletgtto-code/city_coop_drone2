# Subject2 实施结果与终端运行指南（RESULT.md）

> **说明**：本文件随每小步实施同步更新，记录改动文件清单、简要实测结果、运行方式以及可直接复制执行的单条 Ubuntu 终端命令（一键启动全部仿真与可视化软件，并在有仿真过程时默认暂停等待终端输入 `y` 后才正式开始仿真）。

---

## 最新完成步骤：A04（R02）— 场景一，断墙、倾斜墙体与高大碎石路障

### 1. 本步新增与改动文件清单（均隔离于 `/home/a/city_coop_drone/execute/subject2/` 与 `/home/a/city_coop_drone/review/subject2_review/A04/R01/`）

- `/home/a/city_coop_drone/execute/subject2/world/zones/wall.sdf`
- `/home/a/city_coop_drone/execute/subject2/world/zones/wall_meta.yaml`
- `/home/a/city_coop_drone/execute/subject2/rviz/a04_wall.rviz`
- `/home/a/city_coop_drone/execute/subject2/scripts/a04_build_wall_zone.py`
- `/home/a/city_coop_drone/execute/subject2/scripts/a04_launch_all.sh`
- `/home/a/city_coop_drone/execute/subject2/scripts/a04_verify_wall.py`
- `/home/a/city_coop_drone/execute/subject2/docs/methods/A04.md`
- `/home/a/city_coop_drone/execute/subject2/RESULT.md`
- 验收证据：`/home/a/city_coop_drone/review/subject2_review/A04/R02/{wall_profiles.csv,verify_a04.log,checks.csv,manifest.yaml,request.md}` 与 `wall_views/{L_front_blocked,H_shifted_visible,wall_side_profile,wall_overhead,wall_profile_chart}.png`

### 2. A04 R02 简要实测结果

1. **SDF 1.8 `<mesh><scale>` 修复与钢筋锚固**：全部 11 处网格缩放置于 `<geometry><mesh><scale>` 内并经 `ign sdf -p` 校验保留（`bad_visual_scale_children=[]`、`mesh_scales=11`、`ign_sdf_p_scales=11`），W1/W2/W2_post_debris 可视与碰撞精确吻合，钢筋牢固嵌入断口零漂浮。
2. **剖面通行性**：`W1@48m` 顶高 `4.4 m`（2 m 直行受阻，顶部余隙 `5.6 m`，上方爬升可行，后接 `REC_W1` 恢复段）；`W2@62m` 顶高 `11.2 m`（超 10 m 上限，顶部余隙 `-1.2 m`，上方不可行，北侧留出 `5.2 m` 路内净侧隙 / 标称走廊内 `2.2 m`，侧绕可行，后接第二道碎石阻挡）。
3. **墙后可见性双重证明**：3D 射线 `L_front` 被 `W1_main_south` 遮挡、`H_shifted` 无遮挡；Ogre2 实景渲染橙红标记像素数 `L_front_blocked = 0 px`、`H_shifted_visible = 783 px`、`wall_side_profile = 1019 px`、`wall_overhead = 234 px`，缺失洋红贴图 `0.00000`。
4. **一键全窗口、`y` 触发与零残留**：`scripts/a04_launch_all.sh` 输 `n` 保持 `0.0 s`，输 `y` 后推进至 `1.32 s`；`SIGINT (130)`、`q (0)`、`--duration 2 (0)` 退出残留均为 `0`。

### 3. 单条 Ubuntu 终端运行命令（A04）

> 打开 **Ignition Gazebo Fortress 场景一（断墙/倾斜墙/超高残墙/碎石路障）** 与 **预配置全窗口 RViz2**（含 5 个面板及 `L_front_blocked` / `H_shifted_visible` 双路实时相机画面）。启动后默认**暂停**，输入 `y` 回车后开始仿真（`q` 或 `Ctrl+C` 一键递归清理全部进程）。

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a04_launch_all.sh
```

### 4. A04 独立自动化验收复核命令

```bash
cd /home/a/city_coop_drone/execute/subject2 && python3 scripts/a04_verify_wall.py --log /home/a/city_coop_drone/review/subject2_review/A04/R02/verify_a04.log
```

---

## 已通过并归档步骤历史

- **A03（R01 · `cde455c` / `step-A03-R01`）**：13 套 39 张 PBR 贴图 + 21 个非方块 UV/法线 OBJ 网格 + `catalog.csv` + `lighting.yaml` + Ogre2 实景渲染与米制标定（最大误差 1.778%）。
  - 命令：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a03_launch_all.sh`
- **A02（R01 · `094f1b2` / `step-A02-R01`）**：160×120 m 街区总图、光滑坡道高程场、L1–L5 与 L6 零重复签名划分及三维遮挡冲突证明。
  - 命令：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a02_launch_all.sh`
- **A01（R02 · `333c2cf` / `step-A01-R02`）**：任务边界冻结、引擎选型、起步参数表、硬件矩阵与空引擎冷启动/三退出路径零残留。
  - 命令：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a01_launch_all.sh`
