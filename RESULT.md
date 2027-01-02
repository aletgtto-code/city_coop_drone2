# Subject2 实施结果与终端运行指南（RESULT.md）

> **统一交互规范（计划 V1.2 第 1.2 节第 6 条）**：下面每条单行 Ubuntu 终端命令均一次性打开对应小步的 **Ignition Gazebo Fortress GUI** 与 **预配置全窗口 RViz2**（`use_sim_time:=true`，全部面板默认展开）。打开后仿真默认保持**暂停状态**，请在终端检查窗口后输入 **`y`** 并按回车，才正式解除暂停并开始仿真（输入 `q` 或按 `Ctrl+C` 一键递归关闭全部进程树，确保零残留）。

---

## A02 R03 街区灾损与固定视锥

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a02_launch_all.sh
```

Gazebo 和已配置的 RViz2 双窗开启后，输入 `y` 回车运行。14 栋楼实装顶高 7.5–12.0 m，街角残核 11.15 m。近地走廊上限 8 m，H 观测带 14–18 m，初高 16 m。696,249 个位置按 1° 扫描偏航，以 50° 固定下俯验证 P1/P2 同帧无遮挡位置数为 0，无楼体对照为 8,816。道路高程与 17 条路线签名与 R01 一致。楼层按残核重新分配，设备贴合后翼屋面，斜板按真实顶点落在残核上。暂停和运行中均可输入 `q`。

更新 `config/criteria.yaml`、`world/zones.yaml`、`world/a02_site_layout.sdf`、A02 生成与核验脚本及[方法说明](docs/methods/A02.md)。证据位于验收目录 A02/R03。

---

## A03 R03 破损立面与半塌建筑样板

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a03_launch_all.sh
```

Gazebo 和预配置 RViz2 双窗开启后输入 `y`。半塌样板顶高 11.5 m、层距 2.90 m，坡脚与八块碎石接地 0.18 m。23 个 OBJ、39 张 PBR 贴图、9 项米制参照通过本地核验，最大误差 4.444%。Ogre2 六路原图、尺度叠图和三退出记录归档到验收目录 A03/R03。

更新 `world/a03_asset_showcase.sdf`、`world/assets/catalog.csv`、独立残边与砖芯 OBJ、三张基础立面贴图、RViz2 立面相机与 A03 生成、启动及校验脚本和[方法说明](docs/methods/A03.md)。

---

## A04-R04 wall 场景

W1 顶高 4.4/4.1 m，W2 顶高 9.2 m，北侧余宽 5.2 m，墙后碎石 2.9 m。 南侧 W2 裙坡接 BLDG_S2，北侧 W1 接 BLDG_IW_S。H 在 16 m 同框辨认橙红 M1 和蓝色 M2。L 墙前 M1 为 0 像素。

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a04_launch_all.sh
```

运行入口同时打开 Gazebo 和预配置 RViz2，暂停待 `y`，证据在 A04/R04。本轮将 W1 剖面图顶部余隙按 8.0 − 4.4 计算为 3.6 m，并重跑完整核验。墙体世界、元数据及共用函数行为保持原版。 更新[方法说明](docs/methods/A04.md)。

---

## A05-R03 slab 场景

S1/S2 顶高 9.0 m，S1 通高 2.87 m、S2 净空 0.80 m、S3 夹层 2.65 m。 西侧 BLDG_W1/W2 的断板过渡由独立网格接到承重墩，保留主通道模型的 16 个分块碰撞。正、反例俯视在 17 m，低位观测区分中空与垂梁堵塞。

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a05_launch_all.sh
```

运行入口同时打开 Gazebo 和预配置 RViz2，暂停待 `y`，证据在 A05/R03。按计划 V1.3 第 11.1 节第 4 条复用。原轮次的几何、图件、录像和运行证据已通过独立技术复测；阻塞来自 A04-R03 的剖面标注。A04-R04 仅改该标注、注释和本步归档，场景和共用函数行为一致。 本轮证据来自 A05/R02，按字节核对，签发状态以本轮独立复核为准。 更新[方法说明](docs/methods/A05.md)。

---

## A06-R03 traffic 场景

四组 804 行，种子 20270106，6 s 分叉，15.2–20 s 为清空段。 事件轨迹复用冻结的平滑函数，并以总图的 14 栋楼复核。场景使用新伤损楼与 16 m 预置观察点；入口视频验证分叉前后。

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a06_launch_all.sh
```

运行入口同时打开 Gazebo 和预配置 RViz2，暂停待 `y`，证据在 A06/R03。按计划 V1.3 第 11.1 节第 4 条复用。原轮次的几何、图件、录像和运行证据已通过独立技术复测；阻塞来自 A04-R03 的剖面标注。A04-R04 仅改该标注、注释和本步归档，场景和共用函数行为一致。 本轮证据来自 A06/R02，按字节核对，签发状态以本轮独立复核为准。 更新[方法说明](docs/methods/A06.md)。

---

## A07-R03 sequence 场景

北路三处废墟顶高 4.2/5.3/3.6 m，间隔 10/32 m。 残核来自实际 BLDG_IE_N 碰撞和可视组件。以 14–18 m、50° 固定俯仰与有限视锥扫全街区，开发需求 7001、7002 各有独立见证。

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a07_launch_all.sh
```

运行入口同时打开 Gazebo 和预配置 RViz2，暂停待 `y`，证据在 A07/R03。按计划 V1.3 第 11.1 节第 4 条复用。原轮次的几何、图件、录像和运行证据已通过独立技术复测；阻塞来自 A04-R03 的剖面标注。A04-R04 仅改该标注、注释和本步归档，场景和共用函数行为一致。 本轮证据来自 A07/R02，按字节核对，签发状态以本轮独立复核为准。 更新[方法说明](docs/methods/A07.md)。

---

## A12 R01 冻结街区、五档切片与整街复跑

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a12_launch_all.sh
```

默认打开完整 L5 的 Gazebo 和 RViz2 两窗。确认两窗后输入 `y` 回车开始，按 `Ctrl+C` 或输入 `q` 回车退出。RViz2 显示双机 RGB、深度预览、TF 和仿真钟。添加 `--task clear`、`--task z1`、`--task z2`、`--task z4` 或 `--task z3` 可打开对应切片。

- 冻结 `world/releases/v1/city.sdf` 与资产清单。五档共六个任务键，保留同一父世界的米制道路、14 栋楼体、同源碰撞、机模与传感器。畅通档使用登记的无灾损变体，第三档有 Z2 和 Z4 两个独立任务键。
- 六个任务键均通过 DART 全段回放。完整 L5 实测 316.55 s，连续经过越墙、绕墙、等待、坡面、长短间隔和反向楼板，五处接缝前后各保留两秒双机状态。
- 五档共 12 次冷启动、11 次跨档切换，双机初态、事件钟和缓存均复位，本轮进程组零残留。每轮前 3 s 的双机 RGB-D 共 360/360 组配对。冷启 4.47–4.60 s，设备级显存峰值 1251 MiB。Gazebo 与 RViz2 双窗口实测按 `n` 保持 0 s，按 `y` 推进至 3.39 s。
- `full_block.mp4` 使用 3168 个同刻真实画面连续展示整街飞行。原始机载画面、剖面、接缝、层间碰撞和新遮挡归因随图册归档。坡段沿 A11 的 1 m 地面三角网，A02 道路掩码内的半米采样最大高程偏差 5.34 mm。
- 变更包括 `world/releases/v1/`、`config/curriculum.yaml`、`routes/windows.yaml`、`world/events/integrated.yaml`、`scripts/a12_*` 及共用启动、同步和验证入口。实例化方法、冷启复现和实物简化方案见 [A12 说明](docs/methods/A12.md)。验收记录见评审总索引。

---

## A11 R01 双机四区复跑与 L5 可行性见证

**独立验收通过，已推送 GitHub `main` 和 `step-A11-R01`。**

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a11_launch_all.sh
```

Gazebo 和 RViz2 同时打开并保持暂停，输入 `y` 回车后运行。默认是 Z1，可加 `--case z3_temporary` 查看车辆暂时封堵后续飞，或加 `--case l5_development` 查看完整组合航线。RViz2 显示两路机载 RGB、浮点深度的预览图、TF 与仿真时间。

- 13 个固定用例各冷启动三次，39/39 通过，26 份两机轨迹在三次运行中的 SHA-256 逐份一致。四区包含越墙、绕墙、下穿、行人/车辆等待和恢复、Z4 两个方向换位。封死、窄缝和 S2 原型中心候选停稳，临时全堵组实际停稳后继续。
- 全部用例均无 DART 实体接触。L 的静态最小外包余距 0.4216 m，至移动实体的保守最小余距 2.1671 m，双机保守最小间距 14.3243 m。
- L5 用同一回合和时钟从 (14,24) 到 (24,32)，记录 316.55 s，实际空间航程约 395.50 m。五个交接处有前后两秒的双机状态记录。脚本可行性只供验收，世界冻结和切片在 A12 完成。
- 四区五个工况保留 15 组双机机载 RGB、原始深度与位姿的整数纳秒同步样本。桌面复测中，输入 `n` 时仿真时钟保持 0.00 s，输入 `y` 后推进至 1.27 s。中断、`q` 和无窗口限时退出均回收本轮进程组。
- 变更包括 `eval/private/feasibility/`、`scripts/a11_*`、`src/flight/flight_system.cc` 与共享窗口及同步入口。详细方法和复测命令见 [A11 说明](docs/methods/A11.md)。

---

## A10 R01 碰撞几何、余距与半步长复核

**独立验收通过，固定提交 `a8c716f` 与标签 `step-A10-R01` 已推送 GitHub。**

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a10_launch_all.sh
```

一次打开 Gazebo 与 RViz2。默认并排展示楼板底部的安全通过、余距不足和实体接触。窗口打开后输入 `y` 回车开始，`q` 或 `Ctrl+C` 退出。可追加 `--fixture moving_wheel` 或 `--fixture two_aircraft` 分别查看移动车轮和双机相向工况。

- 四区逐件建立视觉与碰撞对应关系，重点面的对齐误差为 0 m。36 项用例分别用 0.01 s 和 0.005 s 物理步运行，共 72 条试验，24 次 DART 实体接触均命中。两种步长分类全部一致，首接触时刻最大差 0.01 s。
- 安全组最小余距冗余约 0.16 m。余距不足组最小实际表面间距约 0.10 m，未发生实体接触。闭合速度最高 8.0 m/s，采样及连续扫掠均未发现整机穿过接触面的远侧。
- 用新碰撞层重跑 A09 的 6 组世界，包括棋盘与 Z4 远端补测；198 项射线核查一致，16,588,800 个机载深度像素的有限值差与有效掩码差均为 0。
- 改动包括 `world/collision_manifest.csv`、`scripts/a10_*`、`rviz/a10_contact.rviz`、`src/flight/{CMakeLists.txt,contact_probe.cc}`、共用入口和 A09 的碰撞层复测开关。方法与复现步骤见 [A10 说明](docs/methods/A10.md)。

---

## A09 R01 双机机载 RGB-D、相机标定与遮挡

**独立验收通过，已推送 GitHub `main` 和 `step-A09-R01`。**

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a09_launch_all.sh
```

Gazebo 与 RViz2 一次打开，默认演示 Z1。窗口加载后按 `y` 回车才开始，`q` 或 `Ctrl+C` 退出。RViz2 显示两机的 RGB、深度、TF 和仿真时间，深度着色只用于显示。可追加 `--zone z2`、`--zone z3`、`--zone z4` 或 `--zone z4_far` 单独查看对应区。

- L 前视、H 固定下俯 45°，以同一 Gazebo 物理步配对两台相机的 RGB、原始浮点深度与机体位姿。缺帧单列，机载图不含彩色裁判标记。
- 四区用例复现断墙背后、悬空板底、移动车辆从楼角进入视野、以及 P1/P2 的相反观测要求。固定云台用于标定，实机镜头畸变和硬件同步延迟需要实物数据。
- 四区含 Z4 远端补测共 15 组同刻证据。L/H 标定板最大重投影误差分别为 1.36 和 1.23 像素。GUI 与 EGL 各 198 项独立光线检查全部通过，198 组模式对照时间戳相同，记录到的有限首命中深度差为 0.0 m。
- 两种模式共配对 928 组双机 RGB-D，实测未出现不完整组。四帧主机到达跨度最大约 235 ms，不能作为控制闭环或实机硬件延迟。
- 变更包括 `config/cameras.yaml`、`rviz/a09_cameras.rviz`、`scripts/a09_*`、共用的 `scripts/a08_launch_all.sh`、`src/flight/{CMakeLists.txt,traffic_fixture.cc}` 与 [A09 方法和复测命令](docs/methods/A09.md)。

---

## A08 R02 双机入场、动力学与制动标定

**独立验收通过，已推送 GitHub `main` 和 `step-A08-R02`。**

```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a08_launch_all.sh
```

一条命令打开 Gazebo 和 RViz2。两机从预览初态静止等候，输入 `y` 并回车后运行。开场双机悬停 10 s，随后 L 先飞、H 后动。RViz 预置俯视、侧视、TF、轨迹、包络和速度，Views 可选 L/H 近景。输入 `q` 或按 `Ctrl+C` 退出。

- 原创米制模型含四个错层旋翼、具象机臂、机腹脚架和云台镜头，L/H 用同一型号的独立 Gazebo 实体。
- 独立制动复测 108/108 通过，最小预算余量 0.1882 m。相向错层接近的保守表面净距为 3.5128 m，计入两机制动后仍有 0.2628 m 预警余量。
- 273,800 行物理采样通过连续性核查，两次冷启动的示例轨迹 SHA-256 一致。丢包、过期、复位前的指令不会作用于下一回合。输入 `n` 时仿真保持 0.0 s，输入 `y` 后实测推进到 11.41 s，三条退出路径残留为 0。
- 改动文件为 `config/vehicle.yaml`、`models/airframe/quad_v1/`、`world/calibration/open_field.sdf`、`src/flight/`、`scripts/a08_*.py`、`scripts/a08_launch_all.sh`、`rviz/a08_dual.rviz`、`docs/methods/A08.md` 与本文件。详细复测命令见 [A08 方法说明](docs/methods/A08.md)。
- R02 使用 Ubuntu 自带的 `grep`，并修复入库 SDF 的模型解析。在 PATH 中没有 `rg` 的环境里重新验证了窗口、暂停和退出。
- 模型的惯量、推力响应与制动参数是仿真代理。机载相机已预留座架，真实机载传感视角属于 A09。

---

## A07 R01 场景四，连续废墟、街角盲区和观测冲突

- **单条 Ubuntu 终端一键运行命令（Gazebo 连续废墟冲突场景 + 含 P1/P2 双视角冲突画面的全窗口 RViz2）**：
```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a07_launch_all.sh
```
- **独立自动化复核命令**：
```bash
cd /home/a/city_coop_drone/execute/subject2 && python3 scripts/a07_verify_sequence.py --log /home/a/city_coop_drone/review/subject2_review/A07/R01/verify_a07.log
```
- **关键文件**：`world/zones/sequence.sdf`、`world/zones/sequence_meta.yaml`、`rviz/a07_sequence.rviz`、`scripts/a07_{build_sequence_zone,verify_sequence}.py`、`scripts/a07_launch_all.sh`、`docs/methods/A07.md`；证据：`/home/a/city_coop_drone/review/subject2_review/A07/R01/{visibility_pairs.csv,long_profile.png,verify_a07.log,checks.csv,manifest.yaml}` 与 `views/`。
- **关键结果**：`R1(4.2m)` → 短间隔 `10.0m`（允许保持高度）→ `R2(5.3m)` → 长空档 `32.0m / 21.3s`（要求回归 2m 参考带）→ `R3(3.6m)`；2,262 个合法 H 机位穷举证明 `BOTH=0`（`only_p1=684, only_p2=778, neither=800`）；9 个代表候选视点 `100%` 匹配分类；Ogre2 双视角实测 `vp_p1_only`（红 `4033` / 绿 `0`）、`vp_p2_only`（红 `0` / 绿 `2711`）、`vp_neither`（`0, 0`）；三退出路径残留 `0`。

---

## A01–A07 终端运行入口

| 步骤 | 轮次 / GitHub 标签 | 核心成果 | 单条 Ubuntu 终端运行命令（均暂停待输入 `y` 启动） |
|---|---|---|---|
| **A01** | R02 / `step-A01-R02` | 任务边界冻结、引擎选型、空引擎冷启动与零残留框架 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a01_launch_all.sh` |
| **A02** | R03 已通过 | 160×120 m 灾损街区、道路坡面、路线划分、固定视锥 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a02_launch_all.sh` |
| **A03** | R03 已通过 | 半塌楼样板、13 套 PBR、23 个 OBJ、六路 Ogre2 证据 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a03_launch_all.sh` |
| **A04** | R04 待独立复核 | 场景一：断墙爬升/超高墙侧绕、钢筋锚固与墙后遮挡 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a04_launch_all.sh` |
| **A05** | R03 待独立复核 | 场景二：悬空楼板正反例、双层交叠板与分块中空碰撞 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a05_launch_all.sh` |
| **A06** | R03 待独立复核 | 场景三：连续平滑行人横穿/折返/车辆驶出与同初态对照 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a06_launch_all.sh` |
| **A07** | R03 待独立复核 | 场景四：连续废墟双间隔、街角盲区与单视点观测冲突 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a07_launch_all.sh` |
