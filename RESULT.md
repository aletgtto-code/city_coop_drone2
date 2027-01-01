# Subject2 实施结果与终端运行指南（RESULT.md）

> **统一交互规范（计划 V1.2 第 1.2 节第 6 条）**：下面每条单行 Ubuntu 终端命令均一次性打开对应小步的 **Ignition Gazebo Fortress GUI** 与 **预配置全窗口 RViz2**（`use_sim_time:=true`，全部面板默认展开）。打开后仿真默认保持**暂停状态**，请在终端检查窗口后输入 **`y`** 并按回车，才正式解除暂停并开始仿真（输入 `q` 或按 `Ctrl+C` 一键递归关闭全部进程树，确保零残留）。

---

## A08 R02 双机入场、动力学与制动标定

**已完成首轮整改并重新自测，待 Reviewer 复审。**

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

## A01–A07 已验收通过并推送 `city_coop_drone2` 全命令汇总

| 步骤 | 轮次 / GitHub 标签 | 核心成果 | 单条 Ubuntu 终端运行命令（均暂停待输入 `y` 启动） |
|---|---|---|---|
| **A01** | R02 / `step-A01-R02` | 任务边界冻结、引擎选型、空引擎冷启动与零残留框架 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a01_launch_all.sh` |
| **A02** | R01 / `step-A02-R01` | 160×120 m 街区总图、光滑坡道高程场、L1–L5 与 L6 划分 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a02_launch_all.sh` |
| **A03** | R01 / `step-A03-R01` | 13 套 PBR 贴图 + 21 个非方块 OBJ + 米制标定（误差≤1.78%） | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a03_launch_all.sh` |
| **A04** | R02 / `step-A04-R02` | 场景一：断墙爬升/超高墙侧绕、钢筋锚固与墙后遮挡 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a04_launch_all.sh` |
| **A05** | R01 / `step-A05-R01` | 场景二：悬空楼板正反例、双层交叠板与分块中空碰撞 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a05_launch_all.sh` |
| **A06** | R01 / `step-A06-R01` | 场景三：连续平滑行人横穿/折返/车辆驶出与同初态对照 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a06_launch_all.sh` |
| **A07** | R01 / `step-A07-R01` | 场景四：连续废墟双间隔、街角盲区与单视点观测冲突 | `cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a07_launch_all.sh` |
