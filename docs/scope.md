# Subject2 任务边界、工程入口、引擎选型与技术假设冻结文档（A01）

**所属步骤**：A01（冻结任务边界、工程入口与技术假设）  
**对应计划版本**：V1.1（`/home/a/city_coop_drone/plans/subject2_plans/城市灾后高低空双无人机协同巡线导航实施与验收计划.md`）  
**编制时间（北京时间）**：2027-01-01

---

## 1. 课题边界与核心约束（逐条对照计划第 1 节）

| 维度 | 冻结边界（严格遵守） | 明确排除项（严禁引入） |
|---|---|---|
| 研究问题 | 已知灾前道路中心线与原始路面高程、未知灾后通行状态，高空机 H 结合近地机 L 预计到达时间与盲区，主动决策留守/复看/前出，辅助 L 更安全高效地按序完成连续三维走廊巡线导航 | 不做灾情识别、人员搜救、近地探查覆盖率奖励或点到点自由直飞任务 |
| 机型与决策 | 硬件同构（双机均对标 DJI Matrice 4T）、决策异构（L 与 H 观测、策略、动作语义和局部目标分离） | 不使用默认全向稠密点云作为前提假设；核心主线 A01–G05 禁用云台俯仰学习（固定云台俯仰，云台联合决策仅属可选扩展 X02） |
| 高度与走廊 | 共享灾前路线，近地基准高度固定为原始路面上方 **2.0 m**；安全优先，风险相当时偏好小横偏垂直越障，允许下穿、侧绕、减速与安全停等，安全后回归 | 禁止弃用连续三维走廊或靠修改参考线绕过灾损；弃用旧 26×26 m 双桥世界与旧成功条件 |
| 真实感与运动 | 完整街区需具备真实外观、物理碰撞和真实视野遮挡；机体与动态目标须连续平滑动力学/运动控制 | 严禁以纯色方块充当最终废墟/建筑/无人机；严禁定时瞬移跳点 |
| 信息隔离 | 评测真值仅用于建景、可行性审计、安全/成功裁判与离线重算，严禁泄漏给策略或共享地图 | 禁止将隐藏障碍表、未来人车脚本、场景 ID 传入策略网络 |
| 启动与交互 | 每小步单条 Ubuntu 终端命令一键启动全套仿真与可视化软件（Ignition Gazebo + 预配置全窗口 RViz2）；有仿真过程时打开后先保持暂停，待终端输入 `y` 才开始仿真 | 禁止打开即自动开始仿真或要求用户手动逐窗口配置 RViz 面板 |

---

## 2. 目录入口、项目隔离与 Git 仓库快照/恢复方法

### 2.1 三类固定绝对路径（严格隔离于 `subject2` 专属路径）

- **计划文档目录（仅存方案）**：`/home/a/city_coop_drone/plans/subject2_plans/`
- **执行工程根目录 `P/`（唯一代码、场景、配置与运行产物目录）**：`/home/a/city_coop_drone/execute/subject2/`
- **验收与评审目录（`证/` 与总索引 `index.csv`）**：`/home/a/city_coop_drone/review/subject2_review/`

本工程内部所有脚本、配置、世界文件与文档**严格只读写上述三个 `subject2` 目录**，不读取、不引用、不修改任何其他历史工程目录或旧工程文件。

### 2.2 独立 Git 仓库与快照/恢复规范

- **独立仓库路径**：`/home/a/city_coop_drone/execute/subject2/.git`（默认分支 `main`）
- **绑定远端仓库**：`origin = https://github.com/aletgtto-code/city_coop_drone2.git`
- **版本更新机制**：每小步（如 A01、A02、…）经 Reviewer 明确判定 **通过** 后，在工程根目录执行一次干净快照提交并推送至 `origin/main`，同时打轻量级里程碑标签（如 `step-A01-R01`）。
- **快照恢复方法**：
  ```bash
  cd /home/a/city_coop_drone/execute/subject2
  git status                       # 查看当前工作区差异
  git log --oneline --decorate     # 查看已通过小步快照提交与标签
  git checkout <tag_or_commit>     # 切回任一已验收通过的只读快照进行独立复现
  ```

---

## 3. 仿真引擎选型论证与等价路径映射表

计划第 3 节建议首选 Gazebo Harmonic（`.sdf`），同时允许经 A01 论证改选等价三维物理与渲染引擎并附等价路径表。

### 3.1 本机实测选型结论

本机系统为 **Ubuntu 22.04.5 LTS + ROS 2 Humble**，系统已原生安装完整且经过验证的 **Ignition Gazebo Fortress 6.18.0**（`ign gazebo`，含 DART 物理引擎 `libignition-physics5`、Ogre2 渲染引擎 `libignition-rendering6`、RGB/深度物理相机插件 `libignition-sensors6`、以及 ROS 2 官方桥接 `ros_gz_bridge 0.244.27` 与 `rviz2 11.2.29`）；而 Gazebo Harmonic（`gz sim`）未安装且非 ROS 2 Humble 默认二进制配套版本。

因此，A01 正式锁定本工程仿真引擎为 **Ignition Gazebo Fortress 6.18.0 + ROS 2 Humble + RViz2 11.2.29**，既能完全发挥 RTX 3050 Ti（4096 MiB VRAM）硬件加速渲染与 DART 物理碰撞能力，又保持与计划文档完全一致的 `.sdf` 场景格式与 ROS 2 接口语义。

### 3.2 Gazebo Harmonic 与 Ignition Gazebo Fortress 等价路径/命令映射表

| 能力项 | 计划示例（Gazebo Harmonic） | 本工程锁定实现（Ignition Gazebo Fortress 6.18.0） | 后缀/语义兼容性 |
|---|---|---|---|
| 场景世界文件 | `world/*.sdf`（SDF 1.8/1.9） | `world/*.sdf`（SDF 1.8，完全一致） | 完全等价 |
| 命令行启动（暂停态） | `gz sim <world.sdf>` | `ign gazebo <world.sdf>`（无 `-r`，启动即暂停） | 完全等价 |
| 无头服务端启动 | `gz sim -s <world.sdf>` | `ign gazebo -s <world.sdf>` | 完全等价 |
| 时钟话题 | `/world/<name>/clock`（`gz.msgs.Clock`） | `/world/<name>/clock`（`ignition.msgs.Clock`） | 字段语义一致 |
| 世界控制服务（暂停/恢复/重置） | `/world/<name>/control`（`gz.msgs.WorldControl`） | `/world/<name>/control`（`ignition.msgs.WorldControl`） | 字段语义一致 |
| ROS 2 桥接包 | `ros_gz_bridge parameter_bridge` | `ros_gz_bridge parameter_bridge`（`ignition.msgs.*`） | 完全等价 |
| 3D 可视化客户端 | `rviz2 -d rviz/<step>.rviz` | `rviz2 -d rviz/<step>.rviz` | 完全等价 |

---

## 4. 平台算力、存储、资产许可与硬件待核实边界

- **计算与存储**：16 核 CPU、15 GiB RAM（可用约 9.8 GiB）、NVIDIA RTX 3050 Ti Laptop GPU（4096 MiB VRAM，Driver 595.112.13 / CUDA 13.2）、根目录剩余可用空间 90 GiB（详单见 `env/versions.lock`）。PyTorch 当前尚未安装，按计划 A–C 阶段不训练，将在 D01 训练环境接入时安装并再次锁定版本。
- **资产许可政策**：A01 仅包含自编写的空引擎 SDF 世界与 RViz2 配置（原创，遵循项目仓库许可）；A03 起若引入任何第三方 3D 模型或 PBR 贴图，必须在 `world/assets/catalog.csv` 中逐项登记来源、作者、许可证类型（如 CC0 / CC-BY / Apache-2.0 / 自建程序化几何）与尺寸校验结果，严禁引入许可不明的资产。
- **硬件已知与待核实矩阵**：严格按计划第 10.1 节梳理并记录于验收目录 `/home/a/city_coop_drone/review/subject2_review/A01/R01/hardware_matrix.csv`。所有未连接实机验证的 PSDK 码流、深度、控制接管与原厂避障交互能力均诚实标注为 `待核实`，不作为仿真前置假设。
