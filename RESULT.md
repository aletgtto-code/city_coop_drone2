# Subject2 实施结果与终端运行指南（RESULT.md）

---

## 最新完成步骤：A05（R01）— 场景二，倾斜悬空楼板和不规则下穿通道

- **单条 Ubuntu 终端一键运行命令（Gazebo 悬空楼板场景 + 全窗口 RViz2 `use_sim_time:=true`，默认暂停待终端输入 `y` 启动仿真）**：
```bash
cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a05_launch_all.sh
```
- **独立自动化复核命令**：
```bash
cd /home/a/city_coop_drone/execute/subject2 && python3 scripts/a05_verify_slab.py --log /home/a/city_coop_drone/review/subject2_review/A05/R01/verify_a05.log
```
- **关键文件**：`world/zones/slab.sdf`、`world/zones/slab_meta.yaml`、`rviz/a05_slab.rviz`、`scripts/a05_{build_slab_zone,verify_slab}.py`、`scripts/a05_launch_all.sh`、`docs/methods/A05.md`；证据位于 `/home/a/city_coop_drone/review/subject2_review/A05/R01/`。
- **关键结果**：`S1` 正例通高 `2.87 m`（余量 `+1.77 m`）、`S2` 反例 `0.80 m`（余量 `-0.30 m`）、`S3` 双层交叠 `2` 分离区间；上方 `top_pos`/`top_neg` 仅见板顶（`0 px`），近地 `low_pos` 见绿标 `4433 px`、`low_neg` 见红标 `4628 px`；`bad_visual_scale=[]`、`mesh_scales=9=ign_p_scales`；三退出路径残留 `0`。

---

## 已通过并归档步骤历史

- **A04（R02 · `1974713` / `step-A04-R02`）**：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a04_launch_all.sh`
- **A03（R01 · `cde455c` / `step-A03-R01`）**：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a03_launch_all.sh`
- **A02（R01 · `094f1b2` / `step-A02-R01`）**：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a02_launch_all.sh`
- **A01（R02 · `333c2cf` / `step-A01-R02`）**：`cd /home/a/city_coop_drone/execute/subject2 && bash scripts/a01_launch_all.sh`
