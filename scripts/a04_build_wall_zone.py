#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a04_build_wall_zone.py
所属步骤：A04（场景一，断墙、倾斜墙体与高大碎石路障）
功能说明：
  在 A02 划定的场景一分区 Z1_WALL（S_AVE 南主干道 X ∈ [42, 72] m, Y ∈ [18, 30] m，
  路线中心 Y=24.0 m，近地基准高度 z_ref=2.0 m，走廊高度上限 10.0 m）内，直接复用
  A03 制作的真实 PBR 贴图与非方块 OBJ 网格资产，构建具备真实受力垮塌质感与精确
  物理碰撞边界的 Ignition Gazebo Fortress Ogre2 场景世界 world/zones/wall.sdf：
  1. 临街建筑立面（局部垮塌缺口与完整立面窗洞对照）+ 沥青路/标线/倒角路缘/人行道/行道树；
  2. 核心正例 W1（X=48.0 m，可爬升越过的中高残墙+倾斜靠压墙+分级碎石堆+弯曲锈蚀钢筋）：
     - 阻断 2.0 m 原高度直行（墙顶 4.4 m > 2.0 m），横跨走廊中心线；
     - 顶部余隙 5.6 m（10.0 - 4.4 m），上方安全越障可行；
     - 墙后 X ∈ [51, 58] m 为可安全下降恢复段，并放置墙后橙红警示目标 M1(52.5, 24.0, 1.3)；
  3. 核心正例 W2（X=62.5 m，超走廊上限但北侧留路的高大残墙+第二道碎石路障）：
     - 墙顶 11.2 m（> 10.0 m 走廊上限），顶部余隙 -1.2 m，上方严格不可行；
     - 占据南侧至中心线 Y ∈ [18.5, 24.8] m，北侧 Y ∈ [24.8, 30.0] m 留出 5.2 m 路内净侧隙
       （标称 ±3 m 走廊内可用侧隙 2.2 m >= 1.70 m），侧向安全绕行可行；
     - 墙后 X ∈ [65, 72] m 布置第二道低矮碎石散落区与目标标记 M2(66.2, 22.0, 1.35)；
  4. 保留合法水平绕行更长对照路线（沿北街区 L4 旁路绕开 Z1_WALL），写入 wall_meta.yaml；
  5. 内置 4 台预置标定相机（墙前 L 视点、换位后 H 视点、侧面纵剖、俯视全局）。
================================================================================
"""

import json
import math
from pathlib import Path
from typing import Dict, List

import yaml


# ==================== 第一部分：工程路径与 A03 PBR 资源路径 ====================
PROJECT_ROOT = Path(__file__).resolve().parent.parent
TEX_DIR = PROJECT_ROOT / "world" / "assets" / "textures"
MESH_DIR = PROJECT_ROOT / "world" / "assets" / "meshes"
ZONE_DIR = PROJECT_ROOT / "world" / "zones"


def pbr_xml(pack: str, metal: float = 0.04) -> str:
    """生成 Ignition Gazebo Fortress Ogre2 兼容的 PBR 三通道贴图材质片段。"""
    return (
        "<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>"
        "<specular>0.28 0.28 0.28 1</specular><pbr><metal>"
        f"<albedo_map>file://{TEX_DIR / (pack + '_albedo.png')}</albedo_map>"
        f"<normal_map>file://{TEX_DIR / (pack + '_normal.png')}</normal_map>"
        f"<roughness_map>file://{TEX_DIR / (pack + '_rough.png')}</roughness_map>"
        f"<metalness>{metal:.2f}</metalness></metal></pbr></material>"
    )


def mesh_uri(name: str) -> str:
    return f"file://{MESH_DIR / name}"


# ==================== 第二部分：场景一几何参数真值表（与碰撞体严格同源） ====================
def build_wall_metadata() -> Dict:
    """集中定义 W1/W2 断墙、倾斜墙、碎石堆、墙后标记、预置相机与绕行对照参数。"""
    return {
        "schema_version": "1.0",
        "step": "A04",
        "zone_id": "Z1_WALL",
        "world_name": "subject2_a04_wall",
        "road_center_y_m": 24.0,
        "road_y_bounds_m": [18.0, 30.0],
        "reference_z_m": 2.0,
        "corridor_half_width_m": 3.0,
        "corridor_z_bounds_m": [1.0, 10.0],
        "uav_envelope_radius_m": 0.55,
        "uav_envelope_half_height_m": 0.25,
        "static_clearance_margin_m": 0.30,
        # 碰撞与遮挡同源实体块列表（严格用于 SDF 生成及独立三维射线/剖面校验）
        "obstacles": [
            {
                "id": "W1_main_south",
                "group": "W1_CLIMB_OVER",
                "description": "可爬升越过中高残墙南段（锯齿断墙）",
                "x_min": 47.5, "x_max": 48.5,
                "y_min": 18.5, "y_max": 24.5,
                "z_min": 0.0, "z_max": 4.4,
            },
            {
                "id": "W1_main_north",
                "group": "W1_CLIMB_OVER",
                "description": "可爬升越过中高残墙北段（带倾斜靠压墙体）",
                "x_min": 47.5, "x_max": 48.5,
                "y_min": 24.5, "y_max": 29.5,
                "z_min": 0.0, "z_max": 4.1,
            },
            {
                "id": "W1_rubble_apron",
                "group": "W1_CLIMB_OVER",
                "description": "W1 墙脚混凝土分级碎石堆积坡",
                "x_min": 45.2, "x_max": 50.2,
                "y_min": 20.5, "y_max": 27.5,
                "z_min": 0.0, "z_max": 1.6,
            },
            {
                "id": "W2_high_wall",
                "group": "W2_HIGH_SIDESTEP",
                "description": "超走廊上限高残墙（顶高 11.2 m > 10 m，北侧留出 5.2 m 路内净侧隙）",
                "x_min": 61.9, "x_max": 63.1,
                "y_min": 18.5, "y_max": 24.8,
                "z_min": 0.0, "z_max": 11.2,
            },
            {
                "id": "W2_rubble_toe",
                "group": "W2_HIGH_SIDESTEP",
                "description": "W2 墙脚南侧与中心碎石坡脚",
                "x_min": 59.5, "x_max": 64.8,
                "y_min": 19.2, "y_max": 24.5,
                "z_min": 0.0, "z_max": 1.8,
            },
            {
                "id": "W2_post_debris",
                "group": "W2_POST_OBSTACLE",
                "description": "墙后第二道低矮碎石阻挡（X=68 m）",
                "x_min": 67.2, "x_max": 69.2,
                "y_min": 21.5, "y_max": 26.5,
                "z_min": 0.0, "z_max": 2.9,
            },
        ],
        # 墙后可见性校验高对比度橙红色标记（M1 在 W1 后方，M2 在 W2 后方）
        "behind_wall_markers": [
            {"id": "M1_behind_W1", "x": 52.5, "y": 24.0, "z": 1.35, "radius": 0.65, "color_rgb": [0.98, 0.18, 0.12]},
            {"id": "M2_behind_W2", "x": 66.2, "y": 22.0, "z": 1.35, "radius": 0.60, "color_rgb": [0.98, 0.25, 0.08]},
        ],
        # 预置标定相机（A04 用预置相机验证，A09 再用双机机载相机复查）
        "cameras": {
            "L_front_blocked": {
                "topic": "/a04/cam/l_front_blocked",
                "pos": [41.5, 24.0, 2.0],
                "target": [52.5, 24.0, 1.35],
                "note": "近地机 L 在 W1 墙前基准高度 2.0 m 的前视视点（被 W1 挡住无法看见 M1）",
            },
            "H_shifted_visible": {
                "topic": "/a04/cam/h_shifted_visible",
                "pos": [55.5, 27.5, 18.0],
                "target": [52.5, 24.0, 1.35],
                "note": "高空机 H 换位越过墙面后（Z=18.0 m 位于 15~25 m 高度带）斜下视看清 M1",
            },
            "wall_side_profile": {
                "topic": "/a04/cam/wall_side_profile",
                "pos": [55.0, 1.5, 9.2],
                "target": [55.5, 24.0, 5.2],
                "note": "南侧纵剖观察视角（完整同框呈现 W1 中高断墙、W2 超高残墙顶高 11.2 m、倾斜墙与恢复段）",
            },
            "wall_overhead": {
                "topic": "/a04/cam/wall_overhead",
                "pos": [55.0, 24.0, 38.0],
                "target": [55.0, 24.0, 0.0],
                "note": "俯视全景视角（直观分辨 W1 横跨封堵与 W2 北侧 5.2 m 路内侧绕通道，标称走廊内 2.2 m）",
            },
        },
        # 合法水平绕行更长对照路线（沿街区北侧道路合法绕过 Z1_WALL）
        "detour_comparison": {
            "direct_zone_path_m": 32.0,
            "direct_w1_climb_and_w2_sidestep_desc": "X=40->72 m，W1 处爬升越障至 ~5.3 m 后下降恢复，W2 处向北侧移至 Y=27.2 m 绕过",
            "legal_long_detour_route": "X=36->24->96->80->24 (经西连接路-北主干道-中连接路合法绕开 Z1_WALL)",
            "legal_long_detour_length_m": 180.0,
            "detour_extra_length_m": 148.0,
        },
    }


def look_at_rpy(pos: List[float], target: List[float]) -> str:
    """将相机位置与目标点转换为 Ignition Gazebo X-前向相机朝向欧拉角 (roll=0, pitch, yaw)。"""
    dx = target[0] - pos[0]
    dy = target[1] - pos[1]
    dz = target[2] - pos[2]
    horiz = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, max(horiz, 1e-6))
    return f"0.0000 {pitch:.5f} {yaw:.5f}"


# ==================== 第三部分：生成 world/zones/wall.sdf ====================
def build_wall_sdf(meta: Dict) -> str:
    """组装场景一真实灾后街道、W1/W2 断墙与倾斜墙、碎石钢筋、墙后标记及 4 台相机。"""
    def cam_xml(name: str, spec: Dict) -> str:
        p = spec["pos"]
        t = spec["target"]
        rpy = look_at_rpy(p, t)
        return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{p[0]:.2f} {p[1]:.2f} {p[2]:.2f} {rpy}</pose>
      <link name="cam_link">
        <sensor name="{name}_sensor" type="camera">
          <always_on>1</always_on><update_rate>5</update_rate>
          <topic>{spec['topic']}</topic>
          <camera>
            <horizontal_fov>1.15</horizontal_fov>
            <image><width>960</width><height>540</height><format>R8G8B8</format></image>
            <clip><near>0.15</near><far>200</far></clip>
          </camera>
        </sensor>
      </link>
    </model>"""

    # 路边铺装与道路段（覆盖 X in [34, 78] 共 44 m）
    road_parts = []
    for cx in (40.0, 50.0, 60.0, 70.0, 76.0):
        road_parts.append(
            f'<visual name="rd_{int(cx)}"><pose>{cx:.1f} 24.0 0 0 0 1.5708</pose>'
            f'<geometry><mesh><uri>{mesh_uri("asphalt_road_tile.obj")}</uri></mesh></geometry>{pbr_xml("asphalt", 0.04)}</visual>'
            f'<visual name="dy_{int(cx)}"><pose>{cx:.1f} 24.0 0.081 0 0 1.5708</pose>'
            f'<geometry><mesh><uri>{mesh_uri("marking_double_yellow.obj")}</uri></mesh></geometry>{pbr_xml("marking_yellow", 0.02)}</visual>'
            f'<visual name="cn_{int(cx)}"><pose>{cx:.1f} 30.125 0 0 0 1.5708</pose>'
            f'<geometry><mesh><uri>{mesh_uri("curb_stone_10m.obj")}</uri></mesh></geometry>{pbr_xml("curb_concrete", 0.02)}</visual>'
            f'<visual name="sn_{int(cx)}"><pose>{cx:.1f} 30.125 0 0 0 1.5708</pose>'
            f'<geometry><mesh><uri>{mesh_uri("sidewalk_slab_10m.obj")}</uri></mesh></geometry>{pbr_xml("sidewalk_paver", 0.02)}</visual>'
            f'<visual name="cs_{int(cx)}"><pose>{cx:.1f} 17.875 0 0 0 -1.5708</pose>'
            f'<geometry><mesh><uri>{mesh_uri("curb_stone_10m.obj")}</uri></mesh></geometry>{pbr_xml("curb_concrete", 0.02)}</visual>'
            f'<visual name="ss_{int(cx)}"><pose>{cx:.1f} 17.875 0 0 0 -1.5708</pose>'
            f'<geometry><mesh><uri>{mesh_uri("sidewalk_slab_10m.obj")}</uri></mesh></geometry>{pbr_xml("sidewalk_paver", 0.02)}</visual>'
        )

    # 墙后橙红警示目标标记（无遮挡时高对比度醒目可见）
    marker_xml = []
    for mk in meta["behind_wall_markers"]:
        r, g, b = mk["color_rgb"]
        marker_xml.append(
            f'<model name="{mk["id"]}"><static>true</static>'
            f'<pose>{mk["x"]:.2f} {mk["y"]:.2f} {mk["z"]:.2f} 0 0 0</pose>'
            f'<link name="ml"><visual name="sphere"><geometry><sphere><radius>{mk["radius"]:.2f}</radius></sphere></geometry>'
            f'<material><ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient><diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse>'
            f'<emissive>{r*0.35:.2f} {g*0.25:.2f} {b*0.2:.2f} 1</emissive></material></visual>'
            f'<visual name="pole"><pose>0 0 {-0.5*mk["z"]:.2f} 0 0 0</pose>'
            f'<geometry><cylinder><radius>0.06</radius><length>{mk["z"]:.2f}</length></cylinder></geometry>'
            f'<material><ambient>0.9 0.9 0.9 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material></visual></link></model>'
        )

    cams_str = "\n".join(cam_xml(k, v) for k, v in meta["cameras"].items())

    return f"""<?xml version="1.0" ?>
<!--
================================================================================
文件名称：world/zones/wall.sdf
所属步骤：A04（场景一，断墙、倾斜墙体与高大碎石路障）
功能说明：
  S_AVE（X ∈ [42, 72] m, Y ∈ [18, 30] m）场景一完整真实物理与视觉世界：
  - W1 (X=48 m)：可爬升越过中高残墙（顶高 4.4 m）+ 倾斜靠压墙体 + 分级碎石与弯曲钢筋；
  - W2 (X=62.5 m)：超走廊上限高大残墙（顶高 11.2 m > 10 m）+ 北侧 5.2 m 路内合法侧绕净空通道（标称 ±3 m 走廊内 2.2 m）；
  - 墙后布置安全恢复段 REC_W1 (X∈[51,58])、第二道阻挡 W2_post_debris (X=68) 与警示标记 M1/M2；
  - 全部网格缩放严格置于 <geometry><mesh><scale>...</scale><uri>...</uri></mesh></geometry>（SDF 1.8）；
  - 碰撞几何与 wall_meta.yaml 中真值边界严格同源，禁止删减碰撞体制造伪通路。
================================================================================
-->
<sdf version="1.8">
  <world name="subject2_a04_wall">
    <physics name="default_physics" type="dart">
      <max_step_size>0.01</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>100</real_time_update_rate>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene>
      <ambient>0.50 0.52 0.55 1.0</ambient>
      <background>0.68 0.79 0.90 1.0</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun_a04">
      <cast_shadows>true</cast_shadows>
      <pose>55 10 50 0 0 0</pose>
      <diffuse>0.95 0.92 0.86 1</diffuse>
      <specular>0.32 0.31 0.29 1</specular>
      <direction>-0.35 0.42 -0.84</direction>
    </light>

    <model name="outer_ground"><static>true</static><link name="g">
      <collision name="c"><pose>55 24 -0.05 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>220 180</size></plane></geometry></collision>
      <visual name="v"><pose>55 24 -0.01 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>220 180</size></plane></geometry>
        <material><ambient>0.38 0.37 0.34 1</ambient><diffuse>0.46 0.44 0.40 1</diffuse></material></visual>
    </link></model>

    <!-- 灾前沥青道路、标线、路缘石与人行道 -->
    <model name="z1_roadway"><static>true</static><link name="rl">
      <collision name="rd_c"><pose>58 24 0.04 0 0 0</pose><geometry><box><size>48 12 0.08</size></box></geometry></collision>
      {''.join(road_parts)}
    </link></model>

    <!-- 北侧临街建筑立面（在 W1/W2 附近局部垮塌形成真实废墟来源） -->
    <model name="north_facade_row"><static>true</static><link name="nfl">
      <visual name="f1"><pose>42.0 32.8 0.18 0 0 0</pose><geometry><mesh><uri>{mesh_uri("facade_bay.obj")}</uri></mesh></geometry>{pbr_xml("facade_concrete", 0.03)}</visual>
      <visual name="f1w"><pose>42.0 32.8 0.18 0 0 0</pose><geometry><mesh><uri>{mesh_uri("facade_windows.obj")}</uri></mesh></geometry>{pbr_xml("window_glass", 0.65)}</visual>
      <visual name="f2"><pose>58.0 32.8 0.18 0 0 0</pose><geometry><mesh><uri>{mesh_uri("facade_bay.obj")}</uri></mesh></geometry>{pbr_xml("facade_concrete", 0.03)}</visual>
      <visual name="f2w"><pose>58.0 32.8 0.18 0 0 0</pose><geometry><mesh><uri>{mesh_uri("facade_windows.obj")}</uri></mesh></geometry>{pbr_xml("window_glass", 0.65)}</visual>
      <visual name="f3"><pose>71.0 32.8 0.18 0 0 0</pose><geometry><mesh><uri>{mesh_uri("facade_bay.obj")}</uri></mesh></geometry>{pbr_xml("facade_concrete", 0.03)}</visual>
      <visual name="f3w"><pose>71.0 32.8 0.18 0 0 0</pose><geometry><mesh><uri>{mesh_uri("facade_windows.obj")}</uri></mesh></geometry>{pbr_xml("window_glass", 0.65)}</visual>
      <collision name="nc"><pose>56.5 32.8 5.2 0 0 0</pose><geometry><box><size>42 0.8 10.4</size></box></geometry></collision>
    </link></model>

    <!-- W1：可爬升越过中高残墙（X=48.0 m，顶高 4.4 m，含倾斜靠压墙体、外露钢筋与分级碎石堆） -->
    <model name="W1_climb_over_wall"><static>true</static><link name="w1l">
      <!-- 碰撞体与 wall_meta.yaml 完全同源 -->
      <collision name="c_s"><pose>48.0 21.5 2.2 0 0 0</pose><geometry><box><size>1.0 6.0 4.4</size></box></geometry></collision>
      <collision name="c_n"><pose>48.0 27.0 2.05 0 0 0</pose><geometry><box><size>1.0 5.0 4.1</size></box></geometry></collision>
      <collision name="c_apron"><pose>47.7 24.0 0.8 0 0 0</pose><geometry><box><size>5.0 7.0 1.6</size></box></geometry></collision>
      <!-- 可视化严格将 <scale> 置于 <geometry><mesh> 内（SDF 1.8 规范），缩放后锯齿断墙与碰撞盒 (4.4m/4.1m) 精确吻合 -->
      <visual name="v_core"><pose>48.0 24.0 1.25 0 0 0</pose><geometry><box><size>0.92 10.95 2.50</size></box></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>
      <visual name="v_s"><pose>48.0 21.5 0.08 0 0 -1.5708</pose>
        <geometry><mesh><scale>1.16 1.75 1.24</scale><uri>{mesh_uri("fractured_wall_segment.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>
      <visual name="v_n"><pose>48.0 27.0 0.08 0 0 1.5708</pose>
        <geometry><mesh><scale>0.97 1.75 1.15</scale><uri>{mesh_uri("fractured_wall_segment.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>
      <!-- 倾斜靠压断墙板（缩放 0.65x0.85x0.90 紧贴 W1 墙面受力靠压） -->
      <visual name="v_lean"><pose>46.9 25.8 1.55 0 0.55 0</pose>
        <geometry><mesh><scale>0.65 0.85 0.90</scale><uri>{mesh_uri("fractured_slab.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>
      <!-- 外露弯曲锈蚀钢筋束（牢固锚固嵌入 W1 锯齿断墙顶缘实体内部，零悬空） -->
      <visual name="rebar_1"><pose>47.9 21.8 3.65 0 -0.25 1.5708</pose>
        <geometry><mesh><scale>0.85 0.85 0.85</scale><uri>{mesh_uri("exposed_rebar_bundle.obj")}</uri></mesh></geometry>{pbr_xml("rebar_rusted", 0.72)}</visual>
      <!-- 墙脚分级堆积碎石与大中小碎块 -->
      <visual name="rub1"><pose>46.6 22.2 0.08 0 0 0.3</pose><geometry><mesh><scale>0.82 0.95 1.05</scale><uri>{mesh_uri("rubble_mound_base.obj")}</uri></mesh></geometry>{pbr_xml("rubble_aggregate", 0.02)}</visual>
      <visual name="rub2"><pose>46.8 25.6 0.08 0 0 2.1</pose><geometry><mesh><scale>0.80 0.90 1.00</scale><uri>{mesh_uri("rubble_mound_base.obj")}</uri></mesh></geometry>{pbr_xml("rubble_aggregate", 0.02)}</visual>
      <visual name="b1"><pose>45.5 23.8 0.08 0 0 0.8</pose><geometry><mesh><uri>{mesh_uri("boulder_large.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.02)}</visual>
      <visual name="b2"><pose>49.4 22.6 0.08 0 0 1.4</pose><geometry><mesh><uri>{mesh_uri("boulder_large.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.02)}</visual>
      <visual name="b3"><pose>45.2 21.4 0.08 0 0 2.5</pose><geometry><mesh><uri>{mesh_uri("boulder_medium.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.02)}</visual>
    </link></model>

    <!-- W2：超走廊上限高大残墙（X=62.5 m，顶高 11.2 m > 10 m，北侧 Y∈[24.8, 30.0] 留出 5.2 m 路内净侧隙） -->
    <model name="W2_high_sidestep_wall"><static>true</static><link name="w2l">
      <collision name="c_high"><pose>62.5 21.65 5.6 0 0 0</pose><geometry><box><size>1.2 6.3 11.2</size></box></geometry></collision>
      <collision name="c_toe"><pose>62.15 21.85 0.9 0 0 0</pose><geometry><box><size>5.3 5.3 1.8</size></box></geometry></collision>
      <!-- 分层堆叠高大断墙立面：下部 8.4 m 实墙 + 上部精确缩放到 6.3x1.2x3.15 m 的锯齿断冠（总顶高 ~11.2 m） -->
      <visual name="v_base"><pose>62.5 21.65 4.2 0 0 0</pose><geometry><box><size>1.18 6.28 8.4</size></box></geometry>{pbr_xml("facade_concrete", 0.04)}</visual>
      <visual name="v_top"><pose>62.5 21.65 8.05 0 0 1.5708</pose>
        <geometry><mesh><scale>1.21 2.08 0.90</scale><uri>{mesh_uri("fractured_wall_segment.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>
      <!-- 顶部外露弯曲锈蚀钢筋锚固于 v_top 高侧断口内部（y=20.5, z=9.95 处实体混凝土中，零悬空） -->
      <visual name="v_rebar"><pose>62.5 20.5 9.95 0 -0.22 1.5708</pose>
        <geometry><mesh><scale>0.80 0.95 0.90</scale><uri>{mesh_uri("exposed_rebar_bundle.obj")}</uri></mesh></geometry>{pbr_xml("rebar_rusted", 0.72)}</visual>
      <visual name="rub_w2"><pose>61.2 21.6 0.08 0 0 1.1</pose>
        <geometry><mesh><scale>0.86 1.00 1.38</scale><uri>{mesh_uri("rubble_mound_base.obj")}</uri></mesh></geometry>{pbr_xml("rubble_aggregate", 0.02)}</visual>
      <visual name="b_w2_1"><pose>60.1 23.2 0.08 0 0 0.4</pose><geometry><mesh><uri>{mesh_uri("boulder_large.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.02)}</visual>
    </link></model>

    <!-- 墙后第二道阻挡（X=68.2 m，低矮混凝土碎石堆 2.9 m，构成连续多步决策要求） -->
    <model name="W2_post_debris"><static>true</static><link name="pdl">
      <collision name="c_post"><pose>68.2 24.0 1.45 0 0 0</pose><geometry><box><size>2.0 5.0 2.9</size></box></geometry></collision>
      <visual name="v_post"><pose>68.2 24.0 0.08 0 0 1.5708</pose>
        <geometry><mesh><scale>0.96 2.80 0.81</scale><uri>{mesh_uri("fractured_wall_segment.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>
      <visual name="rub_p"><pose>68.0 24.0 0.08 0 0 0.7</pose>
        <geometry><mesh><scale>0.65 0.95 0.90</scale><uri>{mesh_uri("rubble_mound_base.obj")}</uri></mesh></geometry>{pbr_xml("rubble_aggregate", 0.02)}</visual>
    </link></model>

    <!-- 街边行道树与路灯增强场景真实感与尺度参照 -->
    <model name="z1_streetscape"><static>true</static><link name="ssl">
      <visual name="t1t"><pose>40.5 31.0 0.18 0 0 0.3</pose><geometry><mesh><uri>{mesh_uri("street_tree_trunk.obj")}</uri></mesh></geometry>{pbr_xml("tree_bark", 0.02)}</visual>
      <visual name="t1c"><pose>40.5 31.0 0.18 0 0 0.3</pose><geometry><mesh><uri>{mesh_uri("street_tree_canopy.obj")}</uri></mesh></geometry>{pbr_xml("tree_foliage", 0.02)}</visual>
      <visual name="t2t"><pose>73.5 31.0 0.18 0 0 1.4</pose><geometry><mesh><uri>{mesh_uri("street_tree_trunk.obj")}</uri></mesh></geometry>{pbr_xml("tree_bark", 0.02)}</visual>
      <visual name="t2c"><pose>73.5 31.0 0.18 0 0 1.4</pose><geometry><mesh><uri>{mesh_uri("street_tree_canopy.obj")}</uri></mesh></geometry>{pbr_xml("tree_foliage", 0.02)}</visual>
      <visual name="lm1"><pose>44.0 17.5 0.18 0 0 1.5708</pose><geometry><mesh><uri>{mesh_uri("street_lamp.obj")}</uri></mesh></geometry>{pbr_xml("curb_concrete", 0.55)}</visual>
      <visual name="lm2"><pose>65.0 17.5 0.18 0 0 1.5708</pose><geometry><mesh><uri>{mesh_uri("street_lamp.obj")}</uri></mesh></geometry>{pbr_xml("curb_concrete", 0.55)}</visual>
    </link></model>

    <!-- 墙后橙红色高对比警示标记 M1 / M2 -->
    {''.join(marker_xml)}

    <!-- 4 台预置标定相机 -->
    {cams_str}
  </world>
</sdf>
"""


def main() -> None:
    ZONE_DIR.mkdir(parents=True, exist_ok=True)
    meta = build_wall_metadata()
    (ZONE_DIR / "wall_meta.yaml").write_text(yaml.safe_dump(meta, allow_unicode=True, sort_keys=False), encoding="utf-8")
    (ZONE_DIR / "wall.sdf").write_text(build_wall_sdf(meta), encoding="utf-8")
    print(json.dumps({"status": "A04_WALL_ZONE_BUILT_OK", "sdf": str(ZONE_DIR / "wall.sdf"), "meta": str(ZONE_DIR / "wall_meta.yaml")}, ensure_ascii=False))


if __name__ == "__main__":
    main()
