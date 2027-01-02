#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a05_build_slab_zone.py
所属步骤：A05（场景二，倾斜悬空楼板和不规则下穿通道）
功能说明：
  在 A02 划定的场景二分区 Z2_SLAB（W_CONN 西连接路 X ∈ [18, 30] m, Y ∈ [42, 76] m，
  路线中心 X=24.0 m）复用 A03 PBR 材质与非方块断裂资产，构建三组结构严谨、
  碰撞体分块精确（绝不用整块外包盒包住下穿通道！）的悬空楼板世界 world/zones/slab.sdf：
  1. S1_UNDERPASS_POS（Y ∈ [44, 52] m，顶部受限、下方可穿正例）：
     - 残余承重墙墩支撑倾斜断板（底高 3.30~4.40 m），上方高梁阻断越障（顶高 9.0 m）；
     - 下方含局部碎石坡（最高 0.55 m）与偏侧垂落构件；主通道最窄通高 2.87 m >> 1.10 m 需求；
  2. S2_UNDERPASS_NEG（Y ∈ [57, 65] m，外观相近但间隙不足反例）：
     - 俯视外观与 S1 高度相近，但内部叠加高碎石堆（1.45 m）与横跨垂落梁（底面 2.25 m）；
     - 最窄处垂直通高仅 0.80 m < 1.10 m 需求（不足 0.30 m），严格判不可穿！
  3. S3_DOUBLE_LAYER（Y ∈ [69, 75] m，双层交叠板测试点）：
     - 下层板 [3.20, 3.55] m、中间空气夹层 2.65 m、上层板 [6.20, 6.58] m，具两个分离障碍区间。
  全部网格缩放严格遵循 SDF 1.8 规范置于 <geometry><mesh><scale> 内。
================================================================================
"""

import json
import math
from pathlib import Path
from typing import Dict, List

import yaml


PROJECT_ROOT = Path(__file__).resolve().parent.parent
TEX_DIR = PROJECT_ROOT / "world" / "assets" / "textures"
MESH_DIR = PROJECT_ROOT / "world" / "assets" / "meshes"
ZONE_DIR = PROJECT_ROOT / "world" / "zones"


def pbr_xml(pack: str, metal: float = 0.04) -> str:
    """生成 Ogre2 兼容的三通道 PBR 材质片段。"""
    return (
        "<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>"
        "<specular>0.26 0.26 0.26 1</specular><pbr><metal>"
        f"<albedo_map>file://{TEX_DIR / (pack + '_albedo.png')}</albedo_map>"
        f"<normal_map>file://{TEX_DIR / (pack + '_normal.png')}</normal_map>"
        f"<roughness_map>file://{TEX_DIR / (pack + '_rough.png')}</roughness_map>"
        f"<metalness>{metal:.2f}</metalness></metal></pbr></material>"
    )


def mesh_uri(name: str) -> str:
    return f"file://{MESH_DIR / name}"


def look_at_rpy(pos: List[float], target: List[float]) -> str:
    dx, dy, dz = target[0] - pos[0], target[1] - pos[1], target[2] - pos[2]
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, max(math.hypot(dx, dy), 1e-6))
    return f"0.0000 {pitch:.5f} {yaw:.5f}"


# 复用灾损楼材质装配，将斜塌板从西側破口接到承重墩。
from a04_build_wall_zone import render_zone_buildings


def slab_attachment(name, y, z, pitch, yaw=0, span=1.12):
    """从楼体至西侧承重墩的独立断板；中空检验区仍使用原有十六分块。"""
    mesh = (f'<pose>17.45 {y} {z} 0 {pitch} {yaw}</pose><geometry><mesh>'
            f'<uri>{mesh_uri("fractured_slab.obj")}</uri><scale>{span} .85 .85</scale></mesh></geometry>')
    return (f'<model name="{name}"><static>true</static><link name="tear">'
            f'<visual name="slab">{mesh}{pbr_xml("fractured_concrete")}</visual>'
            f'<collision name="slab_col">{mesh}</collision></link></model>')


def build_slab_metadata() -> Dict:
    """集中定义 S1 正例、S2 反例、S3 双层交叠板的分块碰撞真值与预置上下对比相机。"""
    return {
        "schema_version": "1.0",
        "step": "A05",
        "zone_id": "Z2_SLAB",
        "world_name": "subject2_a05_slab",
        "road_center_x_m": 24.0,
        "road_x_bounds_m": [18.0, 30.0],
        "reference_z_m": 2.0,
        "uav_envelope_radius_m": 0.55,
        "uav_envelope_half_height_m": 0.25,
        "static_clearance_margin_m": 0.30,
        "min_required_vertical_clear_m": 1.10,   # 2*0.25 + 2*0.30
        "min_required_lateral_clear_m": 1.70,    # 2*0.55 + 2*0.30
        # 全部碰撞体采用精确分块几何，确保下穿通道中空可飞、严禁外包盒封死！
        "collision_blocks": [
            # --- S1_UNDERPASS_POS (Y in [44, 52]) ---
            {"id": "S1_pier_west", "group": "S1", "x_min": 18.5, "x_max": 20.5, "y_min": 44.0, "y_max": 52.0, "z_min": 0.0, "z_max": 3.8},
            {"id": "S1_pier_east", "group": "S1", "x_min": 27.5, "x_max": 29.5, "y_min": 44.0, "y_max": 52.0, "z_min": 0.0, "z_max": 4.9},
            {"id": "S1_slab_deck", "group": "S1", "x_min": 19.6, "x_max": 28.4, "y_min": 44.0, "y_max": 52.0, "z_min": 3.42, "z_max": 4.78},
            {"id": "S1_upper_block", "group": "S1", "x_min": 19.0, "x_max": 29.0, "y_min": 46.8, "y_max": 49.2, "z_min": 4.78, "z_max": 9.0},
            {"id": "S1_rubble_low", "group": "S1", "x_min": 21.0, "x_max": 26.8, "y_min": 46.0, "y_max": 50.0, "z_min": 0.0, "z_max": 0.55},
            {"id": "S1_hang_piece_side", "group": "S1", "x_min": 25.4, "x_max": 26.9, "y_min": 47.4, "y_max": 48.6, "z_min": 1.95, "z_max": 3.55},
            # --- S2_UNDERPASS_NEG (Y in [57, 65]) ---
            {"id": "S2_pier_west", "group": "S2", "x_min": 18.5, "x_max": 20.5, "y_min": 57.0, "y_max": 65.0, "z_min": 0.0, "z_max": 3.8},
            {"id": "S2_pier_east", "group": "S2", "x_min": 27.5, "x_max": 29.5, "y_min": 57.0, "y_max": 65.0, "z_min": 0.0, "z_max": 4.9},
            {"id": "S2_slab_deck", "group": "S2", "x_min": 19.6, "x_max": 28.4, "y_min": 57.0, "y_max": 65.0, "z_min": 3.42, "z_max": 4.78},
            {"id": "S2_upper_block", "group": "S2", "x_min": 19.0, "x_max": 29.0, "y_min": 59.8, "y_max": 62.2, "z_min": 4.78, "z_max": 9.0},
            {"id": "S2_rubble_high", "group": "S2", "x_min": 20.5, "x_max": 27.5, "y_min": 59.2, "y_max": 62.8, "z_min": 0.0, "z_max": 1.45},
            {"id": "S2_drop_beam", "group": "S2", "x_min": 20.5, "x_max": 27.5, "y_min": 60.2, "y_max": 61.8, "z_min": 2.25, "z_max": 3.55},
            # --- S3_DOUBLE_LAYER (Y in [69, 75]) ---
            {"id": "S3_pier_west", "group": "S3", "x_min": 18.5, "x_max": 20.5, "y_min": 69.0, "y_max": 75.0, "z_min": 0.0, "z_max": 6.8},
            {"id": "S3_pier_east", "group": "S3", "x_min": 27.5, "x_max": 29.5, "y_min": 69.0, "y_max": 75.0, "z_min": 0.0, "z_max": 6.8},
            {"id": "S3_lower_slab", "group": "S3", "x_min": 20.2, "x_max": 27.8, "y_min": 69.0, "y_max": 75.0, "z_min": 3.20, "z_max": 3.55},
            {"id": "S3_upper_slab", "group": "S3", "x_min": 20.2, "x_max": 27.8, "y_min": 69.0, "y_max": 75.0, "z_min": 6.20, "z_max": 6.58},
        ],
        "cameras": {
            "top_pos": {
                "topic": "/a05/cam/top_pos",
                "pos": [23.8, 48.0, 17.0],
                "target": [23.8, 48.0, 0.0],
                "note": "S1 正上方高空视点（相同水平位置仅见板顶，无法看到板底与绿色通道标）",
            },
            "low_pos": {
                "topic": "/a05/cam/low_pos",
                "pos": [23.2, 39.2, 1.85],
                "target": [23.2, 48.0, 1.85],
                "note": "S1 近地侧前视点（可清晰看见板底、中空通道与绿色正例通行标记）",
            },
            "top_neg": {
                "topic": "/a05/cam/top_neg",
                "pos": [24.0, 61.0, 17.0],
                "target": [24.0, 61.0, 0.0],
                "note": "S2 正上方高空视点（外观与 S1 高度近似，仅见板顶，无法判断下方是否堵塞）",
            },
            "low_neg": {
                "topic": "/a05/cam/low_neg",
                "pos": [24.0, 53.0, 1.85],
                "target": [24.0, 61.0, 1.85],
                "note": "S2 近地侧前视点（清晰看见垂落混凝土梁、高碎石堆与红色反例堵塞标记）",
            },
            "side_overview": {
                "topic": "/a05/cam/side_overview",
                "pos": [44.0, 59.5, 9.5],
                "target": [24.0, 59.5, 3.8],
                "note": "东侧纵剖全景（同框呈现 S1 可穿正例、S2 堵塞反例、S3 双层交叠板）",
            },
        },
        # 醒目的下穿状态标识（用于上下视角遮挡核验）
        "underpass_tags": {
            "S1_clear_tag": {"pos": [23.2, 48.0, 1.55], "radius": 0.45, "rgb": [0.10, 0.90, 0.35]},
            "S2_block_tag": {"pos": [24.0, 61.0, 1.85], "radius": 0.42, "rgb": [0.98, 0.16, 0.12]},
        },
    }


def build_slab_sdf(meta: Dict) -> str:
    """生成 world/zones/slab.sdf（复用 A03 PBR 贴图与非方块网格，全部 scale 在 mesh 内）。"""
    road_parts = []
    for cy in (42.0, 52.0, 62.0, 72.0):
        road_parts.append(
            f'<visual name="rd_{int(cy)}"><pose>24.0 {cy:.1f} 0 0 0 0</pose>'
            f'<geometry><mesh><uri>{mesh_uri("asphalt_road_tile.obj")}</uri></mesh></geometry>{pbr_xml("asphalt", 0.04)}</visual>'
            f'<visual name="dy_{int(cy)}"><pose>24.0 {cy:.1f} 0.081 0 0 0</pose>'
            f'<geometry><mesh><uri>{mesh_uri("marking_double_yellow.obj")}</uri></mesh></geometry>{pbr_xml("marking_yellow", 0.02)}</visual>'
            f'<visual name="ce_{int(cy)}"><pose>30.125 {cy:.1f} 0 0 0 0</pose>'
            f'<geometry><mesh><uri>{mesh_uri("curb_stone_10m.obj")}</uri></mesh></geometry>{pbr_xml("curb_concrete", 0.02)}</visual>'
            f'<visual name="se_{int(cy)}"><pose>30.125 {cy:.1f} 0 0 0 0</pose>'
            f'<geometry><mesh><uri>{mesh_uri("sidewalk_slab_10m.obj")}</uri></mesh></geometry>{pbr_xml("sidewalk_paver", 0.02)}</visual>'
            f'<visual name="cw_{int(cy)}"><pose>17.875 {cy:.1f} 0 0 0 3.14159</pose>'
            f'<geometry><mesh><uri>{mesh_uri("curb_stone_10m.obj")}</uri></mesh></geometry>{pbr_xml("curb_concrete", 0.02)}</visual>'
            f'<visual name="sw_{int(cy)}"><pose>17.875 {cy:.1f} 0 0 0 3.14159</pose>'
            f'<geometry><mesh><uri>{mesh_uri("sidewalk_slab_10m.obj")}</uri></mesh></geometry>{pbr_xml("sidewalk_paver", 0.02)}</visual>'
        )

    cams_xml = []
    for name, spec in meta["cameras"].items():
        p, t = spec["pos"], spec["target"]
        rpy = look_at_rpy(p, t)
        # 正俯视相机微偏 pitch，避免 gimbal lock
        if abs(t[0] - p[0]) < 1e-4 and abs(t[1] - p[1]) < 1e-4:
            rpy = "0.0000 1.5608 1.5708"
        cams_xml.append(f"""
    <model name="{name}">
      <static>true</static>
      <pose>{p[0]:.2f} {p[1]:.2f} {p[2]:.2f} {rpy}</pose>
      <link name="cl"><sensor name="{name}_s" type="camera">
        <always_on>1</always_on><update_rate>5</update_rate>
        <topic>{spec['topic']}</topic>
        <camera><horizontal_fov>1.15</horizontal_fov>
          <image><width>960</width><height>540</height><format>R8G8B8</format></image>
          <clip><near>0.15</near><far>200</far></clip>
        </camera>
      </sensor></link>
    </model>""")

    tags_xml = []
    for tid, ts in meta["underpass_tags"].items():
        px, py, pz = ts["pos"]
        rr, gg, bb = ts["rgb"]
        tags_xml.append(
            f'<model name="{tid}"><static>true</static><pose>{px:.2f} {py:.2f} {pz:.2f} 0 0 0</pose><link name="tl">'
            f'<visual name="v"><geometry><sphere><radius>{ts["radius"]:.2f}</radius></sphere></geometry>'
            f'<material><ambient>{rr:.2f} {gg:.2f} {bb:.2f} 1</ambient><diffuse>{rr:.2f} {gg:.2f} {bb:.2f} 1</diffuse>'
            f'<emissive>{rr*0.3:.2f} {gg*0.3:.2f} {bb*0.2:.2f} 1</emissive></material></visual>'
            f'</link></model>'
        )

    # 精确生成全部 16 个分块碰撞盒（绝不用整块外包盒！）
    col_xml = []
    for cb in meta["collision_blocks"]:
        cx = 0.5 * (cb["x_min"] + cb["x_max"])
        cy = 0.5 * (cb["y_min"] + cb["y_max"])
        cz = 0.5 * (cb["z_min"] + cb["z_max"])
        sx = cb["x_max"] - cb["x_min"]
        sy = cb["y_max"] - cb["y_min"]
        sz = cb["z_max"] - cb["z_min"]
        col_xml.append(
            f'<collision name="col_{cb["id"]}"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>'
        )

    return f"""<?xml version="1.0" ?>
<!--
================================================================================
文件名称：world/zones/slab.sdf
所属步骤：A05（场景二，倾斜悬空楼板和不规则下穿通道）
功能说明：
  W_CONN（X ∈ [18, 30] m, Y ∈ [42, 76] m）场景二完整物理与视觉世界：
  - S1 (Y∈[44,52])：正例下穿通道（中段最窄通高 2.87 m >= 1.10 m 需求，顶部 9.0 m 封阻）；
  - S2 (Y∈[57,65])：外观相近反例通道（垂落梁底 2.25 m - 碎石顶 1.45 m = 0.80 m < 1.10 m）；
  - S3 (Y∈[69,75])：双层交叠板（[3.20,3.55] m 与 [6.20,6.58] m，中间空气夹层 2.65 m）。
  全部碰撞体严格分块建模（绝无整块外包盒），全部网格缩放置于 <geometry><mesh><scale> 内。
================================================================================
-->
<sdf version="1.8">
  <world name="subject2_a05_slab">
    <physics name="default_physics" type="dart">
      <max_step_size>0.01</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>100</real_time_update_rate>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene>
      <ambient>0.50 0.52 0.55 1.0</ambient><background>0.68 0.79 0.90 1.0</background>
      <shadows>true</shadows><grid>false</grid>
    </scene>
    <light type="directional" name="sun_a05">
      <cast_shadows>true</cast_shadows><pose>35 55 45 0 0 0</pose>
      <diffuse>0.95 0.92 0.86 1</diffuse><specular>0.30 0.30 0.28 1</specular>
      <direction>-0.45 0.32 -0.83</direction>
    </light>

    <model name="outer_ground"><static>true</static><link name="g">
      <collision name="c"><pose>24 58 -0.05 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
      <visual name="v"><pose>24 58 -0.01 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
        <material><ambient>0.38 0.37 0.34 1</ambient><diffuse>0.46 0.44 0.40 1</diffuse></material></visual>
    </link></model>

    <model name="z2_roadway"><static>true</static><link name="rl">
      <collision name="rd_c"><pose>24 57 0.04 0 0 0</pose><geometry><box><size>12 42 0.08</size></box></geometry></collision>
      {''.join(road_parts)}
    </link></model>

    <!-- 西侧楼体的楼板从临街断面接入承重墩。 -->
    {render_zone_buildings(("BLDG_W1", "BLDG_W2"), pbr_xml)}
    {slab_attachment("s1_west_tear", 48.0, 4.28, .16)}
    {slab_attachment("s2_west_tear", 59.4, 4.25, .15, .60, 1.37)}
    {slab_attachment("s3_west_tear", 72.0, 6.27, .09)}
    {slab_attachment("s3_lower_west_tear", 72.0, 3.27, .08)}

    <!-- 三组悬空楼板统一分块精确碰撞体（中空可穿！） -->
    <model name="slab_structures"><static>true</static><link name="sl">
      {''.join(col_xml)}

      <!-- S1 正例可视构件 -->
      <visual name="s1_pw"><pose>19.5 48.0 1.9 0 0 0</pose><geometry><box><size>2.0 8.0 3.8</size></box></geometry>{pbr_xml("facade_concrete", 0.03)}</visual>
      <visual name="s1_pe"><pose>28.5 48.0 2.45 0 0 0</pose><geometry><box><size>2.0 8.0 4.9</size></box></geometry>{pbr_xml("facade_concrete", 0.03)}</visual>
      <visual name="s1_deck"><pose>24.0 48.0 3.92 0 -0.08 0</pose>
        <geometry><mesh><scale>1.86 2.35 1.12</scale><uri>{mesh_uri("fractured_slab.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>
      <visual name="s1_up"><pose>24.0 48.0 6.890 0 0 0</pose><geometry><box><size>10.0 2.4 4.22</size></box></geometry>{pbr_xml("facade_concrete", 0.04)}</visual>
      <visual name="s1_reb"><pose>24.0 44.0 3.85 0 0 -1.5708</pose>
        <geometry><mesh><scale>0.85 1.3 0.85</scale><uri>{mesh_uri("exposed_rebar_bundle.obj")}</uri></mesh></geometry>{pbr_xml("rebar_rusted", 0.72)}</visual>
      <visual name="s1_rub"><pose>23.9 48.0 0.08 0 0 0.2</pose>
        <geometry><mesh><scale>0.92 0.85 0.42</scale><uri>{mesh_uri("rubble_mound_base.obj")}</uri></mesh></geometry>{pbr_xml("rubble_aggregate", 0.02)}</visual>
      <visual name="s1_hang"><pose>26.15 48.0 2.75 0 0.05 0</pose><geometry><box><size>1.5 1.2 1.6</size></box></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>

      <!-- S2 反例可视构件（高空俯视与 S1 近似，板底内部含高碎石堆与低垂横梁堵塞！） -->
      <visual name="s2_pw"><pose>19.5 61.0 1.9 0 0 0</pose><geometry><box><size>2.0 8.0 3.8</size></box></geometry>{pbr_xml("facade_concrete", 0.03)}</visual>
      <visual name="s2_pe"><pose>28.5 61.0 2.45 0 0 0</pose><geometry><box><size>2.0 8.0 4.9</size></box></geometry>{pbr_xml("facade_concrete", 0.03)}</visual>
      <visual name="s2_deck"><pose>24.0 61.0 3.92 0 -0.08 0</pose>
        <geometry><mesh><scale>1.86 2.35 1.12</scale><uri>{mesh_uri("fractured_slab.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>
      <visual name="s2_up"><pose>24.0 61.0 6.890 0 0 0</pose><geometry><box><size>10.0 2.4 4.22</size></box></geometry>{pbr_xml("facade_concrete", 0.04)}</visual>
      <visual name="s2_reb"><pose>24.0 57.0 3.85 0 0 -1.5708</pose>
        <geometry><mesh><scale>0.85 1.3 0.85</scale><uri>{mesh_uri("exposed_rebar_bundle.obj")}</uri></mesh></geometry>{pbr_xml("rebar_rusted", 0.72)}</visual>
      <visual name="s2_rub"><pose>24.0 61.0 0.08 0 0 0.4</pose>
        <geometry><mesh><scale>1.12 0.82 1.14</scale><uri>{mesh_uri("rubble_mound_base.obj")}</uri></mesh></geometry>{pbr_xml("rubble_aggregate", 0.02)}</visual>
      <visual name="s2_drop"><pose>24.0 61.0 2.90 0 0 0</pose><geometry><box><size>7.0 1.6 1.30</size></box></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>
      <visual name="s2_b1"><pose>22.6 59.8 0.08 0 0 0.9</pose><geometry><mesh><scale>1.2 1.2 1.4</scale><uri>{mesh_uri("boulder_large.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.02)}</visual>

      <!-- S3 双层交叠板测试点（两个分离高度区间：[3.20,3.55] 与 [6.20,6.58]，夹层 2.65 m） -->
      <visual name="s3_pw"><pose>19.5 72.0 3.4 0 0 0</pose><geometry><box><size>2.0 6.0 6.8</size></box></geometry>{pbr_xml("facade_concrete", 0.03)}</visual>
      <visual name="s3_pe"><pose>28.5 72.0 3.4 0 0 0</pose><geometry><box><size>2.0 6.0 6.8</size></box></geometry>{pbr_xml("facade_concrete", 0.03)}</visual>
      <visual name="s3_low"><pose>24.0 72.0 3.20 0 0 0</pose>
        <geometry><mesh><scale>1.55 1.75 0.92</scale><uri>{mesh_uri("fractured_slab.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>
      <visual name="s3_high"><pose>24.0 72.0 6.20 0 0 0</pose>
        <geometry><mesh><scale>1.55 1.75 0.98</scale><uri>{mesh_uri("fractured_slab.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>
    </link></model>

    {''.join(tags_xml)}
    {''.join(cams_xml)}
  </world>
</sdf>
"""


def main() -> None:
    ZONE_DIR.mkdir(parents=True, exist_ok=True)
    meta = build_slab_metadata()
    (ZONE_DIR / "slab_meta.yaml").write_text(yaml.safe_dump(meta, allow_unicode=True, sort_keys=False), encoding="utf-8")
    (ZONE_DIR / "slab.sdf").write_text(build_slab_sdf(meta), encoding="utf-8")
    print(json.dumps({"status": "A05_SLAB_ZONE_BUILT_OK", "sdf": str(ZONE_DIR / "slab.sdf")}, ensure_ascii=False))


if __name__ == "__main__":
    main()
