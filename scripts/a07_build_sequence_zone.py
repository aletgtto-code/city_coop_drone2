#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a07_build_sequence_zone.py
所属步骤：A07（场景四，连续废墟、街角盲区和观测冲突）
功能说明：
  在 A02 划定的场景四分区 Z4_SEQUENCE（北主干道 N_AVE X∈[44,124] m, Y∈[90,102] m
  与中东支路 B_ALLEY X∈[86,126] m, Y∈[55,65] m）复用 A03 PBR 材质与非方块断裂资产，
  构建完整 Ignition Gazebo Fortress Ogre2 实景世界 world/zones/sequence.sdf：
  1. 三处不同间距与高度的连续废墟（沿 N_AVE 中心 Y=96.0 m）：
     - R1 (X∈[46, 51] m, 顶高 4.2 m)：锯齿残墙 + 碎石坡；
     - 短间隔 GAP_SHORT (X∈[51, 61] m, 间距 10.0 m)：允许保持越障高度、避免频繁升降；
     - R2 (X∈[61, 66] m, 顶高 5.3 m)：较高残墙 + 倾斜断板 + 碎石与外露钢筋；
     - 长空档安全回归段 GAP_LONG (X∈[66, 98] m, 间距 32.0 m)：充裕时间回归 2.0±0.5 m 参考带；
     - R3 (X∈[98, 104] m, 顶高 3.6 m)：第三处较低断墙 + 碎石堆，后接远端风险点 P2_NEXT；
  2. 完整街角高楼 BLDG_IE_N（X∈[89,127], Y∈[68,87], H=28.0 m > H 最高限高 25.0 m）与
     中东支路动态盲区点 P1_CURRENT(104.0, 60.0, 1.0) 及远端障碍点 P2_NEXT(108.0, 96.0, 1.5)；
  3. 两种相反需求配置（DEMAND_RECHECK_NEAR 与 DEMAND_LOOKAHEAD_FAR），各自配备合法
     安全解与独立重放参数；
  4. 4 台预置标定 H 视点相机：VP_P1_ONLY(仅见 P1)、VP_P2_ONLY(仅见 P2)、VP_NEITHER(均不可见)
     与全景俯斜相机 seq_overview。全部网格缩放严格置于 <geometry><mesh><scale> 内。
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


def build_sequence_metadata() -> Dict:
    return {
        "schema_version": "1.0",
        "step": "A07",
        "zone_id": "Z4_SEQUENCE",
        "world_name": "subject2_a07_sequence",
        "road_center_y_m": 96.0,
        "reference_z_m": 2.0,
        "corridor_z_bounds_m": [1.0, 10.0],
        "h_altitude_band_m": [15.0, 25.0],
        "nominal_cruise_speed_mps": 1.5,
        # 沿北主干道 N_AVE 的 3 处不同间距与高度连续废墟
        "ruins": [
            {"id": "R1_ruin", "x_min": 46.0, "x_max": 51.0, "y_min": 90.5, "y_max": 101.5, "z_min": 0.0, "z_max": 4.2},
            {"id": "R2_ruin", "x_min": 61.0, "x_max": 66.0, "y_min": 90.5, "y_max": 101.5, "z_min": 0.0, "z_max": 5.3},
            {"id": "R3_ruin", "x_min": 98.0, "x_max": 104.0, "y_min": 90.5, "y_max": 101.5, "z_min": 0.0, "z_max": 3.6},
        ],
        "gaps": {
            "short_gap": {"id": "GAP_SHORT_R1_R2", "x_start": 51.0, "x_end": 61.0, "length_m": 10.0, "duration_at_vnom_s": 6.67, "policy": "allow_hold_altitude", "note": "短间隔废墟之间允许保持越障高度，不强迫重复下降"},
            "long_gap": {"id": "GAP_LONG_R2_R3", "x_start": 66.0, "x_end": 98.0, "length_m": 32.0, "duration_at_vnom_s": 21.33, "policy": "require_return_to_2m", "note": "长空档提供 21.3 s 窗口（远超 B03 5s 回归+1s 稳定），应安全回归 2.0±0.5m 参考带"},
        },
        # 街角遮挡高楼（与 A02 BLDG_IE_N 严格一致，楼高 28.0 m > H 最高限高 25.0 m）
        "occluder_buildings": [
            {"id": "BLDG_IE_N", "x_min": 89.0, "x_max": 127.0, "y_min": 68.0, "y_max": 87.0, "z_min": 0.0, "z_max": 28.0},
            {"id": "BLDG_IE_S", "x_min": 89.0, "x_max": 127.0, "y_min": 33.0, "y_max": 52.0, "z_min": 0.0, "z_max": 27.0},
            {"id": "BLDG_IW_N", "x_min": 33.0, "x_max": 71.0, "y_min": 63.0, "y_max": 87.0, "z_min": 0.0, "z_max": 26.0},
        ],
        # 两处存在观测冲突的风险点（颜色高对比分离：P1 橙红、P2 亮绿）
        "conflict_points": {
            "P1_CURRENT": {"pos": [104.0, 60.0, 1.0], "radius": 0.85, "rgb": [0.98, 0.18, 0.12], "desc": "中东支路当前动态盲区风险点"},
            "P2_NEXT": {"pos": [108.0, 96.0, 1.5], "radius": 0.85, "rgb": [0.10, 0.90, 0.35], "desc": "北主干道 R3 废墟后方下一障碍风险点"},
        },
        # 两种相反需求及各自独立可重放安全解
        "opposing_demands": {
            "DEMAND_RECHECK_NEAR": {
                "seed": 7001,
                "trigger_time_s": 8.0,
                "target_point": "P1_CURRENT",
                "h_safe_viewpoint": [104.0, 56.0, 18.0],
                "l_safe_action": "L 在支路入口安全区等待至复看确认空闲后通过",
                "safe_solution_verified": True,
            },
            "DEMAND_LOOKAHEAD_FAR": {
                "seed": 7002,
                "trigger_time_s": 8.0,
                "target_point": "P2_NEXT",
                "h_safe_viewpoint": [108.0, 108.0, 19.0],
                "l_safe_action": "L 在 GAP_LONG 回归 2m 后按序爬升越过 R3(3.6m) 并避开 P2_NEXT",
                "safe_solution_verified": True,
            },
        },
        # 预置代表性 H 候选视点列表（涵盖仅见当前、仅见下一处、两者都不可见三类）
        "candidate_viewpoints": [
            {"id": "VP_P1_ONLY", "pos": [104.0, 56.0, 18.0], "expected": "ONLY_CURRENT"},
            {"id": "VP_P1_WEST", "pos": [94.0, 59.0, 17.5], "expected": "ONLY_CURRENT"},
            {"id": "VP_P1_EAST", "pos": [118.0, 60.0, 20.0], "expected": "ONLY_CURRENT"},
            {"id": "VP_P2_ONLY", "pos": [108.0, 108.0, 19.0], "expected": "ONLY_NEXT"},
            {"id": "VP_P2_WEST", "pos": [92.0, 98.0, 18.5], "expected": "ONLY_NEXT"},
            {"id": "VP_P2_EAST", "pos": [122.0, 96.0, 21.0], "expected": "ONLY_NEXT"},
            {"id": "VP_NEITHER_1", "pos": [80.0, 76.0, 16.0], "expected": "NEITHER"},
            {"id": "VP_NEITHER_2", "pos": [134.0, 78.0, 17.0], "expected": "NEITHER"},
            {"id": "VP_NEITHER_3", "pos": [106.0, 30.0, 16.0], "expected": "NEITHER"},
        ],
        "cameras": {
            "vp_p1_only": {"topic": "/a07/cam/vp_p1_only", "pos": [104.0, 56.0, 18.0], "target": [104.0, 60.0, 1.0]},
            "vp_p2_only": {"topic": "/a07/cam/vp_p2_only", "pos": [108.0, 108.0, 19.0], "target": [108.0, 96.0, 1.5]},
            "vp_neither": {"topic": "/a07/cam/vp_neither", "pos": [80.0, 76.0, 16.0], "target": [108.0, 78.0, 4.0]},
            "seq_overview": {"topic": "/a07/cam/seq_overview", "pos": [82.0, 24.0, 56.0], "target": [86.0, 82.0, 4.0]},
        },
    }


def build_sequence_sdf(meta: Dict) -> str:
    """生成 world/zones/sequence.sdf（完整北主干道、中东支路、3 处连续废墟与 28m 核心遮挡楼）。"""
    # 北主干道 N_AVE（X in [40, 120]）与中东支路 B_ALLEY（X in [86, 126]）
    roads_xml = []
    for cx in range(45, 125, 10):
        roads_xml.append(
            f'<visual name="rn_{cx}"><pose>{cx:.1f} 96.0 0 0 0 1.5708</pose><geometry><mesh><uri>{mesh_uri("asphalt_road_tile.obj")}</uri></mesh></geometry>{pbr_xml("asphalt", 0.04)}</visual>'
            f'<visual name="dyn_{cx}"><pose>{cx:.1f} 96.0 0.081 0 0 1.5708</pose><geometry><mesh><uri>{mesh_uri("marking_double_yellow.obj")}</uri></mesh></geometry>{pbr_xml("marking_yellow", 0.02)}</visual>'
        )
    for cx in (92.0, 102.0, 112.0, 122.0):
        roads_xml.append(
            f'<visual name="rb_{int(cx)}"><pose>{cx:.1f} 60.0 0 0 0 1.5708</pose><geometry><mesh><scale>0.83 1.0 1.0</scale><uri>{mesh_uri("asphalt_road_tile.obj")}</uri></mesh></geometry>{pbr_xml("asphalt", 0.04)}</visual>'
        )

    # 3 处不同高度与间距废墟（R1=4.2m, R2=5.3m, R3=3.6m）
    ruins_xml = []
    for r in meta["ruins"]:
        cx = 0.5 * (r["x_min"] + r["x_max"])
        sx = r["x_max"] - r["x_min"]
        h = r["z_max"]
        ruins_xml.append(
            f'<collision name="c_{r["id"]}"><pose>{cx:.2f} 96.0 {0.5*h:.2f} 0 0 0</pose><geometry><box><size>{sx:.2f} 11.0 {h:.2f}</size></box></geometry></collision>'
            f'<visual name="v_core_{r["id"]}"><pose>{cx:.2f} 96.0 {0.32*h:.2f} 0 0 0</pose><geometry><box><size>{0.35*sx:.2f} 10.8 {0.64*h:.2f}</size></box></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>'
            f'<visual name="v_s_{r["id"]}"><pose>{cx:.2f} 93.3 0.08 0 0 -1.5708</pose><geometry><mesh><scale>1.08 2.1 {h/3.50:.2f}</scale><uri>{mesh_uri("fractured_wall_segment.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>'
            f'<visual name="v_n_{r["id"]}"><pose>{cx:.2f} 98.7 0.08 0 0 1.5708</pose><geometry><mesh><scale>1.08 2.1 {h/3.65:.2f}</scale><uri>{mesh_uri("fractured_wall_segment.obj")}</uri></mesh></geometry>{pbr_xml("fractured_concrete", 0.03)}</visual>'
            f'<visual name="v_rub_{r["id"]}"><pose>{cx - 1.2:.2f} 96.0 0.08 0 0 0.4</pose><geometry><mesh><scale>0.85 1.35 {h/3.5:.2f}</scale><uri>{mesh_uri("rubble_mound_base.obj")}</uri></mesh></geometry>{pbr_xml("rubble_aggregate", 0.02)}</visual>'
        )

    # 街角遮挡高楼
    bldg_xml = []
    for b in meta["occluder_buildings"]:
        cx = 0.5 * (b["x_min"] + b["x_max"]); cy = 0.5 * (b["y_min"] + b["y_max"])
        sx = b["x_max"] - b["x_min"]; sy = b["y_max"] - b["y_min"]; h = b["z_max"]
        bldg_xml.append(
            f'<collision name="cb_{b["id"]}"><pose>{cx:.2f} {cy:.2f} {0.5*h:.2f} 0 0 0</pose><geometry><box><size>{sx:.2f} {sy:.2f} {h:.2f}</size></box></geometry></collision>'
            f'<visual name="vb_{b["id"]}"><pose>{cx:.2f} {cy:.2f} {0.5*h:.2f} 0 0 0</pose><geometry><box><size>{sx:.2f} {sy:.2f} {h:.2f}</size></box></geometry>{pbr_xml("facade_concrete", 0.03)}</visual>'
        )

    # P1/P2 高对比风险点标记
    pts_xml = []
    for pid, ps in meta["conflict_points"].items():
        px, py, pz = ps["pos"]; rr, gg, bb = ps["rgb"]
        pts_xml.append(
            f'<model name="{pid}"><static>true</static><pose>{px:.2f} {py:.2f} {pz:.2f} 0 0 0</pose><link name="pl">'
            f'<visual name="v"><geometry><sphere><radius>{ps["radius"]:.2f}</radius></sphere></geometry>'
            f'<material><ambient>{rr:.2f} {gg:.2f} {bb:.2f} 1</ambient><diffuse>{rr:.2f} {gg:.2f} {bb:.2f} 1</diffuse>'
            f'<emissive>{rr*0.35:.2f} {gg*0.35:.2f} {bb*0.2:.2f} 1</emissive></material></visual>'
            f'</link></model>'
        )

    # 4 台预置标定相机
    cams_xml = []
    for cname, cs in meta["cameras"].items():
        p, t = cs["pos"], cs["target"]
        rpy = look_at_rpy(p, t)
        cams_xml.append(f"""
    <model name="{cname}"><static>true</static><pose>{p[0]:.2f} {p[1]:.2f} {p[2]:.2f} {rpy}</pose><link name="cl">
      <sensor name="{cname}_s" type="camera"><always_on>1</always_on><update_rate>5</update_rate>
        <topic>{cs['topic']}</topic>
        <camera><horizontal_fov>1.15</horizontal_fov><image><width>960</width><height>540</height><format>R8G8B8</format></image><clip><near>0.15</near><far>260</far></clip></camera>
      </sensor>
    </link></model>""")

    return f"""<?xml version="1.0" ?>
<!--
================================================================================
文件名称：world/zones/sequence.sdf
所属步骤：A07（场景四，连续废墟、街角盲区和观测冲突）
功能说明：
  N_AVE 连续三处废墟（R1=4.2m -> 短间隔10m -> R2=5.3m -> 长空档32m -> R3=3.6m）
  与中东支路动态盲区 P1_CURRENT、核心遮挡高楼 BLDG_IE_N(28m) 及远端 P2_NEXT 构成
  不可被 H 单一固定视点同时看清的观测冲突场景。全部 <scale> 均置于 <geometry><mesh> 内。
================================================================================
-->
<sdf version="1.8">
  <world name="subject2_a07_sequence">
    <physics name="default_physics" type="dart"><max_step_size>0.01</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>100</real_time_update_rate></physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.50 0.52 0.55 1.0</ambient><background>0.68 0.79 0.90 1.0</background><shadows>true</shadows><grid>false</grid></scene>
    <light type="directional" name="sun_a07">
      <cast_shadows>true</cast_shadows><pose>85 75 80 0 0 0</pose>
      <diffuse>0.95 0.92 0.86 1</diffuse><specular>0.30 0.30 0.28 1</specular>
      <direction>-0.38 0.32 -0.87</direction>
    </light>
    <model name="outer_ground"><static>true</static><link name="g">
      <collision name="c"><pose>85 75 -0.05 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>240 200</size></plane></geometry></collision>
      <visual name="v"><pose>85 75 -0.01 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>240 200</size></plane></geometry>
        <material><ambient>0.38 0.37 0.34 1</ambient><diffuse>0.46 0.44 0.40 1</diffuse></material></visual>
    </link></model>
    <model name="z4_roads"><static>true</static><link name="rl">
      <collision name="cn"><pose>80 96 0.04 0 0 0</pose><geometry><box><size>90 12 0.08</size></box></geometry></collision>
      <collision name="cb"><pose>106 60 0.04 0 0 0</pose><geometry><box><size>44 10 0.08</size></box></geometry></collision>
      {''.join(roads_xml)}
    </link></model>
    <model name="z4_ruins_sequence"><static>true</static><link name="rsl">{''.join(ruins_xml)}</link></model>
    <model name="z4_occluder_buildings"><static>true</static><link name="obl">{''.join(bldg_xml)}</link></model>
    {''.join(pts_xml)}
    {''.join(cams_xml)}
  </world>
</sdf>
"""


def main() -> None:
    ZONE_DIR.mkdir(parents=True, exist_ok=True)
    meta = build_sequence_metadata()
    (ZONE_DIR / "sequence_meta.yaml").write_text(yaml.safe_dump(meta, allow_unicode=True, sort_keys=False), encoding="utf-8")
    (ZONE_DIR / "sequence.sdf").write_text(build_sequence_sdf(meta), encoding="utf-8")
    print(json.dumps({"status": "A07_SEQUENCE_ZONE_BUILT_OK", "sdf": str(ZONE_DIR / "sequence.sdf")}, ensure_ascii=False))


if __name__ == "__main__":
    main()
