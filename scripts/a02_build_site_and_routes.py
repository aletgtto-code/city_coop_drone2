#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a02_build_site_and_routes.py
所属步骤：A02（确定街区总图、道路高程与路线族）
功能说明：
  本脚本是 A02 的核心程序化生成与几何建景工具，严格在 /home/a/city_coop_drone/execute/subject2/
  目录内生成以下全部正式交付产物（同时输出总图与划分清单至 A02 验收目录）：
  1. 灾前路面高程场与道路边界：
     - world/base/road_surface.npz（0.5 m 分辨率 321x241 网格：x_vec, y_vec, z0_m, road_mask）
     - world/base/road_surface.yaml（显式声明 .npz 字段格式、单位、ENU 范围与光滑坡道解析公式）
  2. 街区建筑地块、道路网、四类灾损区、等待区、恢复段、起终缓冲与双盲区冲突对：
     - world/zones.yaml
  3. 路线族 L1–L5 开发路线锚点与 L6 未见路线规则化隔离生成器配置：
     - routes/anchors.yaml
  4. Ignition Gazebo Fortress 6.18.0 三维街区总图世界文件（用于可视化核验 160x120 m 尺度、
     沥青路/标线/人行道、建筑立面轮廓、平滑坡道、四区标示与双机初始位置）：
     - world/a02_site_layout.sdf
  5. 验收证据图与训练/测试布局签名零重复清单：
     - /home/a/city_coop_drone/review/subject2_review/A02/R03/site_plan.png
     - /home/a/city_coop_drone/review/subject2_review/A02/R03/split_manifest.csv

坐标系与单位：
  - 世界局部坐标系：ENU（X 东向 [0, 160] m，Y 北向 [0, 120] m，Z 天向高度 m）；
  - 近地机 L 固定参考高度基准：z_ref(x, y) = z0(x, y) + 2.0 m；
  - 高空机 H 观测高度带：z_H ∈ [14.0, 18.0] m（高于原路面，固定俯视 50°）。
================================================================================
"""

import csv
import hashlib
import json
import math
import random
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np
import yaml


# ==================== 第一部分：工程路径与 160x120 m 街区全局几何常量 ====================
PROJECT_ROOT = Path(__file__).resolve().parent.parent
REVIEW_DIR = Path("/home/a/city_coop_drone/review/subject2_review/A02/R03")

SITE_WIDTH_X = 160.0   # 东西向总长 160 m
SITE_DEPTH_Y = 120.0   # 南北向总宽 120 m
GRID_RES = 0.5         # 灾前高程网格分辨率 0.5 m（321 x 241）

# 道路中心线坐标与宽幅定义（机动车道宽 12 m + 两侧各 2 m 人行道 = 建筑立面间 16 m 净宽）
# 宽幅设计保证即使测试 4~5 m 走廊半宽变体（总宽 8~10 m），两侧距建筑仍有 >= 3 m 净余量
MAIN_ROAD_WIDTH = 12.0
BRANCH_ROAD_WIDTH = 10.0
SIDEWALK_WIDTH = 2.0

ROADS: Dict[str, Dict[str, Any]] = {
    "S_AVE": {
        "name": "南主干道",
        "type": "main_ew",
        "x_min": 10.0, "x_max": 150.0,
        "y_center": 24.0, "width": MAIN_ROAD_WIDTH,
        "y_min": 18.0, "y_max": 30.0,
    },
    "N_AVE": {
        "name": "北主干道",
        "type": "main_ew",
        "x_min": 10.0, "x_max": 150.0,
        "y_center": 96.0, "width": MAIN_ROAD_WIDTH,
        "y_min": 90.0, "y_max": 102.0,
    },
    "W_CONN": {
        "name": "西横向连接路",
        "type": "conn_ns",
        "x_center": 24.0, "width": MAIN_ROAD_WIDTH,
        "x_min": 18.0, "x_max": 30.0,
        "y_min": 18.0, "y_max": 102.0,
    },
    "C_CONN": {
        "name": "中横向连接路",
        "type": "conn_ns",
        "x_center": 80.0, "width": MAIN_ROAD_WIDTH,
        "x_min": 74.0, "x_max": 86.0,
        "y_min": 18.0, "y_max": 102.0,
    },
    "E_CONN": {
        "name": "东横向连接路（含平滑坡道）",
        "type": "conn_ns_ramp",
        "x_center": 136.0, "width": MAIN_ROAD_WIDTH,
        "x_min": 130.0, "x_max": 142.0,
        "y_min": 18.0, "y_max": 102.0,
    },
    "B_ALLEY": {
        "name": "中东横向支路（盲区与动态接入支路）",
        "type": "branch_ew",
        "x_min": 74.0, "x_max": 142.0,
        "y_center": 60.0, "width": BRANCH_ROAD_WIDTH,
        "y_min": 55.0, "y_max": 65.0,
    },
}

# 原街坊足迹与逐栋灾损等级。垮塌朝向决定临街破口和墙脚裙坡的朝向。
BUILDINGS: List[Dict[str, Any]] = [
    # 外围南侧街坊（Y in [2, 15]）
    {"id": "BLDG_S1", "label": "南1号综合楼", "x_min": 16.0, "x_max": 48.0, "y_min": 2.0, "y_max": 15.0, "height": 9.5, "damage_grade": "轻损", "collapse_side": "north", "linked_zone": "Z1_WALL", "color": [0.68, 0.64, 0.58]},
    {"id": "BLDG_S2", "label": "南2号办公楼", "x_min": 54.0, "x_max": 102.0, "y_min": 2.0, "y_max": 15.0, "height": 11.5, "damage_grade": "重损半塌", "collapse_side": "north", "linked_zone": "Z1_WALL", "color": [0.62, 0.65, 0.68]},
    {"id": "BLDG_S3", "label": "南3号住宅楼", "x_min": 108.0, "x_max": 146.0, "y_min": 2.0, "y_max": 15.0, "height": 7.5, "damage_grade": "轻损", "collapse_side": "north", "linked_zone": "Z1_WALL", "color": [0.70, 0.62, 0.56]},
    # 外围北侧街坊（Y in [105, 118]）
    {"id": "BLDG_N1", "label": "北1号住宅楼", "x_min": 16.0, "x_max": 52.0, "y_min": 105.0, "y_max": 118.0, "height": 9.0, "damage_grade": "轻损", "collapse_side": "south", "linked_zone": "Z4_SEQUENCE", "color": [0.66, 0.63, 0.60]},
    {"id": "BLDG_N2", "label": "北2号高层楼", "x_min": 58.0, "x_max": 104.0, "y_min": 105.0, "y_max": 118.0, "height": 11.0, "damage_grade": "重损半塌", "collapse_side": "south", "linked_zone": "Z4_SEQUENCE", "color": [0.58, 0.62, 0.67]},
    {"id": "BLDG_N3", "label": "北3号商住楼", "x_min": 110.0, "x_max": 146.0, "y_min": 105.0, "y_max": 118.0, "height": 10.0, "damage_grade": "中损", "collapse_side": "south", "linked_zone": "Z4_SEQUENCE", "color": [0.69, 0.66, 0.61]},
    # 外围西侧街坊（X in [2, 15]）
    {"id": "BLDG_W1", "label": "西1号楼", "x_min": 2.0, "x_max": 15.0, "y_min": 32.0, "y_max": 58.0, "height": 11.2, "damage_grade": "重损半塌", "collapse_side": "east", "linked_zone": "Z2_SLAB", "color": [0.65, 0.64, 0.62]},
    {"id": "BLDG_W2", "label": "西2号楼", "x_min": 2.0, "x_max": 15.0, "y_min": 64.0, "y_max": 88.0, "height": 10.2, "damage_grade": "中损", "collapse_side": "east", "linked_zone": "Z2_SLAB", "color": [0.60, 0.63, 0.65]},
    # 外围东侧街坊（X in [145, 158]）
    {"id": "BLDG_E1", "label": "东1号楼", "x_min": 145.0, "x_max": 158.0, "y_min": 32.0, "y_max": 58.0, "height": 8.5, "damage_grade": "轻损", "collapse_side": "west", "linked_zone": "Z3_TRAFFIC", "color": [0.64, 0.61, 0.58]},
    {"id": "BLDG_E2", "label": "东2号楼", "x_min": 145.0, "x_max": 158.0, "y_min": 64.0, "y_max": 88.0, "height": 9.2, "damage_grade": "轻损", "collapse_side": "west", "linked_zone": "Z3_TRAFFIC", "color": [0.61, 0.64, 0.67]},
    # 中心西街坊（X in [33, 71], Y in [33, 87]，分南北两栋留中庭）
    {"id": "BLDG_IW_S", "label": "中西南高层楼", "x_min": 33.0, "x_max": 71.0, "y_min": 33.0, "y_max": 57.0, "height": 10.8, "damage_grade": "中损", "collapse_side": "south", "linked_zone": "Z1_WALL", "color": [0.63, 0.60, 0.56]},
    {"id": "BLDG_IW_N", "label": "中西北高层楼", "x_min": 33.0, "x_max": 71.0, "y_min": 63.0, "y_max": 87.0, "height": 11.0, "damage_grade": "中损", "collapse_side": "west", "linked_zone": "Z2_SLAB", "color": [0.57, 0.60, 0.64]},
    # 中心东街坊（支路以北保留低于 H 高度带的实体遮挡残核）
    {"id": "BLDG_IE_S", "label": "中东南街角主楼", "x_min": 89.0, "x_max": 127.0, "y_min": 33.0, "y_max": 52.0, "height": 10.5, "damage_grade": "轻损", "collapse_side": "west", "linked_zone": "Z3_TRAFFIC", "color": [0.66, 0.61, 0.55]},
    {"id": "BLDG_IE_N", "label": "中东北街角高楼（核心遮挡体）", "x_min": 89.0, "x_max": 127.0, "y_min": 68.0, "y_max": 87.0, "height": 12.0, "occlusion_core_height_m": 11.15, "damage_grade": "中损", "collapse_side": "south", "linked_zone": "Z4_SEQUENCE", "color": [0.55, 0.58, 0.63]},
]


# ==================== 第二部分：灾前光滑路面高程解析函数与边界判定 ====================
def eval_road_elevation_z0(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """
    计算任意平面坐标 (x, y) 处的灾前原始路面高程 z0(x, y)（单位：m）。
    设计规则：
      1. 街区主基底高程为 0.0 m；
      2. 在东横向连接路 E_CONN（X >= 128 m, Y in [36, 84] m）布置平滑余弦隆起坡道：
         z_ramp(y) = 1.6 * 0.5 * (1 - cos(2*pi*(y - 36)/48))，峰值 1.6 m（位于 Y=60 m），
         最大纵坡 ~10.5%，两端（Y=36 m 与 Y=84 m）高度与一阶导数均严格为 0；
      3. 在支路 B_ALLEY 东接入段（X in [112, 130] m, Y in [53, 67] m）采用五次 Hermite
         平滑过渡函数将支路路面从 0.0 m 连续抬升至 E_CONN 的 z_ramp(y)，消除 T 型路口台阶。
    """
    x_arr = np.asarray(x, dtype=np.float64)
    y_arr = np.asarray(y, dtype=np.float64)

    # 东连接路南北向余弦光滑坡道（Y in [36, 84]）
    in_y_ramp = (y_arr >= 36.0) & (y_arr <= 84.0)
    phase_y = np.clip((y_arr - 36.0) / 48.0, 0.0, 1.0)
    z_y = np.where(in_y_ramp, 1.6 * 0.5 * (1.0 - np.cos(2.0 * math.pi * phase_y)), 0.0)

    # 东西向平滑权重：X >= 130 m 权重为 1；X <= 112 m 权重为 0；中间按 C2 连续五次多项式过渡
    u = np.clip((x_arr - 112.0) / (130.0 - 112.0), 0.0, 1.0)
    w_x = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)

    # 仅在东连接路与中东支路范围内施加坡道高程
    z0 = z_y * w_x
    return z0


def eval_road_mask(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """判定坐标 (x, y) 是否位于灾前机动车道范围内（返回 uint8 掩码：1 为道路，0 为非道路）。"""
    mask = np.zeros_like(x, dtype=np.uint8)
    for r in ROADS.values():
        in_r = (x >= r["x_min"]) & (x <= r["x_max"]) & (y >= r["y_min"]) & (y <= r["y_max"])
        mask = np.where(in_r, 1, mask)
    return mask


# ==================== 第三部分：功能分区、观测冲突对与路线族定义 ====================
def build_zones_dict() -> Dict[str, Any]:
    """构建街区四类灾损区、可等待区、安全恢复段、起终缓冲与双盲区冲突对结构化配置。"""
    return {
        "schema_version": "1.0",
        "step": "A02",
        "coordinate_frame": "ENU",
        "unit": "m",
        "site_bounds": {"x_min": 0.0, "x_max": SITE_WIDTH_X, "y_min": 0.0, "y_max": SITE_DEPTH_Y},
        "road_geometry_summary": {
            "main_carriageway_width_m": MAIN_ROAD_WIDTH,
            "branch_carriageway_width_m": BRANCH_ROAD_WIDTH,
            "sidewalk_width_each_side_m": SIDEWALK_WIDTH,
            "facade_to_facade_main_m": MAIN_ROAD_WIDTH + 2.0 * SIDEWALK_WIDTH,
            "corridor_half_width_nominal_m": 3.0,
            "corridor_half_width_variants_m": [4.0, 5.0],
        },
        "roads": ROADS,
        "buildings": BUILDINGS,
        "disaster_zones": [
            {
                "id": "Z1_WALL",
                "plan_ref": "A04",
                "name": "场景一：断墙、倾斜墙体与高大碎石路障区",
                "road_id": "S_AVE",
                "bounds": {"x_min": 42.0, "x_max": 72.0, "y_min": 18.0, "y_max": 30.0},
                "color_hex": "#D9534F",
                "description": "布置可爬升越过的中高残墙与超走廊上限但侧面留路的高残墙，后接安全恢复段 REC_1",
            },
            {
                "id": "Z2_SLAB",
                "plan_ref": "A05",
                "name": "场景二：倾斜悬空楼板与不规则下穿通道区",
                "road_id": "W_CONN",
                "bounds": {"x_min": 18.0, "x_max": 30.0, "y_min": 42.0, "y_max": 76.0},
                "color_hex": "#F0AD4E",
                "description": "布置顶部受限下方可穿正例、间隙不足反例及双层交叠板测试点",
            },
            {
                "id": "Z3_TRAFFIC",
                "plan_ref": "A06",
                "name": "场景三：相对完整道路上的移动人员与车辆区",
                "road_id": "C_CONN",
                "bounds": {"x_min": 74.0, "x_max": 86.0, "y_min": 38.0, "y_max": 82.0},
                "color_hex": "#5BC0DE",
                "description": "含人行道横穿、暂停折返、支路驶出与首次观察为空随后进入的同初态动态事件",
            },
            {
                "id": "Z4_SEQUENCE",
                "plan_ref": "A07",
                "name": "场景四：连续废墟、街角盲区与观测冲突区",
                "road_id": "N_AVE_and_B_ALLEY",
                "bounds": {"x_min": 44.0, "x_max": 124.0, "y_min": 90.0, "y_max": 102.0},
                "secondary_bounds": {"x_min": 86.0, "x_max": 126.0, "y_min": 55.0, "y_max": 65.0},
                "color_hex": "#9B59B6",
                "description": "沿北主干道布置短间隔连续废墟与长空档恢复段，与中东支路街角动态点构成单视点无法同时看清的观测冲突",
            },
        ],
        "wait_zones": [
            {"id": "WAIT_1", "name": "场景一前等待区", "bounds": {"x_min": 32.0, "x_max": 42.0, "y_min": 18.0, "y_max": 30.0}},
            {"id": "WAIT_2", "name": "场景二前等待区", "bounds": {"x_min": 18.0, "x_max": 30.0, "y_min": 32.0, "y_max": 42.0}},
            {"id": "WAIT_3", "name": "场景三路口前等待区", "bounds": {"x_min": 74.0, "x_max": 86.0, "y_min": 30.0, "y_max": 38.0}},
            {"id": "WAIT_4", "name": "场景四街角前等待区", "bounds": {"x_min": 124.0, "x_max": 134.0, "y_min": 90.0, "y_max": 102.0}},
        ],
        "recovery_segments": [
            {"id": "REC_1", "name": "场景一后安全恢复段", "bounds": {"x_min": 72.0, "x_max": 86.0, "y_min": 18.0, "y_max": 30.0}, "length_m": 14.0},
            {"id": "REC_2", "name": "场景二后安全恢复段", "bounds": {"x_min": 18.0, "x_max": 30.0, "y_min": 76.0, "y_max": 88.0}, "length_m": 12.0},
            {"id": "REC_4", "name": "场景四长空档安全恢复段", "bounds": {"x_min": 70.0, "x_max": 90.0, "y_min": 90.0, "y_max": 102.0}, "length_m": 20.0},
        ],
        "buffers": {
            "start_buffer": {"id": "BUF_START", "name": "起点缓冲与双机起飞区", "bounds": {"x_min": 10.0, "x_max": 22.0, "y_min": 18.0, "y_max": 30.0}},
            "end_buffer_east": {"id": "BUF_END_E", "name": "东侧终点缓冲稳定区", "bounds": {"x_min": 136.0, "x_max": 148.0, "y_min": 18.0, "y_max": 30.0}},
            "end_buffer_north": {"id": "BUF_END_N", "name": "北侧终点缓冲稳定区", "bounds": {"x_min": 134.0, "x_max": 148.0, "y_min": 90.0, "y_max": 102.0}},
            "end_buffer_west": {"id": "BUF_END_W", "name": "西侧组合路线终点缓冲稳定区", "bounds": {"x_min": 18.0, "x_max": 30.0, "y_min": 28.0, "y_max": 38.0}},
        },
        "dual_uav_initial_poses": {
            "low_uav_L": {"x": 14.0, "y": 24.0, "z": 2.0, "yaw_rad": 0.0, "note": "位于起点缓冲中心，高度严格等于 z0(14,24)+2.0 m"},
            "high_uav_H": {"x": 14.0, "y": 24.0, "z": 16.0, "yaw_rad": 0.0, "note": "位于 H 14–18 m 观测带中值，与 L 垂差 14 m"},
        },
        "occlusion_conflict_pair": {
            "id": "CONFLICT_P1_P2",
            "occluder_building_id": "BLDG_IE_N",
            "risk_point_1": {"name": "中东支路动态盲区风险点 P1", "x": 104.0, "y": 60.0, "z": 1.0},
            "risk_point_2": {"name": "北主干道连续废墟后方风险点 P2", "x": 108.0, "y": 96.0, "z": 1.5},
            "h_altitude_band_m": [14.0, 18.0],
            "h_building_clearance_m": 2.0,
            "camera": {"pitch_rad": 0.872665, "hfov_rad": 1.22, "resolution_px": [960, 540], "clip_m": [0.15, 250.0]},
            "design_intent": "用中东北楼真实存在的残核和固定下俯有限视锥共同形成 P1/P2 同帧冲突。",
        },
    }


def make_route_signature(family: str, waypoints_xy: List[List[float]]) -> str:
    """对路线二维控制锚点序列计算规范化 SHA-256 布局拓扑签名（精确到 0.1 m）。"""
    quantized = [[round(float(p[0]), 1), round(float(p[1]), 1)] for p in waypoints_xy]
    payload = json.dumps({"waypoints_xy": quantized}, separators=(",", ":"), sort_keys=True)
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()[:16]


def compute_polyline_length_3d(waypoints_xy: List[List[float]]) -> float:
    """沿分段锚点按 1.0 m 采样累加三维中心线弧长（包含坡道高程变化）。"""
    total = 0.0
    for i in range(len(waypoints_xy) - 1):
        x0, y0 = waypoints_xy[i]
        x1, y1 = waypoints_xy[i + 1]
        seg_len = math.hypot(x1 - x0, y1 - y0)
        n = max(2, int(math.ceil(seg_len)))
        ts = np.linspace(0.0, 1.0, n)
        xs = x0 + ts * (x1 - x0)
        ys = y0 + ts * (y1 - y0)
        zs = eval_road_elevation_z0(xs, ys) + 2.0
        diffs = np.sqrt(np.diff(xs) ** 2 + np.diff(ys) ** 2 + np.diff(zs) ** 2)
        total += float(np.sum(diffs))
    return round(total, 3)


def generate_l6_unseen_routes(dev_signatures: set) -> List[Dict[str, Any]]:
    """
    基于独立隔离测试种子（6001..6012）规则化生成 L6 未见测试路线族。
    生成规则：
      - 在 7 节点道路拓扑图上按随机深度游走生成长度 3~6 段的简单路径（无自交）；
      - 在起止点与允许路宽范围内叠加受控纵向/微横向锚点变体（不越出道路边界）；
      - 严格过滤与 L1–L5 开发路线签名重合的候选，保证 train/dev 与 test_unseen 零交集。
    """
    # 道路拓扑节点（全部位于交叉口中心）
    nodes = {
        "SW": (24.0, 24.0),
        "SC": (80.0, 24.0),
        "SE": (136.0, 24.0),
        "MC": (80.0, 60.0),
        "ME": (136.0, 60.0),
        "NW": (24.0, 96.0),
        "NC": (80.0, 96.0),
        "NE": (136.0, 96.0),
    }
    adj = {
        "SW": ["SC", "NW"],
        "SC": ["SW", "SE", "MC"],
        "SE": ["SC", "ME"],
        "MC": ["SC", "NC", "ME"],
        "ME": ["SE", "NE", "MC"],
        "NW": ["SW", "NC"],
        "NC": ["NW", "NE", "MC"],
        "NE": ["NC", "ME"],
    }

    unseen_routes: List[Dict[str, Any]] = []
    seen_l6_sigs = set()
    test_seeds = list(range(6001, 6013))

    for seed in test_seeds:
        rng = random.Random(seed)
        for attempt in range(80):
            start = rng.choice(list(nodes.keys()))
            target_hops = rng.randint(3, 5)
            path_nodes = [start]
            cur = start
            for _ in range(target_hops):
                cands = [nb for nb in adj[cur] if nb not in path_nodes]
                if not cands:
                    break
                nxt = rng.choice(cands)
                path_nodes.append(nxt)
                cur = nxt
            if len(path_nodes) < 4:
                continue

            # 组装坐标并在起止端沿首末路段微调 4~10 m 形成唯一未见起终布局
            pts = [list(nodes[n]) for n in path_nodes]
            # 首段微缩
            dx0, dy0 = pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]
            d0 = math.hypot(dx0, dy0)
            trim0 = rng.choice([4.0, 6.0, 8.0, 10.0])
            pts[0] = [round(pts[0][0] + dx0 / d0 * trim0, 1), round(pts[0][1] + dy0 / d0 * trim0, 1)]
            # 末段微缩
            dx1, dy1 = pts[-2][0] - pts[-1][0], pts[-2][1] - pts[-1][1]
            d1 = math.hypot(dx1, dy1)
            trim1 = rng.choice([4.0, 6.0, 8.0, 10.0])
            pts[-1] = [round(pts[-1][0] + dx1 / d1 * trim1, 1), round(pts[-1][1] + dy1 / d1 * trim1, 1)]

            sig = make_route_signature("L6", pts)
            if sig not in dev_signatures and sig not in seen_l6_sigs:
                seen_l6_sigs.add(sig)
                unseen_routes.append(
                    {
                        "id": f"L6_unseen_{seed}",
                        "family": "L6",
                        "split": "test_unseen",
                        "seed": seed,
                        "node_sequence": path_nodes,
                        "waypoints_xy": pts,
                        "length_3d_m": compute_polyline_length_3d(pts),
                        "signature": sig,
                    }
                )
                break

    return unseen_routes


def build_routes_dict() -> Tuple[Dict[str, Any], List[Dict[str, Any]]]:
    """构建 L1–L5 开发路线与 L6 隔离测试路线锚点字典及划分清单行。"""
    dev_specs = [
        {
            "id": "L1_straight_01",
            "family": "L1",
            "name": "L1 直线基准路线（南主干道东行，穿 Z1 与 REC_1）",
            "split": "dev",
            "seed": 1001,
            "waypoints_xy": [[14.0, 24.0], [142.0, 24.0]],
            "zones_covered": ["Z1_WALL", "WAIT_1", "REC_1"],
            "has_ramp": False,
        },
        {
            "id": "L2_right_angle_01",
            "family": "L2",
            "name": "L2 直角弯路线（南主干道转中连接路北行，穿 Z1 与 Z3）",
            "split": "dev",
            "seed": 2001,
            "waypoints_xy": [[14.0, 24.0], [80.0, 24.0], [80.0, 96.0]],
            "zones_covered": ["Z1_WALL", "REC_1", "WAIT_3", "Z3_TRAFFIC"],
            "has_ramp": False,
        },
        {
            "id": "L3_s_curve_01",
            "family": "L3",
            "name": "L3 S弯路线（西连接路->北主干道->中连接路->支路->东坡道）",
            "split": "dev",
            "seed": 3001,
            "waypoints_xy": [[14.0, 24.0], [24.0, 24.0], [24.0, 96.0], [80.0, 96.0], [80.0, 60.0], [136.0, 60.0], [136.0, 96.0]],
            "zones_covered": ["WAIT_2", "Z2_SLAB", "REC_2", "Z4_SEQUENCE", "Z3_TRAFFIC"],
            "has_ramp": True,
        },
        {
            "id": "L4_u_turn_01",
            "family": "L4",
            "name": "L4 平行街区 U 弯回头路线（南主干道->东坡道->北主干道西行）",
            "split": "dev",
            "seed": 4001,
            "waypoints_xy": [[14.0, 24.0], [136.0, 24.0], [136.0, 96.0], [24.0, 96.0]],
            "zones_covered": ["Z1_WALL", "WAIT_4", "Z4_SEQUENCE", "REC_4"],
            "has_ramp": True,
        },
        {
            "id": "L5_urban_combo_01",
            "family": "L5",
            "name": "L5 全街区无自交组合路线（覆盖四类灾损区、坡道、支路盲区与恢复段）",
            "split": "dev",
            "seed": 5001,
            "waypoints_xy": [[14.0, 24.0], [80.0, 24.0], [80.0, 60.0], [136.0, 60.0], [136.0, 96.0], [24.0, 96.0], [24.0, 32.0]],
            "zones_covered": ["Z1_WALL", "REC_1", "WAIT_3", "Z3_TRAFFIC", "Z4_SEQUENCE", "REC_4", "Z2_SLAB"],
            "has_ramp": True,
        },
    ]

    dev_signatures = set()
    for r in dev_specs:
        r["length_3d_m"] = compute_polyline_length_3d(r["waypoints_xy"])
        r["signature"] = make_route_signature(r["family"], r["waypoints_xy"])
        r["start_z_ref_m"] = round(float(eval_road_elevation_z0(r["waypoints_xy"][0][0], r["waypoints_xy"][0][1])) + 2.0, 3)
        r["end_z_ref_m"] = round(float(eval_road_elevation_z0(r["waypoints_xy"][-1][0], r["waypoints_xy"][-1][1])) + 2.0, 3)
        dev_signatures.add(r["signature"])

    l6_routes = generate_l6_unseen_routes(dev_signatures)

    anchors_doc = {
        "schema_version": "1.0",
        "step": "A02",
        "coordinate_frame": "ENU",
        "reference_altitude_offset_m": 2.0,
        "corner_fillet_radius_suggestion_m": 6.0,
        "dev_routes": dev_specs,
        "l6_unseen_generator": {
            "description": "L6 随机未见测试路线生成器规则与隔离测试种子池（严禁参与训练与开发调参）",
            "seed_range_reserved_for_test_unseen": [6001, 6999],
            "dev_seed_range": [1001, 5999],
            "hop_count_range": [3, 5],
            "simple_path_no_self_intersection": True,
            "generated_preview_count": len(l6_routes),
            "routes": l6_routes,
        },
    }

    manifest_rows: List[Dict[str, Any]] = []
    for r in dev_specs:
        manifest_rows.append(
            {
                "route_id": r["id"],
                "family": r["family"],
                "split": r["split"],
                "seed": r["seed"],
                "waypoint_count": len(r["waypoints_xy"]),
                "length_3d_m": r["length_3d_m"],
                "signature_sha256_16": r["signature"],
            }
        )
    for r in l6_routes:
        manifest_rows.append(
            {
                "route_id": r["id"],
                "family": r["family"],
                "split": r["split"],
                "seed": r["seed"],
                "waypoint_count": len(r["waypoints_xy"]),
                "length_3d_m": r["length_3d_m"],
                "signature_sha256_16": r["signature"],
            }
        )

    return anchors_doc, manifest_rows


# ==================== 第四部分：生成 A02 Ignition Gazebo 三维街区总图世界 ====================
def damaged_building_sdf(b: Dict[str, Any], material_for=None) -> str:
    """在局部坐标装配楼体，局部 -Y 始终朝向受损临街面。"""
    face = b["collapse_side"]
    yaw = {"south": 0, "east": math.pi / 2, "north": math.pi, "west": -math.pi / 2}[face]
    along_x = face in ("south", "north")
    dims = (b["x_max"] - b["x_min"], b["y_max"] - b["y_min"])
    width, depth = dims if along_x else dims[::-1]
    x, y = ((b[f"{a}_min"] + b[f"{a}_max"]) / 2 for a in ("x", "y"))
    h = b["height"]
    severity = {"轻损": 0, "中损": 1, "重损半塌": 2}[b["damage_grade"]]
    core_h = b.get("occlusion_core_height_m", h - (1.6, 2.5, 3.5)[severity])
    # 在标称高度允许的范围内微调一般残核，给每层留足梁下净空。
    floors = min(range(2, 5), key=lambda n: (max(n * 2.6 - core_h, core_h - n * 3.3, 0),
                                             abs(core_h / n - 2.9)))
    core_h = min(max(core_h, floors * 2.6), floors * 3.3)
    edge = -depth / 2
    parts = [f'<model name="{b["id"]}"><static>true</static>'
             f'<pose>{x} {y} 0 0 0 {yaw:.12f}</pose><link name="structure">']
    palette = {
        "facade_concrete": tuple(b["color"]), "fractured_concrete": (0.45, 0.40, 0.34),
        "window_glass": (0.09, 0.14, 0.17), "rebar_rusted": (0.34, 0.18, 0.10),
        "rubble_aggregate": (0.50, 0.43, 0.36), "curb_concrete": (0.50, 0.50, 0.47),
    }

    # 实体件的可视与碰撞共用位姿和尺寸。钢筋与窗饰只作可视细节。
    def part(name, pose, shape, material, solid=True):
        pose_xml = "<pose>" + " ".join(f"{v:.6f}" for v in pose) + "</pose>"
        geometry = f"<geometry>{shape}</geometry>"
        if material_for:
            color = material_for(material)
        else:
            rgb = " ".join(map(str, palette[material]))
            color = f"<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>"
        parts.append(f'<visual name="{name}">{pose_xml}{geometry}{color}</visual>')
        if solid:
            parts.append(f'<collision name="{name}_col">{pose_xml}{geometry}</collision>')

    def box(name, pos, size, material="facade_concrete", solid=True):
        dims_xml = " ".join(f"{v:.6f}" for v in size)
        part(name, (*pos, 0, 0, 0), f"<box><size>{dims_xml}</size></box>", material, solid)

    def mesh(name, file, pos, scale, material, roll=0, pitch=0, angle=0, solid=True):
        scale_xml = " ".join(f"{v:.6f}" for v in scale)
        shape = (f"<mesh><uri>assets/meshes/{file}.obj</uri>"
                 f"<scale>{scale_xml}</scale></mesh>")
        part(name, (*pos, roll, pitch, angle), shape, material, solid)

    # 残核内缩让窗框有真实进深。遮挡验算直接读 SDF 的这块实心碰撞几何。
    front = edge + 0.52
    box("retained_core", (0, 0.14, core_h / 2), (width - 0.66, depth - 0.76, core_h))
    # 后翼顶板支撑设备；顶板底面与残核相接，设备底面与顶板齐平。
    wing_top = h - .53
    box("rear_upper_wing", (-width * .12, depth * .23, (wing_top + core_h) / 2),
        (width * .69, depth * .47, wing_top - core_h))
    box("intact_parapet", (-width * .21, depth * .43, h - .265), (width * .49, .22, .53))
    box("broken_parapet_return", (width * .15, depth * .31, h - .36), (.24, depth * .24, .54))

    # 临街层间梁、窗间柱和外挑窗台组成退入式开间，局部缺柱直接露出断层背板。
    bays = max(4, round(width / 3.35))
    # 按残核而非女儿墙顶计算楼层，预留可核验的梁下净空。
    step = core_h / floors
    for floor in range(floors):
        z = floor * step
        box(f"sill_course_{floor}", (0, front - .25, z + .17),
            (width - .7, .43, .34), "curb_concrete")
        for bay in range(bays):
            u = (bay + .5 - bays / 2) * (width - .9) / bays
            # 破口下宽上窄，并保留不规则半截边柱。
            broken = severity > 0 and floor == floors - 1 and abs(u - width * .18) < (1.55 + severity)
            if broken:
                continue
            box(f"pier_{floor}_{bay}", (u - .63, front - .23, z + (step + .45) / 2),
                (.42, .46, step - .45))
            pane = (1.02, .032, step * .47)
            if (bay + floor) % (4 - severity):
                box(f"recessed_glazing_{floor}_{bay}", (u + .10, front - .07, z + step * .56),
                    pane, "window_glass", False)
            box(f"window_head_{floor}_{bay}", (u + .05, front - .31, z + step * .86),
                (1.26, .26, .16), "curb_concrete")

    # 在临街破口上方布置斜板。按 OBJ 实际顶点求最低点，板底接触残核，
    # 并将斜板留在后翼的平面足迹以外，避免穿入屋面或后翼。
    roof_scale = np.array([min(width / 9, 1.35), min(depth / 9, 1.18), .45])
    roof_roll, roof_pitch = .055, -.045
    slab_file = PROJECT_ROOT / "world/assets/meshes/fractured_slab.obj"
    slab_vertices = np.array([line.split()[1:4] for line in slab_file.read_text().splitlines()
                              if line.startswith("v ")], dtype=float) * roof_scale
    r, p = roof_roll, roof_pitch
    local_heights = (-math.sin(p) * slab_vertices[:, 0] +
                     math.cos(p) * (math.sin(r) * slab_vertices[:, 1] +
                                    math.cos(r) * slab_vertices[:, 2]))
    mesh("tilted_roof_break", "fractured_slab", (width * .16, -depth * .26, math.ceil((core_h - min(local_heights)) * 1e6) / 1e6),
         roof_scale, "fractured_concrete", roll=r, pitch=p)
    mesh("jagged_edge", "fractured_wall_segment", (width * .16, front - .16, core_h - 1.52),
         (.62, .37, .55), "fractured_concrete", angle=.04)
    mesh("anchored_rebar", "exposed_rebar_bundle", (width * .16, front - .23, core_h - .91),
         (.85, .40, .8), "rebar_rusted", pitch=.58, angle=-1.25, solid=False)
    box("roof_equipment", (-width * .21, depth * .26, wing_top + .265), (1.55, 1.1, .53), "curb_concrete")

    # 墙脚按灾损程度顺坡铺碎块，保留 Z3 车道；更大的路面塌落段由各分区布置。
    apron_ground = b.get("apron_ground", 0.0)
    mesh("fallen_apron", "rubble_mound_base", (width * .16, edge - .32, apron_ground),
         (.84 + .3 * severity, .48 + .09 * severity, .47 + .25 * severity), "rubble_aggregate")
    for index in range(4 + 2 * severity):
        scale = 1.0 - .055 * index
        mesh(f"apron_fragment_{index}", "boulder_medium" if index < 3 else "boulder_small",
             (width * .16 - 2.2 + .65 * index, edge - .91 - .17 * (index % 3), apron_ground),
             (scale, scale, scale), "fractured_concrete", angle=index * 1.41)
    parts.append("</link></model>")
    return "\n".join(parts)


def build_a02_sdf_world(zones: Dict[str, Any]) -> str:
    """
    生成 world/a02_site_layout.sdf：
    在 Ignition Gazebo Fortress 6.18.0 中直观呈现 160x120 m 街区总图：
      - 深灰沥青道路与人行道缘石、白色双黄/虚线标线；
      - 东连接路与中东支路平滑坡道几何分段（精确采样 z0 高程，直观可见坡道起伏）；
      - 14 栋带屋顶女儿墙与层次材质的城市多层建筑（高 7.5–12 m，其中中东北核心遮挡楼 12 m）；
      - 四类灾损区、起终缓冲区与双机（L 2 m / H 16 m）初始起飞点地面与空间标识。
    """
    lines: List[str] = [
        '<?xml version="1.0" ?>',
        "<!--",
        "================================================================================",
        "文件名称：world/a02_site_layout.sdf",
        "所属步骤：A02（确定街区总图、道路高程与路线族）",
        "功能说明：",
        "  160 m x 120 m 城市街区总图与灾前道路高程三维布局世界（Ignition Gazebo Fortress 6.18.0）。",
        "  包含两条平行主干道、三条横向连接路、一条中东支路、东侧平滑坡道（最高 +1.6 m）、",
        "  14 栋真实尺度城市建筑体块（7.5–12 m）、四类灾损规划分区标示与双机初始位姿标识。",
        "  （精细化灾损废墟资产与纹理将在 A03–A07 依次深化加载。）",
        "================================================================================",
        "-->",
        '<sdf version="1.8">',
        '  <world name="subject2_a02_site">',
        '    <physics name="default_physics" type="dart">',
        "      <max_step_size>0.01</max_step_size>",
        "      <real_time_factor>1.0</real_time_factor>",
        "      <real_time_update_rate>100</real_time_update_rate>",
        "    </physics>",
        '    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>',
        '    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>',
        '    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>',
        "    <scene>",
        "      <ambient>0.48 0.48 0.50 1.0</ambient>",
        "      <background>0.68 0.78 0.88 1.0</background>",
        "      <shadows>true</shadows>",
        "    </scene>",
        '    <light type="directional" name="sun_a02">',
        "      <cast_shadows>true</cast_shadows>",
        "      <pose>80 60 120 0 0 0</pose>",
        "      <diffuse>0.92 0.90 0.85 1</diffuse>",
        "      <specular>0.25 0.25 0.25 1</specular>",
        "      <direction>-0.38 0.28 -0.88</direction>",
        "    </light>",
        "",
        "    <!-- 基底城市地块与人行道铺装（180m x 140m） -->",
        '    <model name="city_base_ground">',
        "      <static>true</static>",
        '      <link name="base_link">',
        '        <collision name="col"><pose>80 60 -0.05 0 0 0</pose><geometry><box><size>180 140 0.1</size></box></geometry></collision>',
        '        <visual name="vis"><pose>80 60 -0.05 0 0 0</pose><geometry><box><size>180 140 0.1</size></box></geometry>',
        "          <material><ambient>0.52 0.53 0.51 1</ambient><diffuse>0.62 0.63 0.60 1</diffuse></material></visual>",
        "      </link>",
        "    </model>",
    ]

    # 1. 铺设平坦沥青主路与连接路 + 中心标线
    flat_road_segments = [
        ("road_s_ave", 80.0, 24.0, 140.0, 12.0),
        ("road_n_ave", 80.0, 96.0, 140.0, 12.0),
        ("road_w_conn", 24.0, 60.0, 12.0, 84.0),
        ("road_c_conn", 80.0, 60.0, 12.0, 84.0),
        ("road_b_alley_flat", 93.0, 60.0, 38.0, 10.0),
        ("road_e_conn_south", 136.0, 27.0, 12.0, 18.0),
        ("road_e_conn_north", 136.0, 93.0, 12.0, 18.0),
    ]
    lines.append('    <model name="asphalt_roads_flat"><static>true</static><link name="roads_link">')
    for rname, cx, cy, sx, sy in flat_road_segments:
        lines.append(
            f'      <collision name="col_{rname}"><pose>{cx:.2f} {cy:.2f} 0.01 0 0 0</pose>'
            f'<geometry><box><size>{sx:.2f} {sy:.2f} 0.02</size></box></geometry></collision>'
        )
        lines.append(
            f'      <visual name="vis_{rname}"><pose>{cx:.2f} {cy:.2f} 0.01 0 0 0</pose>'
            f'<geometry><box><size>{sx:.2f} {sy:.2f} 0.02</size></box></geometry>'
            f'<material><ambient>0.18 0.19 0.21 1</ambient><diffuse>0.23 0.24 0.26 1</diffuse></material></visual>'
        )
    # 道路虚线标线（东西主干道中心黄线）
    for y_line, tag in [(24.0, "s"), (96.0, "n")]:
        lines.append(
            f'      <visual name="lane_{tag}"><pose>80.0 {y_line:.1f} 0.025 0 0 0</pose>'
            f'<geometry><box><size>136.0 0.22 0.01</size></box></geometry>'
            f'<material><ambient>0.85 0.72 0.15 1</ambient><diffuse>0.95 0.80 0.18 1</diffuse></material></visual>'
        )
    lines.append("    </link></model>")

    # 2. 东连接路与中东支路平滑坡道（分段倾斜板件，精确贴合 eval_road_elevation_z0）
    lines.append('    <model name="east_connector_smooth_ramp"><static>true</static><link name="ramp_link">')
    ys_ramp = np.linspace(36.0, 84.0, 25)
    for i in range(len(ys_ramp) - 1):
        y0, y1 = float(ys_ramp[i]), float(ys_ramp[i + 1])
        z0_p = float(eval_road_elevation_z0(136.0, y0))
        z1_p = float(eval_road_elevation_z0(136.0, y1))
        ym = 0.5 * (y0 + y1)
        zm = 0.5 * (z0_p + z1_p)
        dy = y1 - y0
        dz = z1_p - z0_p
        seg_l = math.hypot(dy, dz) + 0.05
        roll = math.atan2(dz, dy)
        # 坡道面层与支撑路基
        lines.append(
            f'      <collision name="ramp_c_{i}"><pose>136.0 {ym:.3f} {zm - 0.08:.3f} {roll:.5f} 0 0</pose>'
            f'<geometry><box><size>12.0 {seg_l:.3f} 0.16</size></box></geometry></collision>'
        )
        lines.append(
            f'      <visual name="ramp_v_{i}"><pose>136.0 {ym:.3f} {zm - 0.08:.3f} {roll:.5f} 0 0</pose>'
            f'<geometry><box><size>12.0 {seg_l:.3f} 0.16</size></box></geometry>'
            f'<material><ambient>0.22 0.24 0.28 1</ambient><diffuse>0.28 0.30 0.34 1</diffuse></material></visual>'
        )
        if zm > 0.15:
            lines.append(
                f'      <visual name="ramp_pier_{i}"><pose>136.0 {ym:.3f} {0.5 * (zm - 0.16):.3f} 0 0 0</pose>'
                f'<geometry><box><size>11.6 {dy:.3f} {max(0.05, zm - 0.16):.3f}</size></box></geometry>'
                f'<material><ambient>0.46 0.47 0.48 1</ambient><diffuse>0.55 0.56 0.57 1</diffuse></material></visual>'
            )

    # 支路东接入过渡坡道（X in [112, 130], Y=60）
    xs_br = np.linspace(112.0, 130.0, 10)
    for i in range(len(xs_br) - 1):
        x0, x1 = float(xs_br[i]), float(xs_br[i + 1])
        z0_p = float(eval_road_elevation_z0(x0, 60.0))
        z1_p = float(eval_road_elevation_z0(x1, 60.0))
        xm = 0.5 * (x0 + x1)
        zm = 0.5 * (z0_p + z1_p)
        dx = x1 - x0
        dz = z1_p - z0_p
        seg_l = math.hypot(dx, dz) + 0.05
        pitch = -math.atan2(dz, dx)
        lines.append(
            f'      <collision name="br_c_{i}"><pose>{xm:.3f} 60.0 {zm - 0.08:.3f} 0 {pitch:.5f} 0</pose>'
            f'<geometry><box><size>{seg_l:.3f} 10.0 0.16</size></box></geometry></collision>'
        )
        lines.append(
            f'      <visual name="br_v_{i}"><pose>{xm:.3f} 60.0 {zm - 0.08:.3f} 0 {pitch:.5f} 0</pose>'
            f'<geometry><box><size>{seg_l:.3f} 10.0 0.16</size></box></geometry>'
            f'<material><ambient>0.22 0.24 0.28 1</ambient><diffuse>0.28 0.30 0.34 1</diffuse></material></visual>'
        )
    lines.append("    </link></model>")

    # 3. 从同一装配函数生成 14 栋建筑，避免碰撞、残核和受损立面的坐标分离。
    for building in zones["buildings"]:
        lines.append(damaged_building_sdf(building))

    # 4. 四类灾损规划分区地面半透明标示带（不带碰撞体，仅用于 A02 总图可视化定位）
    zone_rgb = {
        "Z1_WALL": (0.85, 0.28, 0.25),
        "Z2_SLAB": (0.94, 0.65, 0.20),
        "Z3_TRAFFIC": (0.25, 0.72, 0.88),
        "Z4_SEQUENCE": (0.62, 0.32, 0.78),
    }
    lines.append('    <model name="a02_zone_markers"><static>true</static><link name="markers_link">')
    for dz in zones["disaster_zones"]:
        bd = dz["bounds"]
        cx = 0.5 * (bd["x_min"] + bd["x_max"])
        cy = 0.5 * (bd["y_min"] + bd["y_max"])
        sx = bd["x_max"] - bd["x_min"]
        sy = bd["y_max"] - bd["y_min"]
        rr, gg, bb = zone_rgb[dz["id"]]
        lines.append(
            f'      <visual name="zone_{dz["id"]}"><pose>{cx:.2f} {cy:.2f} 0.035 0 0 0</pose>'
            f'<geometry><box><size>{sx:.2f} {sy:.2f} 0.015</size></box></geometry>'
            f'<material><ambient>{rr:.2f} {gg:.2f} {bb:.2f} 0.42</ambient>'
            f'<diffuse>{rr:.2f} {gg:.2f} {bb:.2f} 0.42</diffuse></material></visual>'
        )
    lines.append("    </link></model>")

    lines.extend(["  </world>", "</sdf>", ""])
    return "\n".join(lines)


# ==================== 第五部分：绘制高清街区总图 site_plan.png ====================
def render_site_plan_png(zones: Dict[str, Any], anchors: Dict[str, Any], out_png: Path) -> None:
    """绘制带完整图例、四区、等待区、恢复段、双机初位、L1–L5 路线与 P1/P2 冲突标注的高清总图。"""
    fig, ax = plt.subplots(figsize=(15, 11), dpi=160)
    ax.set_facecolor("#EEF1F4")

    # 1. 绘制道路底图与坡道等高填充
    for rid, r in ROADS.items():
        rect = patches.Rectangle(
            (r["x_min"], r["y_min"]),
            r["x_max"] - r["x_min"],
            r["y_max"] - r["y_min"],
            facecolor="#4A4F57",
            edgecolor="#2F343A",
            linewidth=0.8,
            zorder=1,
        )
        ax.add_patch(rect)

    # 标注东连接路平滑坡道高程区
    ramp_rect = patches.Rectangle(
        (130.0, 36.0), 12.0, 48.0,
        facecolor="#5C768D", edgecolor="#2A4D69", linewidth=1.2, hatch="///", alpha=0.55, zorder=2,
        label="Smooth Ramp (z0: 0 -> +1.6 m -> 0)"
    )
    ax.add_patch(ramp_rect)

    # 2. 绘制 14 栋建筑（注明编号与高度）
    for b in BUILDINGS:
        is_occluder = b["id"] == "BLDG_IE_N"
        rect = patches.Rectangle(
            (b["x_min"], b["y_min"]),
            b["x_max"] - b["x_min"],
            b["y_max"] - b["y_min"],
            facecolor="#8B5A5A" if is_occluder else "#B8BEC6",
            edgecolor="#4A1A1A" if is_occluder else "#5C646E",
            linewidth=2.0 if is_occluder else 1.0,
            zorder=3,
        )
        ax.add_patch(rect)
        cx = 0.5 * (b["x_min"] + b["x_max"])
        cy = 0.5 * (b["y_min"] + b["y_max"])
        ax.text(
            cx, cy, f"{b['id']}\nH={b['height']:.1f}m · {b['linked_zone'][:2]}",
            ha="center", va="center", fontsize=7.5,
            fontweight="bold" if is_occluder else "normal",
            color="white" if is_occluder else "#1F262E",
            zorder=4,
        )

    # 3. 绘制四类灾损区、等待区、恢复段与起终缓冲（采用高对比度白底徽章并错位防遮挡）
    zone_label_offsets = {
        "Z1_WALL": (57.0, 27.8),
        "Z2_SLAB": (24.0, 59.0),
        "Z3_TRAFFIC": (80.0, 50.0),
        "Z4_SEQUENCE": (56.0, 99.6),
    }
    for dz in zones["disaster_zones"]:
        bd = dz["bounds"]
        ax.add_patch(
            patches.Rectangle(
                (bd["x_min"], bd["y_min"]),
                bd["x_max"] - bd["x_min"],
                bd["y_max"] - bd["y_min"],
                facecolor=dz["color_hex"], edgecolor=dz["color_hex"],
                alpha=0.38, linewidth=2.0, zorder=4, label=f"{dz['id']} ({dz['plan_ref']})"
            )
        )
        lx, ly = zone_label_offsets[dz["id"]]
        ax.text(
            lx, ly, dz["id"], ha="center", va="center", fontsize=8.0, fontweight="bold",
            color="#111111", bbox=dict(boxstyle="round,pad=0.18", fc="white", ec=dz["color_hex"], alpha=0.92), zorder=11
        )
        if "secondary_bounds" in dz:
            sb = dz["secondary_bounds"]
            ax.add_patch(
                patches.Rectangle(
                    (sb["x_min"], sb["y_min"]),
                    sb["x_max"] - sb["x_min"],
                    sb["y_max"] - sb["y_min"],
                    facecolor=dz["color_hex"], edgecolor=dz["color_hex"],
                    alpha=0.28, linewidth=1.6, linestyle="--", zorder=4
                )
            )

    wait_label_offsets = {
        "WAIT_1": (37.0, 20.4),
        "WAIT_2": (24.0, 38.0),
        "WAIT_3": (80.0, 34.0),
        "WAIT_4": (129.0, 99.6),
    }
    for idx_w, wz in enumerate(zones["wait_zones"]):
        bd = wz["bounds"]
        ax.add_patch(
            patches.Rectangle(
                (bd["x_min"], bd["y_min"]),
                bd["x_max"] - bd["x_min"],
                bd["y_max"] - bd["y_min"],
                facecolor="#FFE066", edgecolor="#B58900", alpha=0.45, linewidth=1.2, zorder=4,
                label="Wait Zones (WAIT_1..4)" if idx_w == 0 else None,
            )
        )
        wx, wy = wait_label_offsets[wz["id"]]
        ax.text(
            wx, wy, wz["id"], ha="center", va="center", fontsize=6.8, fontweight="bold",
            color="#5C4300", bbox=dict(boxstyle="round,pad=0.14", fc="#FFFBE6", ec="#B58900", alpha=0.92), zorder=11
        )

    rec_label_offsets = {
        "REC_1": (79.0, 20.2),
        "REC_2": (24.0, 82.0),
        "REC_4": (80.0, 99.6),
    }
    for idx_r, rec in enumerate(zones["recovery_segments"]):
        bd = rec["bounds"]
        ax.add_patch(
            patches.Rectangle(
                (bd["x_min"], bd["y_min"]),
                bd["x_max"] - bd["x_min"],
                bd["y_max"] - bd["y_min"],
                facecolor="#2ECC71", edgecolor="#1E8449", alpha=0.42, linewidth=1.4, zorder=4,
                label="Recovery Segments (REC_1/2/4)" if idx_r == 0 else None,
            )
        )
        rx, ry = rec_label_offsets[rec["id"]]
        ax.text(
            rx, ry, rec["id"], ha="center", va="center", fontsize=7.0, fontweight="bold",
            color="#0B4F28", bbox=dict(boxstyle="round,pad=0.15", fc="#EAFAF1", ec="#1E8449", alpha=0.92), zorder=11
        )

    # 4. 绘制 L1–L5 开发路线与各路线终点标签
    route_styles = {
        "L1": ("#00E5FF", "-", 2.0, -2.0, (143.5, 20.5)),
        "L2": ("#FFEB3B", "--", 2.0, -1.0, (80.0, 92.5)),
        "L3": ("#FF9800", "-.", 2.2, 0.0, (141.5, 99.2)),
        "L4": ("#E91E63", ":", 2.4, 1.0, (18.5, 99.2)),
        "L5": ("#00FF7F", "-", 2.6, 2.0, (18.0, 31.8)),
    }
    for r in anchors["dev_routes"]:
        col, ls, lw, off, end_lbl = route_styles[r["family"]]
        xs = [p[0] + off * 0.35 for p in r["waypoints_xy"]]
        ys = [p[1] + off * 0.35 for p in r["waypoints_xy"]]
        ax.plot(xs, ys, color=col, linestyle=ls, linewidth=lw, zorder=6, label=f"{r['family']} ({r['length_3d_m']:.0f} m)")
        ax.scatter([xs[-1]], [ys[-1]], color=col, edgecolor="black", s=65, marker="s", zorder=8)
        ax.text(
            end_lbl[0], end_lbl[1], f"END {r['family']}", ha="center", va="center", fontsize=6.6,
            fontweight="bold", color="#111111", bbox=dict(boxstyle="round,pad=0.12", fc="white", ec=col, alpha=0.9), zorder=12
        )

    # 5. 标注双机初始位姿与双盲区冲突风险点 P1 / P2
    l_init = zones["dual_uav_initial_poses"]["low_uav_L"]
    h_init = zones["dual_uav_initial_poses"]["high_uav_H"]
    # 用同一初位字符串生成图例与地图气泡，避免证据口径分离。
    init_label = f'L(z={l_init["z"]:g}m) & H(z={h_init["z"]:g}m)'
    ax.scatter([l_init["x"]], [l_init["y"]], color="#00BFFF", edgecolor="black", s=160, marker="^", zorder=9, label=f"Start {init_label}")
    ax.annotate(f"START\n{init_label}", (l_init["x"], l_init["y"]), xytext=(6, 9), fontsize=8, fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.25", fc="#E8F8FF", ec="#0077AA"), arrowprops=dict(arrowstyle="->", color="#0077AA"), zorder=10)

    cp = zones["occlusion_conflict_pair"]
    p1, p2 = cp["risk_point_1"], cp["risk_point_2"]
    ax.scatter([p1["x"], p2["x"]], [p1["y"], p2["y"]], color="#FF1744", edgecolor="white", s=150, marker="*", zorder=10, label="Conflict Risk Pair (P1 & P2)")
    ax.plot([p1["x"], p2["x"]], [p1["y"], p2["y"]], color="#FF1744", linestyle="--", linewidth=1.8, zorder=9)
    ax.text(p1["x"], p1["y"] - 3.5, "P1 (Alley Blind-Spot)", ha="center", va="top", fontsize=8, fontweight="bold", color="#B71C1C",
            bbox=dict(boxstyle="round,pad=0.2", fc="#FFEBEE", ec="#D32F2F"), zorder=10)
    ax.text(p2["x"], p2["y"] + 3.0, "P2 (North Post-Corner)", ha="center", va="bottom", fontsize=8, fontweight="bold", color="#B71C1C",
            bbox=dict(boxstyle="round,pad=0.2", fc="#FFEBEE", ec="#D32F2F"), zorder=10)

    ax.set_xlim(0, SITE_WIDTH_X)
    ax.set_ylim(0, SITE_DEPTH_Y)
    ax.set_aspect("equal")
    ax.set_xlabel("East X (m) [ENU]", fontsize=11)
    ax.set_ylabel("North Y (m) [ENU]", fontsize=11)
    ax.set_title("Subject2 A02 Master Site Plan (160 m x 120 m): Roads, Ramp, 4 Zones, Recovery/Wait, L1-L5 & P1/P2 Occlusion", fontsize=12.5, fontweight="bold")
    ax.grid(True, linestyle=":", alpha=0.35)
    # 逐栋图例列出关联区、灾损等级和坍落方向。
    grade = {"轻损": "light", "中损": "moderate", "重损半塌": "heavy"}
    building_legend = "\n".join(
        f'{b["id"]:<10} {grade[b["damage_grade"]]:<9} {b["collapse_side"]:<5} {b["linked_zone"][:2]}'
        for b in zones["buildings"])
    ax.text(1.015, .48, "V1.3 / A02-R03\nBuilding   Damage    Face  Zone\n" + building_legend,
            transform=ax.transAxes, va="top", family="monospace", fontsize=8.2)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=8.5, framealpha=0.95)
    plt.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=160, bbox_inches="tight", pad_inches=.18)
    plt.close(fig)


# ==================== 第六部分：主入口与全套资产写出 ====================
def main() -> None:
    """生成并写出 A02 全部数据资产、世界文件、总图 PNG 与训练/测试划分清单 CSV。"""
    base_dir = PROJECT_ROOT / "world" / "base"
    routes_dir = PROJECT_ROOT / "routes"
    base_dir.mkdir(parents=True, exist_ok=True)
    routes_dir.mkdir(parents=True, exist_ok=True)
    REVIEW_DIR.mkdir(parents=True, exist_ok=True)

    # 1. 生成并保存灾前路面高程场 world/base/road_surface.npz 及元数据 .yaml
    x_vec = np.arange(0.0, SITE_WIDTH_X + 1e-9, GRID_RES)
    y_vec = np.arange(0.0, SITE_DEPTH_Y + 1e-9, GRID_RES)
    xg, yg = np.meshgrid(x_vec, y_vec, indexing="xy")
    z0_grid = eval_road_elevation_z0(xg, yg)
    road_mask = eval_road_mask(xg, yg)

    npz_path = base_dir / "road_surface.npz"
    np.savez_compressed(
        npz_path,
        x_vec=x_vec,
        y_vec=y_vec,
        z0_m=z0_grid.astype(np.float32),
        road_mask=road_mask.astype(np.uint8),
    )

    road_meta = {
        "schema_version": "1.0",
        "step": "A02",
        "actual_data_file": "world/base/road_surface.npz",
        "format": "NumPy compressed archive (.npz)",
        "coordinate_frame": "ENU",
        "unit": "m",
        "grid_resolution_m": GRID_RES,
        "grid_shape_yx": [int(z0_grid.shape[0]), int(z0_grid.shape[1])],
        "bounds": {"x_min": 0.0, "x_max": SITE_WIDTH_X, "y_min": 0.0, "y_max": SITE_DEPTH_Y},
        "arrays": {
            "x_vec": "float64[321], 东向坐标采样点 (0..160 m, 步长 0.5 m)",
            "y_vec": "float64[241], 北向坐标采样点 (0..120 m, 步长 0.5 m)",
            "z0_m": "float32[241, 321], 灾前原始路面高程 (m), 范围 [0.0, 1.6]",
            "road_mask": "uint8[241, 321], 机动车道掩码 (1=道路, 0=非道路)",
        },
        "elevation_stats": {
            "z0_min_m": float(np.min(z0_grid)),
            "z0_max_m": float(np.max(z0_grid)),
            "road_cells": int(np.sum(road_mask == 1)),
        },
        "ramp_analytic_definition": {
            "primary_road": "E_CONN (X in [130, 142], Y in [36, 84])",
            "branch_blend": "B_ALLEY (X in [112, 130], Y in [55, 65], C2 quintic Hermite blend)",
            "formula": "z0(x,y) = 1.6 * 0.5 * (1 - cos(2*pi*(y-36)/48)) * smoothstep5((x-112)/18)",
        },
    }
    (base_dir / "road_surface.yaml").write_text(
        yaml.safe_dump(road_meta, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )

    # 2. 写出 world/zones.yaml 与 routes/anchors.yaml
    zones = build_zones_dict()
    (PROJECT_ROOT / "world" / "zones.yaml").write_text(
        yaml.safe_dump(zones, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )
    anchors, manifest_rows = build_routes_dict()
    (routes_dir / "anchors.yaml").write_text(
        yaml.safe_dump(anchors, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )

    # 3. 写出 Ignition Gazebo 三维总图世界 world/a02_site_layout.sdf
    sdf_text = build_a02_sdf_world(zones)
    (PROJECT_ROOT / "world" / "a02_site_layout.sdf").write_text(sdf_text, encoding="utf-8")

    # 4. 写出高清总图 site_plan.png 与签名清单 split_manifest.csv
    render_site_plan_png(zones, anchors, REVIEW_DIR / "site_plan.png")
    csv_path = REVIEW_DIR / "split_manifest.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=[
                "route_id", "family", "split", "seed",
                "waypoint_count", "length_3d_m", "signature_sha256_16",
            ],
        )
        writer.writeheader()
        writer.writerows(manifest_rows)

    print(
        json.dumps(
            {
                "status": "A02_ASSETS_BUILT_OK",
                "road_surface_npz": str(npz_path),
                "z0_range_m": [float(np.min(z0_grid)), float(np.max(z0_grid))],
                "building_count": len(BUILDINGS),
                "dev_route_count": len(anchors["dev_routes"]),
                "l6_unseen_route_count": len(anchors["l6_unseen_generator"]["routes"]),
                "site_plan_png": str(REVIEW_DIR / "site_plan.png"),
                "split_manifest_csv": str(csv_path),
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
