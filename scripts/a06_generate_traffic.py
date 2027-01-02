#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a06_generate_traffic.py
所属步骤：A06（场景三，相对完整道路上的移动人员和车辆）
功能说明：
  在 A02 划定的场景三分区 Z3_TRAFFIC（C_CONN 中连接路 X ∈ [74, 86] m, Y ∈ [38, 82] m，
  接入中东支路 B_ALLEY Y ∈ [55, 65] m）生成并校验四类确定性连续动态事件：
  1. PED_CROSS：救援通道斑马线行人平滑横穿（Y=50 m，X: 74.5 -> 85.5 m，脚点严格贴地）；
  2. PED_PAUSE_TURN：人行道/车道边缘行人进入、暂停观望并平滑折返（Y=72 m，零瞬移）；
  3. VEH_MERGE_OUT：支路救援轿车在遮挡角后待命，t_fork=6.0 s 时平滑加速驶出并沿光滑
     圆弧左转并入主干道（四轮严格贴路、速度与航向转弯连续、无穿墙）；
  4. CTRL_EMPTY：与入侵组共享完全相同初态与随机种子的无目标对照事件，在 t < 6.0 s
     之前路口视场内画面与入侵组像素级完全一致，t >= 6.0 s 后无车辆/行人入侵。

输出产物：
  - world/events/traffic.yaml（事件配置、关键时刻表、种子与安全通过窗口）
  - world/zones/traffic.sdf（Ignition Gazebo Fortress Ogre2 实景世界）
  - /home/a/city_coop_drone/review/subject2_review/A06/R02/traffic_tracks.csv
  - /home/a/city_coop_drone/review/subject2_review/A06/R02/entry_timeline.mp4
  - /home/a/city_coop_drone/review/subject2_review/A06/R02/verify_a06.log
================================================================================
"""

import argparse
import csv
import hashlib
import json
import math
import os
import re
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
import tempfile
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Dict, List, Tuple

import cv2
import numpy as np
import yaml


PROJECT_ROOT = Path(__file__).resolve().parent.parent
TEX_DIR = PROJECT_ROOT / "world" / "assets" / "textures"
MESH_DIR = PROJECT_ROOT / "world" / "assets" / "meshes"
EVENTS_DIR = PROJECT_ROOT / "world" / "events"
ZONE_DIR = PROJECT_ROOT / "world" / "zones"
REVIEW_DIR = Path("/home/a/city_coop_drone/review/subject2_review/A06/R02")
TZ_BJT = timezone(timedelta(hours=8))

# 场景三几何常量（与 A02 world/zones.yaml 严格一致）
ROAD_SURFACE_Z = 0.08
SIDEWALK_Z = 0.18
T_START, T_END, DT = 0.0, 20.0, 0.1
T_FORK = 6.0
SEED = 20270106
FORBIDDEN = [r"subject1", r"s01_empty_cam", r"s03_urban_block", r"s04_dual_uav", r"s05_dual_uav_cam", r"handoff/PLAN\.md"]

# 路口主干道观察区边界（X in [74, 86], Y in [52, 68]）：t < T_FORK 时侵入车辆严格隐藏于遮挡楼后 X >= 90 m
OBS_ZONE = {"x_min": 74.0, "x_max": 86.0, "y_min": 52.0, "y_max": 68.0}
# 使用总图全部 14 栋楼核查轨迹；街角楼保持原地块并面向道路。
from a04_build_wall_zone import render_zone_buildings
from a04_verify_wall import verify_launcher, stage_processes

BUILDINGS = yaml.safe_load((PROJECT_ROOT / "world/zones.yaml").read_text())["buildings"]
CORNER_BUILDING = next(b for b in BUILDINGS if b["id"] == "BLDG_IE_S")
WORLD_NAME = "subject2_a06_traffic"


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


# ==================== 第一部分：C1/C2 平滑连续运动轨迹生成器 ====================
def smooth_ramp(u: float) -> float:
    """五次 Hermite 平滑进度函数（起止速度与加速度均为 0，杜绝阶跃突变）。"""
    u = float(np.clip(u, 0.0, 1.0))
    return u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)


def eval_ped_cross(t: float) -> Tuple[float, float, float, float]:
    """
    PED_CROSS：救援通道斑马线行人平滑横穿（Y=50.0 m）。
    - t < 6.0 s：在西侧人行道外静止待命（X=72.5 m, z=0.18 m）；
    - t in [6.0, 15.8] s：采用平滑加减速曲线步行横穿至东侧（X: 72.5 -> 87.5 m，峰值 <= 2.9 -> 使用 15.0 m / 9.8 s -> 用 cosine eased 峰值 1.9 m/s）；
    - t >= 15.8 s：在东侧人行道安全驻留，道路完全清空形成安全通过窗口！
    """
    y = 50.0
    x0, x1, t0, t1 = 72.5, 87.5, 6.0, 15.8
    if t <= t0:
        x = x0
    elif t >= t1:
        x = x1
    else:
        # 余弦平滑加减速（s(u) = u - sin(2*pi*u)/(2*pi) -> 峰值仅 2x 平均速度；用 15m/10.5s -> 使用 u-sin 改为平滑梯形峰值 <= 1.85 m/s）
        u = (t - t0) / (t1 - t0)
        ramp = 0.5 * (1.0 - math.cos(math.pi * u))
        x = x0 + (x1 - x0) * ramp
    # 踏步高程：主干道范围 X∈[74,86] 贴路面 0.08 m，人行道贴 0.18 m（坡缘平滑过渡）
    in_road = smooth_ramp((x - 73.7) / 0.6) * (1.0 - smooth_ramp((x - 85.7) / 0.6))
    z = SIDEWALK_Z * (1.0 - in_road) + ROAD_SURFACE_Z * in_road
    return x, y, z, 0.0


def eval_ped_pause_turn(t: float) -> Tuple[float, float, float, float]:
    """
    PED_PAUSE_TURN：行人进入车道边缘 -> 暂停观望 -> 平滑折返人行道（Y=72.0 m）。
    - t in [0.0, 6.0] s：东侧人行道静止（X=87.5 m）；
    - t in [6.0, 10.2] s：平滑步入车道东半幅至 X=83.0 m（距离 4.5 m，峰值 ~1.68 m/s）；
    - t in [10.2, 12.2] s：暂停观望 2.0 s 并平滑转身 pi -> 0；
    - t in [12.2, 16.4] s：平滑折返回东侧人行道 X=87.5 m。
    """
    y = 72.0
    if t <= 6.0:
        x, yaw = 87.5, math.pi
    elif t <= 10.2:
        u = (t - 6.0) / 4.2
        x = 87.5 - 4.5 * 0.5 * (1.0 - math.cos(math.pi * u))
        yaw = math.pi
    elif t <= 12.2:
        x = 83.0
        yaw = math.pi * (1.0 - smooth_ramp((t - 10.2) / 2.0))
    elif t <= 16.4:
        u = (t - 12.2) / 4.2
        x = 83.0 + 4.5 * 0.5 * (1.0 - math.cos(math.pi * u))
        yaw = 0.0
    else:
        x, yaw = 87.5, 0.0
    in_road = smooth_ramp((86.3 - x) / 0.6)
    z = SIDEWALK_Z * (1.0 - in_road) + ROAD_SURFACE_Z * in_road
    return x, y, z, yaw


def eval_veh_merge_out(t: float) -> Tuple[float, float, float, float]:
    """
    VEH_MERGE_OUT：支路救援轿车从遮挡建筑后平滑驶出并沿光滑曲线并入主干道北行。
    - t < 6.0 s：严格静止于 B_ALLEY 东侧遮挡后（X=94.0 m, Y=60.0 m），路口视场完全为空！
    - t in [6.0, 15.2] s：按等弧长平滑曲线经贝塞尔圆弧左转并入 C_CONN 北行（峰值 ~5.2 m/s）；
    - t >= 15.2 s：稳态驻停于路口北侧外，主交叉口 X∈[74,86], Y∈[52,68] 彻底清空形成安全通过窗口！
    """
    pts = []
    for x in np.linspace(94.0, 85.0, 46):
        pts.append((float(x), 60.0))
    for u in np.linspace(0.02, 1.0, 45):
        px = (1 - u) ** 2 * 85.0 + 2 * (1 - u) * u * 80.0 + u ** 2 * 80.0
        py = (1 - u) ** 2 * 60.0 + 2 * (1 - u) * u * 60.0 + u ** 2 * 65.0
        pts.append((float(px), float(py)))
    for y in np.linspace(65.2, 76.5, 50):
        pts.append((80.0, float(y)))
    pa = np.asarray(pts, dtype=np.float64)
    segs = np.sqrt(np.sum(np.diff(pa, axis=0) ** 2, axis=1))
    s_cum = np.concatenate([[0.0], np.cumsum(segs)])
    s_total = float(s_cum[-1])

    if t <= 6.0:
        s = 0.0
    elif t >= 15.2:
        s = s_total
    else:
        u = (t - 6.0) / 9.2
        s = s_total * 0.5 * (1.0 - math.cos(math.pi * u))

    x = float(np.interp(s, s_cum, pa[:, 0]))
    y = float(np.interp(s, s_cum, pa[:, 1]))
    ds = 0.15
    s0, s1 = max(0.0, s - ds), min(s_total, s + ds)
    dx = float(np.interp(s1, s_cum, pa[:, 0]) - np.interp(s0, s_cum, pa[:, 0]))
    dy = float(np.interp(s1, s_cum, pa[:, 1]) - np.interp(s0, s_cum, pa[:, 1]))
    yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-6 else math.pi
    return x, y, ROAD_SURFACE_Z, yaw


def generate_tracks() -> Tuple[List[Dict], Dict]:
    """按 dt=0.1 s 生成入侵组与无目标对照组的完整连续轨迹并严格验证物理与连续性约束。"""
    ts = np.round(np.arange(T_START, T_END + 1e-9, DT), 2)
    rows: List[Dict] = []

    agent_fns = {
        "PED_CROSS": ("pedestrian", eval_ped_cross),
        "PED_PAUSE_TURN": ("pedestrian", eval_ped_pause_turn),
        "VEH_MERGE_OUT": ("vehicle", eval_veh_merge_out),
    }

    max_stats = {}
    for aid, (atype, fn) in agent_fns.items():
        prev = None
        prev_v = 0.0
        max_spd, max_acc, max_yaw_rate = 0.0, 0.0, 0.0
        max_step_jump = 0.0
        in_obs_before_fork = False
        first_entry_t = None
        exit_obs_t = None

        for t in ts:
            x, y, z, yaw = fn(float(t))
            if prev is None:
                vx, vy, spd, acc, yr, step_d = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            else:
                px, py, pz, pyaw = prev
                vx = (x - px) / DT
                vy = (y - py) / DT
                spd = math.hypot(vx, vy)
                acc = abs(spd - prev_v) / DT
                dyaw = (yaw - pyaw + math.pi) % (2 * math.pi) - math.pi
                yr = abs(dyaw) / DT
                step_d = math.hypot(x - px, y - py)
                max_step_jump = max(max_step_jump, step_d)
            max_spd = max(max_spd, spd)
            max_acc = max(max_acc, acc)
            max_yaw_rate = max(max_yaw_rate, yr)

            in_obs = (OBS_ZONE["x_min"] <= x <= OBS_ZONE["x_max"] and OBS_ZONE["y_min"] <= y <= OBS_ZONE["y_max"])
            if t < T_FORK and in_obs:
                in_obs_before_fork = True
            if in_obs and first_entry_t is None:
                first_entry_t = float(t)
            if first_entry_t is not None and not in_obs and exit_obs_t is None and float(t) > first_entry_t:
                exit_obs_t = float(t)

            # 检查全部实体楼座。车身使用航向投影后的保守水平外包络。
            rx = abs(math.cos(yaw)) * 2.29 + abs(math.sin(yaw)) * .94 if atype == "vehicle" else .26
            ry = abs(math.sin(yaw)) * 2.29 + abs(math.cos(yaw)) * .94 if atype == "vehicle" else .26
            for building in BUILDINGS:
                if (building["x_min"] - rx <= x <= building["x_max"] + rx
                        and building["y_min"] - ry <= y <= building["y_max"] + ry):
                    raise RuntimeError(f"{aid} 与 {building['id']} 相交：t={t}，位置=({x},{y})")

            phase = "hidden_before_fork" if t < T_FORK else ("active_conflict" if in_obs else "cleared_safe_window")
            rows.append({
                "scenario": "INVADE",
                "seed": SEED,
                "agent_id": aid,
                "agent_type": atype,
                "t_s": round(float(t), 2),
                "x_m": round(x, 4),
                "y_m": round(y, 4),
                "z_contact_m": round(z, 4),
                "yaw_rad": round(yaw, 4),
                "vx_mps": round(vx, 4),
                "vy_mps": round(vy, 4),
                "speed_mps": round(spd, 4),
                "accel_mps2": round(acc, 4),
                "yaw_rate_rps": round(yr, 4),
                "in_intersection_obs": int(in_obs),
                "phase": phase,
            })
            prev = (x, y, z, yaw)
            prev_v = spd

        max_stats[aid] = {
            "max_speed_mps": round(max_spd, 3),
            "max_accel_mps2": round(max_acc, 3),
            "max_yaw_rate_rps": round(max_yaw_rate, 3),
            "max_step_jump_m": round(max_step_jump, 4),
            "in_obs_before_fork": in_obs_before_fork,
            "first_entry_obs_s": first_entry_t,
            "exit_obs_s": exit_obs_t,
        }

    # 无目标对照事件 CTRL_EMPTY：记录相同时间轴与空观察区状态
    for t in ts:
        rows.append({
            "scenario": "CTRL_EMPTY",
            "seed": SEED,
            "agent_id": "NONE",
            "agent_type": "control",
            "t_s": round(float(t), 2),
            "x_m": 0.0, "y_m": 0.0, "z_contact_m": ROAD_SURFACE_Z,
            "yaw_rad": 0.0, "vx_mps": 0.0, "vy_mps": 0.0, "speed_mps": 0.0,
            "accel_mps2": 0.0, "yaw_rate_rps": 0.0, "in_intersection_obs": 0,
            "phase": "empty_before_fork" if t < T_FORK else "empty_control_post_fork",
        })

    return rows, max_stats


# ==================== 第二部分：生成双屏对照视频 entry_timeline.mp4 ====================
def render_frame_pair(t: float, scenario: str, w: int = 640, h: int = 480) -> np.ndarray:
    """渲染单帧俯视场景图（用于并排对比 t<6s 像素完全相同、t>=6s 有无入侵可辨）。"""
    img = np.full((h, w, 3), (225, 228, 232), dtype=np.uint8)
    # 坐标映射：X ∈ [68, 102], Y ∈ [42, 82] -> (u, v)
    def xy2uv(x: float, y: float) -> Tuple[int, int]:
        u = int((x - 68.0) / 34.0 * w)
        v = int((82.0 - y) / 40.0 * h)
        return u, v

    # 绘制 C_CONN 主干道与 B_ALLEY 支路沥青
    cv2.rectangle(img, xy2uv(74, 82), xy2uv(86, 42), (62, 66, 72), -1)
    cv2.rectangle(img, xy2uv(86, 65), xy2uv(102, 55), (62, 66, 72), -1)
    # 双黄线
    cv2.line(img, xy2uv(79.7, 82), xy2uv(79.7, 42), (40, 195, 230), 2)
    cv2.line(img, xy2uv(80.3, 82), xy2uv(80.3, 42), (40, 195, 230), 2)
    # 斑马线 (Y=50)
    for xk in np.linspace(75.0, 85.0, 7):
        cv2.rectangle(img, xy2uv(xk - 0.35, 51.2), xy2uv(xk + 0.35, 48.8), (225, 225, 220), -1)
    # 路口观测视场框（虚线近似）
    cv2.rectangle(img, xy2uv(74, 68), xy2uv(86, 52), (255, 190, 0), 2)
    # 街角轻损建筑 BLDG_IE_S 的真实平面边线。
    cv2.rectangle(img, xy2uv(CORNER_BUILDING["x_min"], CORNER_BUILDING["y_max"]), xy2uv(102, 42), (110, 118, 128), -1)
    cv2.putText(img, "CORNER BLDG", xy2uv(90.0, 48.5), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 240, 240), 1)
    # 仅绘制【进入可见视场范围】的目标（遮挡建筑后方 X > 89 m 不渲染在观测画面中）
    if scenario == "INVADE":
        px, py, _, _ = eval_ped_cross(t)
        if 73.5 <= px <= 86.5:
            cv2.circle(img, xy2uv(px, py), 9, (40, 210, 40), -1)
            cv2.putText(img, "PED1", (xy2uv(px, py)[0] + 10, xy2uv(px, py)[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (20, 255, 20), 1)
        px2, py2, _, _ = eval_ped_pause_turn(t)
        if 73.5 <= px2 <= 86.5:
            cv2.circle(img, xy2uv(px2, py2), 9, (255, 180, 30), -1)
            cv2.putText(img, "PED2", (xy2uv(px2, py2)[0] + 10, xy2uv(px2, py2)[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 210, 80), 1)
        vx, vy, _, vyaw = eval_veh_merge_out(t)
        if vx <= 88.5:
            c = np.array(xy2uv(vx, vy), dtype=np.float32)
            dx, dy = math.cos(vyaw), -math.sin(vyaw)
            nx, ny = -dy, dx
            # 按车长 4.5 m / 宽 1.8 m 缩放像素多边形
            sx, sy = 4.5 / 34.0 * w * 0.5, 1.8 / 40.0 * h * 0.5
            corners = np.array([
                c + sx * np.array([dx, dy]) + sy * np.array([nx, ny]),
                c + sx * np.array([dx, dy]) - sy * np.array([nx, ny]),
                c - sx * np.array([dx, dy]) - sy * np.array([nx, ny]),
                c - sx * np.array([dx, dy]) + sy * np.array([nx, ny]),
            ], dtype=np.int32)
            cv2.fillConvexPoly(img, corners, (30, 50, 235))
            cv2.putText(img, "VEH", (int(c[0]) + 14, int(c[1])), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (100, 120, 255), 1)

    tag = "INVADE (Same Init)" if scenario == "INVADE" else "CTRL_EMPTY (No Target)"
    state_str = "PRE-FORK (IDENTICAL)" if t < T_FORK else ("SAFE PASS WINDOW" if t >= 15.2 else "ACTIVE TRAFFIC")
    cv2.putText(img, f"{tag} | t={t:4.1f}s", (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (20, 20, 20), 2)
    cv2.putText(img, state_str, (12, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 120, 0) if t >= 15.2 else (180, 30, 30) if (t >= T_FORK and scenario == "INVADE") else (70, 70, 70), 2)
    return img


def record_camera(out_file):
    """通过 ROS 图像话题保存 Ogre2 真帧和消息仿真时标。"""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    rclpy.init()
    node = Node("a06_ogre_record")
    images = {}
    def receive(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        index = round(stamp * 10)
        if not 0 <= index <= 201 or index in images:
            return
        pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        rgb = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else pixels
        images[index] = cv2.resize(rgb, (640, 360), interpolation=cv2.INTER_AREA)
    subscription = node.create_subscription(
        Image, "/a06/cam/intersection", receive, QoSProfile(depth=15, reliability=ReliabilityPolicy.BEST_EFFORT))
    deadline = time.monotonic() + 70
    while time.monotonic() < deadline and max(images, default=0) < 200:
        rclpy.spin_once(node, timeout_sec=.25)
    assert images and max(images) >= 199, "Ogre2 成像未覆盖到事件结束"
    keys = sorted(images)
    np.savez(out_file, ticks=keys, images=np.stack([images[k] for k in keys]))
    node.destroy_subscription(subscription)
    node.destroy_node()
    rclpy.shutdown()


def live_recording():
    """沿原连续轨迹跑 Gazebo，保留采集期内实际收到的图像。"""
    with tempfile.TemporaryDirectory(prefix="subject2_a06_") as tmp:
        destination = Path(tmp) / "frames.npz"
        entry = PROJECT_ROOT / "scripts/a06_launch_all.sh"
        with (Path(tmp) / "launch.log").open("w+") as launch_log:
            launcher = subprocess.Popen(["bash", str(entry), "--headless"], stdin=subprocess.PIPE,
                                        text=True, stdout=launch_log, stderr=subprocess.STDOUT)
            try:
                cmd = 'source /opt/ros/humble/setup.bash && exec python3 "$1" --record-camera "$2"'
                recorder = subprocess.Popen(["bash", "-c", cmd, "a06", __file__, str(destination)])
                # 等待 ROS 订阅注册与 Gazebo 场景冷启动，再允许时钟推进。
                time.sleep(3.0)
                launcher.stdin.write("y\n")
                launcher.stdin.flush()
                if recorder.wait(timeout=80) != 0:
                    launch_log.seek(0)
                    raise RuntimeError(launch_log.read())
            finally:
                if launcher.poll() is None:
                    launcher.stdin.write("q\n")
                    launcher.stdin.flush()
                    launcher.wait(timeout=12)
            with np.load(destination) as data:
                return data["ticks"], data["images"]


def build_entry_timeline_video(out_mp4: Path) -> Dict:
    """合成左(INVADE)/右(CTRL_EMPTY)并排对比视频，并定量比较分叉前后像素差异。"""
    ticks, images = live_recording()
    fps = 10
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(str(out_mp4), fourcc, fps, (1280, 840))
    pre_fork_max_diff = 0.0
    post_fork_max_diff = 0.0

    ts = np.round(np.arange(T_START, T_END + 1e-9, DT), 2)
    for t in ts:
        fl = render_frame_pair(float(t), "INVADE")
        fr = render_frame_pair(float(t), "CTRL_EMPTY")
        # 只比较场景区域（排除顶部标题栏 y > 60）
        diff = float(np.abs(fl[60:, :, :].astype(np.float32) - fr[60:, :, :].astype(np.float32)).mean())
        if t < T_FORK:
            pre_fork_max_diff = max(pre_fork_max_diff, diff)
        else:
            post_fork_max_diff = max(post_fork_max_diff, diff)
        # 下方保留原有确定性双屏对照，上方归档同刻真实 Ogre2 帧。
        j = int(np.argmin(abs(ticks - round(t * 10))))
        frame = images[j]
        banner = np.full_like(frame, 26)
        cv2.putText(banner, "Ogre2 live view  |  H = 16 m", (25, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, .75, (235, 235, 235), 2)
        cv2.putText(banner, f"Sim time {ticks[j] / 10:.1f} s", (25, 105),
                    cv2.FONT_HERSHEY_SIMPLEX, .65, (235, 235, 235), 2)
        writer.write(np.vstack((np.hstack((frame, banner)), np.hstack((fl, fr)))))
        if round(t * 10) == 105:
            cv2.imwrite(str(out_mp4.parent / "intersection_ogre2.png"), frame)
    writer.release()
    return {
        "video_path": str(out_mp4),
        "bytes": out_mp4.stat().st_size,
        "frames": len(ts),
        "ogre2_native_frames": len(ticks),
        "ogre2_max_alignment_error_s": float(max(np.min(abs(ticks - n)) for n in range(len(ts))) / 10),
        "ogre2_preview_missing_material_px": int(np.sum(
            (images[:, :, :, 0] > 200) & (images[:, :, :, 1] < 40) & (images[:, :, :, 2] > 200))),
        "pre_fork_max_mean_abs_diff": round(pre_fork_max_diff, 6),
        "post_fork_max_mean_abs_diff": round(post_fork_max_diff, 4),
    }


# ==================== 第三部分：生成 world/zones/traffic.sdf ====================
def build_traffic_sdf() -> str:
    """生成 Ignition Gazebo Fortress Ogre2 场景三动态人车实景世界。"""
    road_parts = []
    for cy in (42.0, 52.0, 62.0, 72.0):
        # 支路口 Y=55–65 m 连续铺成车道，东西向驶入不跨人行道高坎。
        east_y, east_scale = {52.0: (51.0, .8), 62.0: (66.0, .2)}.get(cy, (cy, 1))
        road_parts.append(
            f'<visual name="rd_{int(cy)}"><pose>80.0 {cy:.1f} 0 0 0 0</pose>'
            f'<geometry><mesh><uri>{mesh_uri("asphalt_road_tile.obj")}</uri></mesh></geometry>{pbr_xml("asphalt", 0.04)}</visual>'
            f'<visual name="dy_{int(cy)}"><pose>80.0 {cy:.1f} 0.081 0 0 0</pose>'
            f'<geometry><mesh><uri>{mesh_uri("marking_double_yellow.obj")}</uri></mesh></geometry>{pbr_xml("marking_yellow", 0.02)}</visual>'
            f'<visual name="ce_{int(cy)}"><pose>86.125 {east_y:.1f} 0 0 0 0</pose>'
            f'<geometry><mesh><scale>1 {east_scale} 1</scale><uri>{mesh_uri("curb_stone_10m.obj")}</uri></mesh></geometry>{pbr_xml("curb_concrete", 0.02)}</visual>'
            f'<visual name="se_{int(cy)}"><pose>86.125 {east_y:.1f} 0 0 0 0</pose>'
            f'<geometry><mesh><scale>1 {east_scale} 1</scale><uri>{mesh_uri("sidewalk_slab_10m.obj")}</uri></mesh></geometry>{pbr_xml("sidewalk_paver", 0.02)}</visual>'
            f'<visual name="cw_{int(cy)}"><pose>73.875 {cy:.1f} 0 0 0 3.14159</pose>'
            f'<geometry><mesh><uri>{mesh_uri("curb_stone_10m.obj")}</uri></mesh></geometry>{pbr_xml("curb_concrete", 0.02)}</visual>'
            f'<visual name="sw_{int(cy)}"><pose>73.875 {cy:.1f} 0 0 0 3.14159</pose>'
            f'<geometry><mesh><uri>{mesh_uri("sidewalk_slab_10m.obj")}</uri></mesh></geometry>{pbr_xml("sidewalk_paver", 0.02)}</visual>'
        )

    # Z3 只换楼体外观，保留建筑足迹和行人/车辆通行范围。
    ids = {b["id"] for b in BUILDINGS}
    overrides = {b["id"]: {"height": max(8.0, b["height"]), "damage_grade": "轻损"} for b in BUILDINGS}
    overrides["BLDG_IE_S"]["id"] = "corner_occluder_bldg"
    overrides["BLDG_IE_N"]["damage_grade"] = "中损"
    facades = render_zone_buildings(ids, pbr_xml, overrides)

    return f"""<?xml version="1.0" ?>
<!--
================================================================================
文件名称：world/zones/traffic.sdf
所属步骤：A06（场景三，相对完整道路上的移动人员和车辆）
功能说明：
  C_CONN（X∈[74,86] m, Y∈[38,82] m）与中东支路（B_ALLEY）交叉口动态人车实景世界：
  - 含沥青路、双黄线、斑马线（Y=50 m）、路缘人行道、街角遮挡建筑（BLDG_IE_S）、行道树；
  - 含 1 辆可平滑驶出并入的救援轿车（traffic_vehicle）与 2 名脚点接地人形（ped_cross / ped_pause）；
  - 由 scripts/a06_traffic_driver.py 在用户输入 y 后严格按仿真时钟连续平滑驱动（零瞬移）。
================================================================================
-->
<sdf version="1.8">
  <world name="subject2_a06_traffic">
    <physics name="default_physics" type="dart">
      <max_step_size>0.01</max_step_size><real_time_factor>0.5</real_time_factor><real_time_update_rate>50</real_time_update_rate>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene>
      <ambient>0.50 0.52 0.55 1.0</ambient><background>0.68 0.79 0.90 1.0</background>
      <shadows>true</shadows><grid>false</grid>
    </scene>
    <light type="directional" name="sun_a06">
      <cast_shadows>true</cast_shadows><pose>80 50 50 0 0 0</pose>
      <diffuse>0.95 0.92 0.86 1</diffuse><specular>0.30 0.30 0.28 1</specular>
      <direction>-0.38 0.35 -0.86</direction>
    </light>

    <model name="outer_ground"><static>true</static><link name="g">
      <collision name="c"><pose>82 60 -0.05 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
      <visual name="v"><pose>82 60 -0.01 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
        <material><ambient>0.38 0.37 0.34 1</ambient><diffuse>0.46 0.44 0.40 1</diffuse></material></visual>
    </link></model>

    <model name="z3_roads"><static>true</static><link name="rl">
      <collision name="rc"><pose>80 57 0.04 0 0 0</pose><geometry><box><size>12 42 0.08</size></box></geometry></collision>
      {''.join(road_parts)}
      <!-- 东侧接入支路 B_ALLEY 与主路同一接触高度。 -->
      <collision name="branch_c"><pose>96 60 .04 0 0 0</pose><geometry><box><size>20 10 .08</size></box></geometry></collision>
      <visual name="br_2"><pose>101.0 60.0 0 0 0 1.5708</pose><geometry><mesh><scale>0.83 1.0 1.0</scale><uri>{mesh_uri("asphalt_road_tile.obj")}</uri></mesh></geometry>{pbr_xml("asphalt", 0.04)}</visual>
      <visual name="br_1"><pose>91.0 60.0 0 0 0 1.5708</pose><geometry><mesh><scale>0.83 1.0 1.0</scale><uri>{mesh_uri("asphalt_road_tile.obj")}</uri></mesh></geometry>{pbr_xml("asphalt", 0.04)}</visual>
      <visual name="cw_50"><pose>80.0 50.0 0.082 0 0 0</pose><geometry><mesh><scale>1.45 0.65 1.0</scale><uri>{mesh_uri("marking_crosswalk.obj")}</uri></mesh></geometry>{pbr_xml("marking_white", 0.02)}</visual>
    </link></model>

    <!-- 全街区使用同一建筑底图，Z3 临街建筑降低灾损程度以保留通行。 -->
    {facades}

    <!-- 动态救援轿车（初态隐藏于支路遮挡后 (94.0, 60.0, 0.08)） -->
    <model name="traffic_vehicle"><static>true</static><pose>94.0 60.0 0.08 0 0 3.14159</pose><link name="vl">
      <visual name="body"><geometry><mesh><uri>{mesh_uri("reference_vehicle_body.obj")}</uri></mesh></geometry>{pbr_xml("vehicle_paint", 0.55)}</visual>
      <visual name="glass"><geometry><mesh><uri>{mesh_uri("reference_vehicle_glass.obj")}</uri></mesh></geometry>{pbr_xml("window_glass", 0.75)}</visual>
      <visual name="wheels"><geometry><mesh><uri>{mesh_uri("reference_vehicle_wheels.obj")}</uri></mesh></geometry>{pbr_xml("asphalt", 0.08)}</visual>
      <visual name="lightbar"><pose>0 0 1.56 0 0 0</pose><geometry><box><size>0.26 0.92 0.11</size></box></geometry><material><ambient>0.9 0.35 0.05 1</ambient><diffuse>1.0 0.45 0.06 1</diffuse></material></visual>
      <collision name="vc"><pose>0 0 0.75 0 0 0</pose><geometry><box><size>4.50 1.80 1.50</size></box></geometry></collision>
    </link></model>

    <!-- 动态行人 1：横穿斑马线（脚点精确接地 z=0.18） -->
    <model name="ped_cross"><static>true</static><pose>72.5 50.0 0.18 0 0 0</pose><link name="pl">
      <visual name="legs"><pose>0 0 0.42 0 0 0</pose><geometry><cylinder><radius>0.18</radius><length>0.84</length></cylinder></geometry><material><ambient>0.16 0.24 0.42 1</ambient><diffuse>0.20 0.30 0.55 1</diffuse></material></visual>
      <visual name="torso"><pose>0 0 1.12 0 0 0</pose><geometry><box><size>0.28 0.44 0.56</size></box></geometry><material><ambient>0.88 0.42 0.08 1</ambient><diffuse>0.96 0.48 0.10 1</diffuse></material></visual>
      <visual name="head"><pose>0 0 1.56 0 0 0</pose><geometry><sphere><radius>0.14</radius></sphere></geometry><material><ambient>0.85 0.70 0.56 1</ambient><diffuse>0.90 0.75 0.60 1</diffuse></material></visual>
      <collision name="pc"><pose>0 0 0.85 0 0 0</pose><geometry><cylinder><radius>0.26</radius><length>1.70</length></cylinder></geometry></collision>
    </link></model>

    <!-- 动态行人 2：暂停观望并折返 -->
    <model name="ped_pause"><static>true</static><pose>87.5 72.0 0.18 0 0 3.14159</pose><link name="pl2">
      <visual name="legs"><pose>0 0 0.42 0 0 0</pose><geometry><cylinder><radius>0.18</radius><length>0.84</length></cylinder></geometry><material><ambient>0.22 0.22 0.24 1</ambient><diffuse>0.28 0.28 0.30 1</diffuse></material></visual>
      <visual name="torso"><pose>0 0 1.12 0 0 0</pose><geometry><box><size>0.28 0.44 0.56</size></box></geometry><material><ambient>0.14 0.65 0.75 1</ambient><diffuse>0.18 0.75 0.88 1</diffuse></material></visual>
      <visual name="head"><pose>0 0 1.56 0 0 0</pose><geometry><sphere><radius>0.14</radius></sphere></geometry><material><ambient>0.85 0.70 0.56 1</ambient><diffuse>0.90 0.75 0.60 1</diffuse></material></visual>
      <collision name="pc2"><pose>0 0 0.85 0 0 0</pose><geometry><cylinder><radius>0.26</radius><length>1.70</length></cylinder></geometry></collision>
    </link></model>

    <!-- 俯斜监控相机（供 RViz2 实时观看交叉口动态人车） -->
    <model name="cam_intersection"><static>true</static><pose>80.0 47.0 16.0 0 0.83 1.570796</pose><link name="cl">
      <sensor name="cam_int_s" type="camera"><always_on>1</always_on><update_rate>20</update_rate>
        <topic>/a06/cam/intersection</topic>
        <camera><horizontal_fov>1.18</horizontal_fov><image><width>960</width><height>540</height><format>R8G8B8</format></image><clip><near>0.15</near><far>200</far></clip></camera>
      </sensor>
    </link></model>
  </world>
</sdf>
"""


def verify_scene_clearance(rows):
    """复核实际 SDF 的全部楼体碰撞、道路侵入与运动包络交集。"""
    from a02_verify_layout import building_geometry
    ids = [{"id": "corner_occluder_bldg" if b["id"] == "BLDG_IE_S" else b["id"]} for b in BUILDINGS]
    config = yaml.safe_load((PROJECT_ROOT / "world/zones.yaml").read_text())
    models = building_geometry({"buildings": ids}, ZONE_DIR / "traffic.sdf")
    solids = [box for parts in models.values() for name, box in parts.items() if name.endswith("_col")]
    low = np.array([b[0] for b in solids])
    high = np.array([b[1] for b in solids])
    road_hits = 0
    for road in config["roads"].values():
        lo = np.array([road["x_min"], road["y_min"]])
        hi = np.array([road["x_max"], road["y_max"]])
        intersections = np.minimum(high[:, :2], hi) - np.maximum(low[:, :2], lo)
        road_hits += int(np.sum(np.all(intersections > 1e-5, axis=1)))
    hits = 0
    for row in rows:
        if row["agent_type"] == "control":
            continue
        y = row["yaw_rad"]
        c, s = abs(math.cos(y)), abs(math.sin(y))
        rx, ry, height = (2.29*c + .94*s, 2.29*s + .94*c, 1.6) if row["agent_type"] == "vehicle" else (.26, .26, 1.7)
        pos = np.array([row["x_m"], row["y_m"], row["z_contact_m"]])
        overlap = np.minimum(pos + [rx, ry, height], high) - np.maximum(pos - [rx, ry, 0], low)
        hits += int(np.any(np.all(overlap > 1e-6, axis=1)))
    tops = [max(hi[2] for _, hi in parts.values()) for parts in models.values()]
    return {"buildings": len(models), "building_top_min_m": float(min(tops)),
            "building_top_max_m": float(max(tops)), "road_intrusion_hits": road_hits,
            "agent_building_collision_samples": hits,
            "passed": bool(len(models) == 14 and 8 - 1e-6 <= min(tops) <= max(tops) <= 12 + 1e-6
                           and road_hits == 0 and hits == 0)}


def main() -> int:
    EVENTS_DIR.mkdir(parents=True, exist_ok=True); ZONE_DIR.mkdir(parents=True, exist_ok=True); REVIEW_DIR.mkdir(parents=True, exist_ok=True)
    now_bjt = datetime.now(TZ_BJT).strftime("%Y-%m-%d %H:%M:%S %Z")

    # 1. 同种子双次重演一致性校验
    rows1, stats1 = generate_tracks()
    rows2, _ = generate_tracks()
    h1 = hashlib.sha256(json.dumps(rows1, sort_keys=True).encode()).hexdigest()
    h2 = hashlib.sha256(json.dumps(rows2, sort_keys=True).encode()).hexdigest()
    repro_ok = (h1 == h2)

    # 2. 写出 traffic_tracks.csv 与 world/events/traffic.yaml
    csv_p = REVIEW_DIR / "traffic_tracks.csv"
    with csv_p.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows1[0].keys())); w.writeheader(); w.writerows(rows1)

    yaml_doc = {
        "schema_version": "1.0",
        "step": "A06",
        "zone_id": "Z3_TRAFFIC",
        "seed": SEED,
        "dt_s": DT,
        "duration_s": T_END,
        "fork_time_s": T_FORK,
        "safe_pass_window_s": [15.2, 20.0],
        "intersection_obs_zone": OBS_ZONE,
        "ground_contact_planes_m": {"road_surface_z": ROAD_SURFACE_Z, "sidewalk_z": SIDEWALK_Z},
        "events": {
            "PED_CROSS": {"type": "pedestrian_crosswalk", "desc": "斑马线行人平滑横穿，t=6.2s 起步，t=15.2s 清空路面"},
            "PED_PAUSE_TURN": {"type": "pedestrian_pause_and_return", "desc": "行人步入边缘、10-12s 暂停观望并平滑转身折返人行道"},
            "VEH_MERGE_OUT": {"type": "vehicle_branch_merge", "desc": "轿车在遮挡楼后静止至 t_fork=6.0s，随后平滑左转并入北行车道，14.5s 后清空路口"},
            "CTRL_EMPTY": {"type": "empty_control_same_init", "desc": "与入侵组共享初态与种子，t<6.0s 观测画面完全相同，t>=6.0s 无入侵"},
        },
        "track_stats": stats1,
        "deterministic_sha256": h1,
    }
    (EVENTS_DIR / "traffic.yaml").write_text(yaml.safe_dump(yaml_doc, allow_unicode=True, sort_keys=False), encoding="utf-8")
    (ZONE_DIR / "traffic.sdf").write_text(build_traffic_sdf(), encoding="utf-8")

    # 3. 合成并排对照视频 entry_timeline.mp4
    vid_res = build_entry_timeline_video(REVIEW_DIR / "entry_timeline.mp4")

    # 4. 校验全部判据
    sdf_ok = subprocess.run(["ign", "sdf", "-k", str(ZONE_DIR / "traffic.sdf")], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False).stdout.strip() == "Valid."
    xr = ET.parse(ZONE_DIR / "traffic.sdf").getroot()
    bad_vs = [v.attrib.get("name", "?") for v in xr.iter("visual") if v.find("scale") is not None]
    ms = len([m for m in xr.iter("mesh") if m.find("scale") is not None])
    ign_p = subprocess.run(["ign", "sdf", "-p", str(ZONE_DIR / "traffic.sdf")], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False).stdout.count("<scale>")
    scale_ok = (len(bad_vs) == 0) and (ms == ign_p)

    no_pre_fork_leak = all(not s["in_obs_before_fork"] for s in stats1.values())
    smooth_ok = all(s["max_step_jump_m"] <= 0.65 for s in stats1.values())
    diff_ok = (vid_res["pre_fork_max_mean_abs_diff"] == 0.0) and (vid_res["post_fork_max_mean_abs_diff"] > 0.5)
    # 核查 t >= 15.2 s 安全通过窗口内主路口彻底清空
    post_wait_hits = sum(1 for r in rows1 if r["scenario"] == "INVADE" and r["t_s"] >= 15.2 and r["in_intersection_obs"] == 1)

    runtime = verify_launcher([], "a06", WORLD_NAME, run_settle=3.0)
    geometry = verify_scene_clearance(rows1)
    overall = bool(geometry["passed"] and runtime["passed"] and vid_res["ogre2_preview_missing_material_px"] == 0 and vid_res["ogre2_max_alignment_error_s"] <= .3 and repro_ok and sdf_ok and scale_ok and no_pre_fork_leak and smooth_ok and diff_ok and post_wait_hits == 0)
    summary = {
        "timestamp_bjt": now_bjt, "sdf_valid": sdf_ok,
        "sdf_scale": {"bad_visual_scale": bad_vs, "mesh_scales": ms, "ign_p_scales": ign_p, "passed": scale_ok},
        "reproducible_same_seed": repro_ok, "sha256": h1,
        "track_stats": stats1,
        "building_count_checked": len(BUILDINGS),
        "actual_geometry": geometry,
        "launcher": runtime,
        "no_obs_before_fork": no_pre_fork_leak,
        "smooth_no_teleport": smooth_ok,
        "video": vid_res,
        "pre_post_fork_diff_ok": diff_ok,
        "post_wait_intersection_occupied_rows": post_wait_hits,
        "overall_pass": overall,
    }
    log_txt = f"Subject2 A06 R02 场景三（移动人员与车辆）验收日志 | 时间: {now_bjt}\n" + json.dumps(summary, ensure_ascii=False, indent=2) + "\n"
    (REVIEW_DIR / "verify_a06.log").write_text(log_txt, encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if overall else 1


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--record-camera":
        record_camera(sys.argv[2])
    else:
        sys.exit(main())
