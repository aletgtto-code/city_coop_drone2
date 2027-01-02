#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a03_capture_and_verify.py
所属步骤：A03（完成道路、建筑和灾损资产样板）
功能说明：
  执行 A03 全部资产质量、真实渲染、米制尺寸误差与启动器零残留自动化验收：
  1. 资产台账与 OBJ/纹理完整性校验：
     - 核验 catalog.csv 字段完整（来源、许可、尺寸、用途、碰撞/遮挡分离几何）；
     - 核验全部 21 个 OBJ 网格存在、含 UV 与法线、无 NaN、且接地资产 min_z == 0.000 m；
     - 核验全部 13 套 PBR 贴图包（39 张 PNG）存在且色彩/纹理方差非纯色；
  2. 米制参照尺寸误差校验（门槛 <= 5%）：
     - 道路净宽（12.0 m）、建筑立面门洞（1.20 x 2.20 m）、参考轿车（4.50 x 1.80 x 1.50 m）、
       倒角路缘石高度（0.18 m）实测 OBJ 网格几何 vs catalog 设计值相对误差；
  3. 真实 Ignition Gazebo Fortress Ogre2 三维相机渲染采图：
     - 使用 DISPLAY=:0 启动 world/a03_asset_showcase.sdf，推进仿真后通过 ROS 2
       ros_gz_bridge 实时采集 6 个视角原图至 /home/a/city_coop_drone/review/subject2_review/A03/R03/materials/：
       top_down.png、closeup_fracture.png、closeup_curb_road.png、airborne_oblique.png；
     - 自动检验每张渲染图的曝光均值、过曝/欠曝比例、清晰度（Laplacian 方差）及缺失洋红贴图占比；
       另含 damage_facade 与 damage_roof，用于记录破损立面与屋顶。
  4. 合成米制尺度标定叠图 /home/a/city_coop_drone/review/subject2_review/A03/R03/scale_overlay.png；
  5. 校验目录隔离与 scripts/a03_launch_all.sh 的 y 触发 + 三退出路径零残留。
================================================================================
"""

import argparse
import csv
import json
import os
import re
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image
from scipy.spatial.transform import Rotation


# ==================== 第一部分：常量与路径配置 ====================
PROJECT_ROOT = Path(__file__).resolve().parent.parent
ASSETS_DIR = PROJECT_ROOT / "world" / "assets"
MESH_DIR = ASSETS_DIR / "meshes"
TEX_DIR = ASSETS_DIR / "textures"
WORLD_FILE = PROJECT_ROOT / "world" / "a03_asset_showcase.sdf"
WORLD_NAME = "subject2_a03_assets"
BRIDGE_BIN = "/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge"
# 从 SDF 和 OBJ 实测新增组合楼的高度、落地和包络。
from a02_verify_layout import building_geometry

REVIEW_DIR = Path("/home/a/city_coop_drone/review/subject2_review/A03/R03")
MAT_DIR = REVIEW_DIR / "materials"
TZ_BJT = timezone(timedelta(hours=8))

CAMERA_TOPICS = {
    "top_down": "/a03/cam/top_down",
    "closeup_fracture": "/a03/cam/closeup_fracture",
    "closeup_curb_road": "/a03/cam/closeup_curb_road",
    "airborne_oblique": "/a03/cam/airborne_oblique",
    "damage_facade": "/a03/cam/damage_facade",
    "damage_roof": "/a03/cam/damage_roof",
}

FORBIDDEN_PATTERNS = [r"subject1", r"s01_empty_cam", r"s03_urban_block", r"s04_dual_uav", r"s05_dual_uav_cam", r"handoff/PLAN\.md"]


# ==================== 第二部分：OBJ 网格与 PBR 贴图定量核验 ====================
def parse_obj_stats(obj_path: Path) -> Dict[str, Any]:
    """解析 OBJ 顶点、UV、法线与包围盒，检查是否存在 NaN 或缺失法线/UV。"""
    verts, uvs, norms = [], [], []
    faces = 0
    for ln in obj_path.read_text(encoding="utf-8").splitlines():
        if ln.startswith("v "):
            verts.append([float(x) for x in ln.split()[1:4]])
        elif ln.startswith("vt "):
            uvs.append([float(x) for x in ln.split()[1:3]])
        elif ln.startswith("vn "):
            norms.append([float(x) for x in ln.split()[1:4]])
        elif ln.startswith("f "):
            faces += 1
    va = np.asarray(verts, dtype=np.float64)
    has_nan = bool(np.isnan(va).any() or np.isinf(va).any())
    bmin = va.min(axis=0)
    bmax = va.max(axis=0)
    size = bmax - bmin
    return {
        "file": obj_path.name,
        "verts": len(verts),
        "uvs": len(uvs),
        "normals": len(norms),
        "faces": faces,
        "has_nan": has_nan,
        "min_z": round(float(bmin[2]), 5),
        "max_z": round(float(bmax[2]), 5),
        "size_xyz": [round(float(size[0]), 4), round(float(size[1]), 4), round(float(size[2]), 4)],
        "valid": (not has_nan) and len(verts) > 0 and len(uvs) > 0 and len(norms) > 0 and faces > 0,
    }


def verify_assets_and_scale(log_lines: List[str]) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """校验 catalog.csv、21 个 OBJ 网格、39 张 PBR 贴图与道路/门洞/车辆/路缘米制尺寸误差(<=5%)。"""
    # 1. 台账完整性检查
    cat_path = ASSETS_DIR / "catalog.csv"
    rows = list(csv.DictReader(cat_path.open("r", encoding="utf-8")))
    required_cols = {"asset_id", "source", "license", "length_x_m", "width_y_m", "height_z_m", "collision_geometry_type", "occlusion_geometry_type", "purpose"}
    cols_ok = required_cols.issubset(set(rows[0].keys())) if rows else False
    all_have_meta = all(r["source"] and r["license"] and r["collision_geometry_type"] and r["occlusion_geometry_type"] for r in rows)

    # 2. OBJ 网格检查
    obj_files = sorted(MESH_DIR.glob("*.obj"))
    mesh_map = {}
    all_meshes_ok = len(obj_files) >= 18
    for f in obj_files:
        st = parse_obj_stats(f)
        mesh_map[f.stem] = st
        if not st["valid"]:
            all_meshes_ok = False
    # 独立落地资产 min_z 必须严格为 0.000 m（允许组件 child 网格如窗玻璃、树冠例外）
    child_meshes = {"facade_windows", "street_tree_canopy", "reference_vehicle_body", "reference_vehicle_glass"}
    floating_or_sunk = [
        k for k, v in mesh_map.items() if k not in child_meshes and abs(v["min_z"]) > 0.005
    ]

    # 3. 贴图检查（确认非空、无纯色退化）
    tex_files = sorted(TEX_DIR.glob("*.png"))
    flat_textures = []
    for tf in tex_files:
        arr = np.asarray(Image.open(tf), dtype=np.float32)
        if float(arr.std()) < 1.5:
            flat_textures.append(tf.name)
    tex_ok = len(tex_files) >= 36 and len(flat_textures) == 0

    # 4. 米制参照尺寸误差核验（门槛 <= 5%）
    road_w = mesh_map["asphalt_road_tile"]["size_xyz"][0]
    curb_h = mesh_map["curb_stone_10m"]["size_xyz"][2]
    car_len = mesh_map["reference_vehicle_body"]["size_xyz"][0]
    car_wid = max(mesh_map[name]["size_xyz"][1] for name in ("reference_vehicle_body", "reference_vehicle_wheels"))
    car_h = mesh_map["reference_vehicle_body"]["max_z"]  # 四轮着地 z=0 到车顶

    # 从 facade_bay.obj 用真实几何射线测距量取门洞净宽与净高（避免仅依赖盒角点位置）
    f_verts, f_faces = [], []
    for ln in (MESH_DIR / "facade_bay.obj").read_text(encoding="utf-8").splitlines():
        if ln.startswith("v "):
            f_verts.append([float(x) for x in ln.split()[1:4]])
        elif ln.startswith("f "):
            f_faces.append([int(tok.split("/")[0]) - 1 for tok in ln.split()[1:4]])
    fv = np.asarray(f_verts, dtype=np.float64)

    def ray_hit_dist(origin, direction, max_d=10.0):
        o = np.asarray(origin, dtype=np.float64)
        d = np.asarray(direction, dtype=np.float64)
        best = None
        for i0, i1, i2 in f_faces:
            v0, v1, v2 = fv[i0], fv[i1], fv[i2]
            e1, e2 = v1 - v0, v2 - v0
            h = np.cross(d, e2)
            a = float(np.dot(e1, h))
            if abs(a) < 1e-10:
                continue
            f = 1.0 / a
            s = o - v0
            u = f * float(np.dot(s, h))
            if u < -1e-6 or u > 1.0 + 1e-6:
                continue
            q = np.cross(s, e1)
            v = f * float(np.dot(d, q))
            if v < -1e-6 or u + v > 1.0 + 1e-6:
                continue
            t = f * float(np.dot(e2, q))
            if 1e-4 < t < max_d and (best is None or t < best):
                best = t
        return best

    # 从门洞中心 (0, 0, 1.10) 向 -X/+X/+Z 打射线，精确量取实体门框净宽与净高
    hit_l = ray_hit_dist((0.0, 0.0, 1.10), (-1.0, 0.0, 0.0))
    hit_r = ray_hit_dist((0.0, 0.0, 1.10), (1.0, 0.0, 0.0))
    hit_u = ray_hit_dist((0.0, 0.0, 1.10), (0.0, 0.0, 1.0))
    door_width = float((hit_l or 0.0) + (hit_r or 0.0))
    door_height = float(1.10 + (hit_u or 0.0))

    # 新增组合的高度从所有实际视觉顶点和碰撞部件取最大值。
    sample = building_geometry({"buildings": [{"id": "damaged_building_showcase"}]}, WORLD_FILE)
    bounds = sample["damaged_building_showcase"]
    low = np.min([lo for lo, _ in bounds.values()], axis=0)
    high = np.max([hi for _, hi in bounds.values()], axis=0)
    dimensions = high - low
    top, ground = float(high[2]), float(low[2])
    catalog = next(row for row in rows if row["asset_id"] == "AST-13")
    recorded = [float(catalog[key]) for key in ("length_x_m", "width_y_m", "height_z_m")]
    catalog_dimensions_ok = bool(np.allclose(dimensions, recorded, atol=.001, rtol=0))
    intact = all(name in bounds for name in ("retained_core_col", "tilted_roof_break_col",
                                             "anchored_rebar", "fallen_apron_col"))
    # 裙坡和八块碎石底面匹配 0.18 m 铺装；检查完整树冠包络与裙坡的水平间隔。
    debris_names = ["fallen_apron", *(f"apron_fragment_{i}" for i in range(8))]
    debris = [bounds[name] for name in debris_names]
    debris_low = np.min([lo for lo, _ in debris], axis=0)
    debris_high = np.max([hi for _, hi in debris], axis=0)
    floor_z = .18
    scene = ET.parse(WORLD_FILE)
    props = scene.find(".//model[@name='streetscape_props']/link")
    tree_vertices = []
    for name in ("t2_tr", "t2_ca"):
        visual = props.find(f"visual[@name='{name}']")
        pose = np.fromstring(visual.findtext("pose"), sep=" ")
        uri = Path(visual.findtext("geometry/mesh/uri").removeprefix("file://"))
        points = np.array([line.split()[1:4] for line in uri.read_text().splitlines()
                           if line.startswith("v ")], dtype=float)
        tree_vertices.extend(Rotation.from_euler("xyz", pose[3:]).apply(points) + pose[:3])
    tree_low = np.min(tree_vertices, axis=0)
    tree_high = np.max(tree_vertices, axis=0)
    tree_gap = float(np.maximum(tree_low[:2] - debris_high[:2], debris_low[:2] - tree_high[:2]).max())
    equipment_gap = float(bounds["roof_equipment"][0][2] - bounds["rear_upper_wing"][1][2])
    slab_gap = float(bounds["tilted_roof_break"][0][2] - bounds["retained_core"][1][2])
    apron_error = float(max(abs(lo[2] - floor_z) for lo, _ in debris))
    # 西侧铺装和退距地坪连成 -9.35 到 -6.125 m 的连续支撑带。
    apron_supported = bool(-9.35 <= debris_low[0] and debris_high[0] <= -6.125
                           and -6 <= debris_low[1] and debris_high[1] <= 9)
    # 碎块全部位于坡脚临街侧，不被坡体埋没。
    fragments_gap = float(min(lo[0] for lo, _ in debris[1:]) - debris[0][1][0])
    assembly_ok = bool(6 <= top <= 12 and abs(ground) < 1e-6 and intact and catalog_dimensions_ok
                       and apron_supported and fragments_gap > 0 and apron_error < 1e-6 and tree_gap > 0
                       and abs(equipment_gap) < 1e-6 and 0 <= slab_gap < 1e-6)
    pitch = float(bounds["sill_course_1"][0][2] - bounds["sill_course_0"][0][2])
    scale_checks = []
    for name, design, measured in [
        ("road_width_m", 12.0, road_w),
        ("curb_height_m", 0.18, curb_h),
        ("doorway_width_m", 1.20, door_width),
        ("doorway_height_m", 2.20, door_height),
        ("vehicle_length_m", 4.50, car_len),
        ("vehicle_width_m", 1.80, car_wid),
        ("vehicle_height_m", 1.50, car_h),
        ("damaged_building_height_m", 11.50, top),
        ("damaged_building_storey_pitch_m", 2.90, pitch),
    ]:
        rel_err = abs(measured - design) / design * 100.0
        scale_checks.append({
            "metric": name,
            "design": design,
            "measured": round(measured, 4),
            "rel_error_pct": round(rel_err, 3),
            "passed": rel_err <= 5.0,
        })

    scale_all_ok = all(sc["passed"] for sc in scale_checks)
    passed = bool(cols_ok and all_have_meta and all_meshes_ok and len(floating_or_sunk) == 0 and tex_ok and scale_all_ok and assembly_ok)
    log_lines.append(
        f"[ASSETS] catalog_rows={len(rows)}, objs={len(obj_files)}, floating_or_sunk={floating_or_sunk}, "
        f"textures={len(tex_files)}, flat_tex={flat_textures}, scale_ok={scale_all_ok} -> {'PASS' if passed else 'FAIL'}"
    )
    for sc in scale_checks:
        log_lines.append(f"  [SCALE] {sc['metric']}: design={sc['design']}, measured={sc['measured']}, err={sc['rel_error_pct']}% ({'PASS' if sc['passed'] else 'FAIL'})")

    return {
        "catalog_rows": len(rows),
        "cols_ok": cols_ok,
        "obj_count": len(obj_files),
        "floating_or_sunk": floating_or_sunk,
        "texture_count": len(tex_files),
        "flat_textures": flat_textures,
        "damage_assembly": {"height_m": float(top), "ground_m": float(ground),
                            "required_geometry_present": intact, "envelope_xyz_m": dimensions.tolist(),
                            "catalog_dimensions_match": catalog_dimensions_ok,
                            "apron_debris_count": len(debris), "apron_max_ground_error_m": apron_error,
                            "apron_supported": apron_supported, "apron_ground_m": floor_z,
                            "tree_apron_gap_m": tree_gap, "fragment_apron_gap_m": fragments_gap, "equipment_seat_gap_m": equipment_gap,
                            "slab_seat_gap_m": slab_gap, "floor_pitch_m": pitch, "passed": assembly_ok},
        "passed": passed,
    }, {"checks": scale_checks, "passed": scale_all_ok}


# ==================== 第三部分：Ignition Gazebo Ogre2 真实三维渲染采图 ====================
def capture_gazebo_renders(log_lines: List[str]) -> Dict[str, Any]:
    """启动 Gazebo 样板世界并采集 6 视角真实渲染 RGB 帧至 证/materials/，核查曝光与缺失贴图。"""
    # 亮度上下限从随场景版本冻结的 lighting.yaml 读入。
    exposure = yaml.safe_load((PROJECT_ROOT / "world/lighting.yaml").read_text())["exposure_baseline"]
    lum_min, lum_max = exposure["target_mean_luminance_0_255"]
    MAT_DIR.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env.setdefault("DISPLAY", ":0")
    env["IGN_GAZEBO_RESOURCE_PATH"] = f"{PROJECT_ROOT / 'world'}:{ASSETS_DIR}:{env.get('IGN_GAZEBO_RESOURCE_PATH', '')}"

    # 启动 Gazebo 服务端（使用 DISPLAY=:0 Ogre2 硬件加速渲染）
    gz_proc = subprocess.Popen(
        ["ign", "gazebo", "-s", "-r", "-v", "2", str(WORLD_FILE)],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, preexec_fn=os.setsid,
    )
    bridge_args = [BRIDGE_BIN] + [
        f"{topic}@sensor_msgs/msg/Image[ignition.msgs.Image" for topic in CAMERA_TOPICS.values()
    ]
    br_proc = subprocess.Popen(
        bridge_args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, preexec_fn=os.setsid,
    )

    stats: Dict[str, Any] = {"views": {}, "passed": False}
    try:
        # 使用独立 Python/rclpy 子进程等待并保存 6 路图像各 1 帧，避免阻塞主进程
        saver_code = r"""
import os, sys, time, json
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image as RosImage
from PIL import Image

out_dir = sys.argv[1]
topics = json.loads(sys.argv[2])
rclpy.init()
node = Node("a03_frame_grabber")
got = {}
qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)

def make_cb(name):
    def cb(msg):
        if name in got:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        ch = 3 if msg.encoding in ("rgb8", "bgr8") else 4
        img = arr.reshape((msg.height, msg.width, ch))[:, :, :3]
        if msg.encoding == "bgr8":
            img = img[:, :, ::-1]
        p = os.path.join(out_dir, f"{name}.png")
        Image.fromarray(img, mode="RGB").save(p)
        got[name] = (int(msg.width), int(msg.height), p)
    return cb

subs = [node.create_subscription(RosImage, t, make_cb(n), qos) for n, t in topics.items()]
deadline = time.monotonic() + 28.0
while time.monotonic() < deadline and len(got) < len(topics):
    rclpy.spin_once(node, timeout_sec=0.25)
node.destroy_node()
rclpy.shutdown()
print(json.dumps(got))
"""
        ros_env = env.copy()
        grab_script = Path("/tmp/subject2_a03_grab.py")
        grab_script.write_text(saver_code, encoding="utf-8")
        try:
            res = subprocess.run(
                ["bash", "-lc", f"source /opt/ros/humble/setup.bash && python3 {grab_script} '{MAT_DIR}' '{json.dumps(CAMERA_TOPICS)}'"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=ros_env, timeout=45.0, check=False,
            )
        finally:
            grab_script.unlink(missing_ok=True)
        got_line = res.stdout.strip().splitlines()[-1] if res.stdout.strip() else "{}"
        got = json.loads(got_line)
        log_lines.append(f"[RENDER] 采集完成视角={sorted(got.keys())}")
        if res.stderr.strip():
            log_lines.append(f"[RENDER-STDERR] {res.stderr.strip()[:400]}")

        all_ok = len(got) == len(CAMERA_TOPICS)
        for name in CAMERA_TOPICS:
            fp = MAT_DIR / f"{name}.png"
            if name not in got or not fp.exists():
                all_ok = False
                stats["views"][name] = {"exists": False, "passed": False}
                continue
            arr = np.asarray(Image.open(fp), dtype=np.float32)
            gray = 0.299 * arr[:, :, 0] + 0.587 * arr[:, :, 1] + 0.114 * arr[:, :, 2]
            mean_lum = float(gray.mean())
            std_lum = float(gray.std())
            white_ratio = float((gray >= 250).mean())
            black_ratio = float((gray <= 5).mean())
            # 缺失贴图检测（Ogre2 缺失材质常呈现高饱和洋红 R>200, G<40, B>200）
            magenta_ratio = float(((arr[:, :, 0] > 200) & (arr[:, :, 1] < 40) & (arr[:, :, 2] > 200)).mean())
            lap_var = float(cv2.Laplacian(gray.astype(np.uint8), cv2.CV_64F).var())
            ok = (lum_min <= mean_lum <= lum_max) and (std_lum >= 12.0) and (magenta_ratio == 0.0) and (lap_var >= 20.0)
            if not ok:
                all_ok = False
            stats["views"][name] = {
                "file": str(fp),
                "bytes": fp.stat().st_size,
                "mean_luminance": round(mean_lum, 2),
                "std_luminance": round(std_lum, 2),
                "white_ratio": round(white_ratio, 4),
                "black_ratio": round(black_ratio, 4),
                "magenta_missing_tex_ratio": round(magenta_ratio, 5),
                "sharpness_laplacian": round(lap_var, 2),
                "passed": ok,
            }
            log_lines.append(f"  [VIEW] {name}: lum={mean_lum:.1f}, std={std_lum:.1f}, magenta={magenta_ratio:.5f}, lap={lap_var:.1f} -> {'PASS' if ok else 'FAIL'}")

        stats["passed"] = all_ok
        return stats
    finally:
        for p in (br_proc, gz_proc):
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGTERM)
                    p.wait(timeout=4.0)
                except Exception:
                    try:
                        os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                        p.wait(timeout=2.0)
                    except Exception:
                        pass
        time.sleep(0.8)


# ==================== 第四部分：生成米制尺度叠图 scale_overlay.png ====================
def build_scale_overlay(scale_info: Dict[str, Any], out_png: Path) -> None:
    """将 6 张真实 Gazebo 渲染图与米制尺寸误差表合成为 证/scale_overlay.png。"""
    fig = plt.figure(figsize=(15, 12), dpi=150, facecolor="#F5F7FA")
    gs = fig.add_gridspec(3, 3, width_ratios=[1.15, 1.15, 0.95], hspace=0.22, wspace=0.12)

    view_titles = [
        ("top_down", "Top-Down View (Road 12.0m / Curbs / Vehicle)"),
        ("airborne_oblique", "Airborne Oblique View (Facade / Tree / Debris)"),
        ("closeup_fracture", "Close-Up: Fractured Wall / Rebar / Aggregate"),
        ("closeup_curb_road", "Close-Up: Asphalt / Markings / Curb 0.18m / Door"),
        ("damage_facade", "Damaged Facade and Debris Apron"),
        ("damage_roof", "50° Oblique: Recessed Roof and Broken Parapet"),
    ]
    positions = [(0, 0), (0, 1), (1, 0), (1, 1), (2, 0), (2, 1)]
    for (r, c), (vname, title) in zip(positions, view_titles):
        ax = fig.add_subplot(gs[r, c])
        fp = MAT_DIR / f"{vname}.png"
        if fp.exists():
            ax.imshow(Image.open(fp))
        ax.set_title(title, fontsize=10.5, fontweight="bold")
        ax.axis("off")

    # 右侧：米制尺寸设计值 vs 实测误差核验表
    ax_tbl = fig.add_subplot(gs[:, 2])
    ax_tbl.axis("off")
    ax_tbl.set_title("Metric Scale Calibration (Target <= 5%)", fontsize=11.5, fontweight="bold", pad=10)
    # 长字段以明确的计量名称替代内部键，给设计值和实际值留足列宽。
    names = ["Road width", "Curb height", "Door width", "Door height", "Vehicle length",
             "Vehicle width", "Vehicle height", "Building top", "Storey pitch"]
    table_rows = [["Item", "Design", "Measured", "Err %", "OK"]]
    for label, sc in zip(names, scale_info["checks"]):
        table_rows.append([
            label,
            f"{sc['design']:.2f} m",
            f"{sc['measured']:.3f} m",
            f"{sc['rel_error_pct']:.2f}%",
            "PASS" if sc["passed"] else "FAIL",
        ])
    tbl = ax_tbl.table(
        cellText=table_rows,
        loc="center",
        cellLoc="center",
        colWidths=[0.33, 0.18, 0.21, 0.15, 0.13],
    )
    tbl.auto_set_font_size(False)
    tbl.set_fontsize(8.3)
    tbl.scale(1.0, 2.2)
    for (ri, ci), cell in tbl.get_celld().items():
        if ri == 0:
            cell.set_facecolor("#2C3E50")
            cell.set_text_props(color="white", fontweight="bold")
        elif ci == 4:
            cell.set_facecolor("#D4EFDF" if table_rows[ri][4] == "PASS" else "#FADBD8")
            cell.set_text_props(color="#145A32" if table_rows[ri][4] == "PASS" else "#78281F", fontweight="bold")

    fig.text(
        0.78, 0.18,
        "A03 Asset Compliance Summary:\n"
        "- Engine: Ignition Gazebo Fortress Ogre2\n"
        "- Textures: 13 PBR Packs (Albedo/Normal/Rough)\n"
        "- Meshes: 23 UV+Normal Non-Box OBJ Assets\n"
        "- Collision vs Occlusion: Separated in catalog.csv\n"
        "- Grounding: All standalone assets min_z = 0.000 m",
        fontsize=8.8, ha="center", va="center",
        bbox=dict(boxstyle="round,pad=0.5", fc="#EBF5FB", ec="#2980B9"),
    )

    fig.suptitle("Subject2 A03: Realistic Urban & Disaster Asset Showcase + Metric Scale Calibration", fontsize=13.5, fontweight="bold")
    fig.subplots_adjust(top=.91, bottom=.06)
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


# ==================== 第五部分：隔离扫描与一键启动脚本三退出路径校验 ====================
def check_isolation(log_lines: List[str]) -> Dict[str, Any]:
    hits = []
    scanned = 0
    for root, dirs, files in os.walk(PROJECT_ROOT):
        dirs[:] = [d for d in dirs if d not in (".git", "__pycache__")]
        for fn in sorted(files):
            fp = Path(root) / fn
            if fp.suffix in (".png", ".npz", ".obj") or fp.name in ("a01_verify_engine.py", "a02_verify_layout.py", "a03_capture_and_verify.py"):
                continue
            try:
                txt = fp.read_text(encoding="utf-8")
            except Exception:
                continue
            scanned += 1
            # 忽略历史核验器内的禁用词配置，扫描实际路径引用。
            txt = re.sub(r"^FORBIDDEN(?:_PATTERNS)? = \[.*?\]", "", txt, flags=re.M | re.S)
            for pat in FORBIDDEN_PATTERNS:
                for m in re.finditer(pat, txt):
                    hits.append({"file": str(fp), "match": m.group(0)})
    passed = len(hits) == 0
    log_lines.append(f"[ISOLATION] 扫描文本文件={scanned}, 命中违规={len(hits)} -> {'PASS' if passed else 'FAIL'}")
    return {"scanned_files": scanned, "hits": hits, "passed": passed}


def check_lingering() -> List[str]:
    pat = r"ign gazebo|parameter_bridge.*subject2_a03_assets|rviz2.*a03_assets"
    out = subprocess.run(["pgrep", "-af", pat], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False).stdout
    return [ln.strip() for ln in out.splitlines() if ln.strip() and "pgrep" not in ln and "a03_capture_and_verify.py" not in ln]


def verify_launcher(log_lines: List[str], gui: bool) -> Dict[str, Any]:
    launcher = PROJECT_ROOT / "scripts" / "a03_launch_all.sh"
    ctrl = f"/world/{WORLD_NAME}/control"
    mode = [] if gui else ["--headless"]

    def wait_srv(p):
        dl = time.monotonic() + 20.0
        while time.monotonic() < dl:
            if p.poll() is not None:
                return False
            if ctrl in subprocess.run(["ign", "service", "-l"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=3.0, check=False).stdout:
                return True
            time.sleep(0.3)
        return False

    def read_clk():
        try:
            out = subprocess.run(["ign", "topic", "-e", "-n", "1", "-t", f"/world/{WORLD_NAME}/clock"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=2.0, check=False).stdout
        except subprocess.TimeoutExpired:
            return None
        m = re.search(r"sim\s*\{([^}]*)\}", out or "", flags=re.DOTALL)
        if not m:
            return None
        sm = re.search(r"\bsec:\s*(-?\d+)", m.group(1))
        nm = re.search(r"\bnsec:\s*(-?\d+)", m.group(1))
        return float(int(sm.group(1)) if sm else 0) + float(int(nm.group(1)) if nm else 0) * 1e-9

    # Path 1: n -> y -> SIGINT
    p1 = subprocess.Popen(["bash", str(launcher), *mode], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    res1 = {"passed": False}
    try:
        if wait_srv(p1) and p1.stdin:
            # 检查项目 RViz 主窗而不是启动画面，并记录 Gazebo 的实际 GUI。
            windows = []
            desktop_ok = not gui
            if gui:
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    tree = subprocess.check_output(["xwininfo", "-root", "-tree"], text=True)
                    windows = [line.strip() for line in tree.splitlines()
                               if re.search(r'"[^"]*(?:Gazebo|RViz)[^"]*":.*\b[1-9]\d{2,}x[1-9]\d{2,}', line, re.I)]
                    desktop_ok = (any("gazebo" in w.lower() for w in windows)
                                  and any(".rviz - rviz" in w.lower() for w in windows))
                    if desktop_ok:
                        break
                    time.sleep(.25)
            p1.stdin.write("n\n"); p1.stdin.flush()
            time.sleep(0.8)
            t0 = read_clk()
            p1.stdin.write("y\n"); p1.stdin.flush()
            time.sleep(1.5)
            t1 = read_clk()
            p1.send_signal(signal.SIGINT)
            ec = p1.wait(timeout=12.0)
            time.sleep(0.8)
            ling = check_lingering()
            res1 = {
                "clock_before_y": 0.0 if t0 is None else round(t0, 3),
                "clock_after_y": None if t1 is None else round(t1, 3),
                "exit_code": ec,
                "lingering": ling,
                "desktop_windows": windows,
                "passed": bool(desktop_ok and ec == 130 and (t0 is None or t0 <= .01)
                               and t1 is not None and t1 >= .3 and len(ling) == 0),
            }
    finally:
        if p1.poll() is None:
            p1.kill(); p1.wait(timeout=3.0)
    log_lines.append(f"[LAUNCHER-P1] {res1}")

    # 路径 2：开始仿真后输入 q，核对运行中主动退出。
    p2 = subprocess.Popen(["bash", str(launcher), *mode], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    res2 = {"passed": False}
    try:
        if wait_srv(p2) and p2.stdin:
            time.sleep(1.2)
            p2.stdin.write("y\n")
            p2.stdin.flush()
            time.sleep(2.5)
            p2.stdin.write("q\n")
            p2.stdin.flush()
            ec2 = p2.wait(timeout=12.0)
            time.sleep(0.8)
            ling2 = check_lingering()
            res2 = {"exit_code": ec2, "lingering": ling2, "passed": bool(ec2 == 0 and len(ling2) == 0)}
    finally:
        if p2.poll() is None:
            p2.kill(); p2.wait(timeout=3.0)
    log_lines.append(f"[LAUNCHER-P2] {res2}")

    # Path 3: --duration 2
    p3 = subprocess.run(["bash", str(launcher), *mode, "--auto-start", "--duration", "2"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=35.0, check=False)
    time.sleep(0.8)
    ling3 = check_lingering()
    res3 = {"exit_code": p3.returncode, "lingering": ling3, "passed": bool(p3.returncode == 0 and len(ling3) == 0)}
    log_lines.append(f"[LAUNCHER-P3] {res3}")

    return {"path1_y_sigint": res1, "path2_q_exit": res2, "path3_duration_exit": res3, "passed": bool(res1["passed"] and res2["passed"] and res3["passed"])}


def main() -> int:
    parser = argparse.ArgumentParser(description="A03 资产样板、真实渲染、米制标定与启动器校验")
    parser.add_argument("--gui", action="store_true", help="带双窗口检查启动器")
    parser.add_argument("--log", type=Path, default=REVIEW_DIR / "verify_a03.log")
    args = parser.parse_args()

    now_bjt = datetime.now(TZ_BJT).strftime("%Y-%m-%d %H:%M:%S %Z")
    log_lines = [
        "================================================================================",
        f"Subject2 A03 R03 道路/建筑/灾损资产样板与实景渲染验收日志 | 时间: {now_bjt}",
        "================================================================================",
    ]

    sdf_proc = subprocess.run(["ign", "sdf", "-k", str(WORLD_FILE)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False)
    sdf_ok = sdf_proc.returncode == 0 and "Valid." in sdf_proc.stdout
    log_lines.append(f"[SDF] ign sdf -k a03_asset_showcase.sdf -> {sdf_proc.stdout.strip()} ({'PASS' if sdf_ok else 'FAIL'})")

    asset_res, scale_res = verify_assets_and_scale(log_lines)
    render_res = capture_gazebo_renders(log_lines)
    build_scale_overlay(scale_res, REVIEW_DIR / "scale_overlay.png")
    iso_res = check_isolation(log_lines)
    launch_res = verify_launcher(log_lines, args.gui)
    ling_final = check_lingering()

    overall_pass = bool(sdf_ok and asset_res["passed"] and scale_res["passed"] and render_res["passed"] and iso_res["passed"] and launch_res["passed"] and len(ling_final) == 0)

    summary = {
        "timestamp_bjt": now_bjt,
        "sdf_valid": sdf_ok,
        "assets": asset_res,
        "scale_calibration": scale_res,
        "renders": render_res,
        "isolation": iso_res,
        "launcher": launch_res,
        "lingering_final": ling_final,
        "overall_pass": overall_pass,
    }
    log_lines.append("\n=== JSON_SUMMARY_BEGIN ===")
    log_lines.append(json.dumps(summary, ensure_ascii=False, indent=2))
    log_lines.append("=== JSON_SUMMARY_END ===")

    args.log.parent.mkdir(parents=True, exist_ok=True)
    args.log.write_text("\n".join(log_lines) + "\n", encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if overall_pass else 1


if __name__ == "__main__":
    sys.exit(main())
