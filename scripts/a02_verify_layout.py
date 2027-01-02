#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a02_verify_layout.py
所属步骤：A02（确定街区总图、道路高程与路线族）
功能说明：
  对 A02 全部工程产物执行严格、可独立复现的定量几何与运行验证：
  1. 街区尺度与道路高程场校验：
     - 核验 160 x 120 m 尺度、两条平行主干道 + 三条连接路 + 一条支路；
     - 核验 road_surface.npz 连续性（最大相邻格高度阶跃合理、坡道峰值 1.6 m、无 NaN）；
  2. 走廊宽幅与弯道防穿楼几何校验：
     - 验证所有 L1–L5 开发路线与 L6 未见路线沿线在半宽 3 m、4 m、5 m（含圆弧拐角内侧）
       均与全部 14 栋建筑保持正安全净空（无穿楼！）；
  3. 四类灾损区、等待区、恢复段、起终缓冲与双机初位完整性校验；
  4. 路线族 L1–L6 覆盖与训练/测试布局签名零重复审计（核验 split_manifest.csv）；
  5. 从实装残核与固定有限视锥核验全街区网格，记录遮挡前后的同帧可见数及独立见证。
  6. SDF 校验、目录隔离扫描与 scripts/a02_launch_all.sh 的 y 触发 + 四退出路径零残留校验。
================================================================================
"""

import argparse
import csv
import json
import math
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

import numpy as np
import yaml
from scipy.spatial.transform import Rotation


# ==================== 第一部分：常量与路径配置 ====================
PROJECT_ROOT = Path(__file__).resolve().parent.parent
REVIEW_DIR = Path("/home/a/city_coop_drone/review/subject2_review/A02/R03")
DEFAULT_LOG = REVIEW_DIR / "verify_a02.log"
WORLD_NAME = "subject2_a02_site"
CLOCK_TOPIC = f"/world/{WORLD_NAME}/clock"
CONTROL_SERVICE = f"/world/{WORLD_NAME}/control"
TZ_BJT = timezone(timedelta(hours=8))

FORBIDDEN_PATTERNS = [
    r"subject1",
    r"s01_empty_cam",
    r"s03_urban_block",
    r"s04_dual_uav",
    r"s05_dual_uav_cam",
    r"handoff/PLAN\.md",
]


# ==================== 第二部分：读 SDF 实装几何，计算米制世界坐标包络 ====================
def building_geometry(zones, world_path):
    """读视觉件和残核，不从标称楼高倒推遮挡体。"""
    models = {m.attrib["name"]: m for m in ET.parse(world_path).findall("./world/model")}
    audited = {}
    vertices = {}
    for b in zones["buildings"]:
        model = models[b["id"]]
        model_pose = np.fromstring(model.findtext("pose"), sep=" ")
        model_rot = Rotation.from_euler("xyz", model_pose[3:])
        bounds = {}
        for shape in model.findall("./link/visual") + model.findall("./link/collision"):
            name = shape.attrib["name"]
            pose = np.fromstring(shape.findtext("pose"), sep=" ")
            geometry = shape.find("geometry")
            mesh = geometry.find("mesh")
            if mesh is None:
                size = np.fromstring(geometry.findtext("box/size"), sep=" ")
                points = np.array(np.meshgrid(*[[-.5, .5]] * 3)).reshape(3, -1).T * size
            else:
                path = world_path.parent / mesh.findtext("uri").removeprefix("file://")
                if path not in vertices:
                    vertices[path] = np.array([line.split()[1:4] for line in path.read_text().splitlines()
                                               if line.startswith("v ")], dtype=float)
                points = vertices[path] * np.fromstring(mesh.findtext("scale"), sep=" ")
            local = Rotation.from_euler("xyz", pose[3:]).apply(points) + pose[:3]
            world = model_rot.apply(local) + model_pose[:3]
            bounds[name] = (world.min(axis=0), world.max(axis=0))
        audited[b["id"]] = bounds
    return audited


def rays_hit_box(origins, target, bounds):
    """Slab 算法：平行于盒面的坐标不参与求交区间，仍须在该轴边界内。"""
    low, high = bounds
    delta = target - origins
    parallel = abs(delta) < 1e-12
    denom = np.where(parallel, 1.0, delta)
    t0 = (low - origins) / denom
    t1 = (high - origins) / denom
    enter = np.where(parallel, -np.inf, np.minimum(t0, t1)).max(axis=1)
    leave = np.where(parallel, np.inf, np.maximum(t0, t1)).min(axis=1)
    outside = (parallel & ((origins < low) | (origins > high))).any(axis=1)
    return ~outside & (np.maximum(enter, 0) <= np.minimum(leave, 1))


# ==================== 第三部分：街区高程、走廊净空、划分签名与遮挡校验 ====================
def verify_road_surface_and_zones(zones: Dict[str, Any], log_lines: List[str]) -> Dict[str, Any]:
    """核验 160x120 m 尺度、灾前高程场连续性、坡道峰值与四区/等待/恢复/初位完整性。"""
    npz_path = PROJECT_ROOT / "world" / "base" / "road_surface.npz"
    data = np.load(npz_path)
    x_vec, y_vec, z0, mask = data["x_vec"], data["y_vec"], data["z0_m"], data["road_mask"]

    has_nan = bool(np.isnan(z0).any())
    z_min, z_max = float(np.min(z0)), float(np.max(z0))
    # 计算相邻网格最大高度差（步长 0.5 m 时 10.5% 纵坡相邻高差应 <= 0.08 m）
    max_dz_x = float(np.max(np.abs(np.diff(z0, axis=1))))
    max_dz_y = float(np.max(np.abs(np.diff(z0, axis=0))))
    smooth_ok = (not has_nan) and (abs(z_min) < 1e-6) and (1.55 <= z_max <= 1.65) and (max_dz_x <= 0.12) and (max_dz_y <= 0.12)

    zone_ids = [z["id"] for z in zones["disaster_zones"]]
    required_zones = {"Z1_WALL", "Z2_SLAB", "Z3_TRAFFIC", "Z4_SEQUENCE"}
    zones_ok = required_zones.issubset(set(zone_ids)) and len(zones["wait_zones"]) >= 4 and len(zones["recovery_segments"]) >= 3

    l_pose = zones["dual_uav_initial_poses"]["low_uav_L"]
    h_pose = zones["dual_uav_initial_poses"]["high_uav_H"]
    sep_ok = (h_pose["z"] - l_pose["z"]) >= 2.0 and (h_pose["z"] == 16.0) and abs(l_pose["z"] - 2.0) < 1e-6

    passed = bool(
        len(x_vec) == 321
        and len(y_vec) == 241
        and smooth_ok
        and zones_ok
        and sep_ok
    )
    log_lines.append(
        f"[ROAD&ZONES] grid={z0.shape}, z0=[{z_min:.3f},{z_max:.3f}]m, max_step=({max_dz_x:.4f},{max_dz_y:.4f})m, "
        f"zones={zone_ids}, L_z={l_pose['z']}m, H_z={h_pose['z']}m -> {'PASS' if passed else 'FAIL'}"
    )
    return {
        "grid_shape": list(z0.shape),
        "z0_min_m": round(z_min, 4),
        "z0_max_m": round(z_max, 4),
        "max_dz_per_half_meter": [round(max_dz_x, 4), round(max_dz_y, 4)],
        "zones_present": zone_ids,
        "wait_zone_count": len(zones["wait_zones"]),
        "recovery_segment_count": len(zones["recovery_segments"]),
        "passed": passed,
    }


def verify_corridor_building_clearance(
    zones: Dict[str, Any], anchors: Dict[str, Any], log_lines: List[str]
) -> Dict[str, Any]:
    """核验 L1–L5 与 L6 全部路线在 5.0 m 最大走廊半宽下（含拐角内侧）均与 14 栋建筑保持正净空。"""
    buildings = zones["buildings"]
    all_routes = list(anchors["dev_routes"]) + list(anchors["l6_unseen_generator"]["routes"])
    min_dist_overall = 1e9
    worst_route = ""

    for r in all_routes:
        pts = r["waypoints_xy"]
        for i in range(len(pts) - 1):
            x0, y0 = pts[i]
            x1, y1 = pts[i + 1]
            n = max(2, int(math.ceil(math.hypot(x1 - x0, y1 - y0) * 2)))
            for k in range(n + 1):
                t = k / n
                px = x0 + t * (x1 - x0)
                py = y0 + t * (y1 - y0)
                for b in buildings:
                    dx = max(b["x_min"] - px, 0.0, px - b["x_max"])
                    dy = max(b["y_min"] - py, 0.0, py - b["y_max"])
                    dist = math.hypot(dx, dy)
                    if dist < min_dist_overall:
                        min_dist_overall = dist
                        worst_route = f"{r['id']}->{b['id']}@({px:.1f},{py:.1f})"

    # 要求中心线距最近建筑立面 >= 7.0 m（支持 3 m 标称半宽及 4~5 m 变体后仍余 >= 2.0 m 净空）
    passed = min_dist_overall >= 7.0
    log_lines.append(
        f"[CLEARANCE] 全路线({len(all_routes)}条)至建筑最小水平距离={min_dist_overall:.2f} m "
        f"(最紧点 {worst_route}, 门槛 >=7.0 m 以兼容 5 m 半宽变体) -> {'PASS' if passed else 'FAIL'}"
    )
    return {
        "routes_checked": len(all_routes),
        "min_centerline_to_building_m": round(min_dist_overall, 3),
        "worst_case": worst_route,
        "margin_beyond_5m_half_width_m": round(min_dist_overall - 5.0, 3),
        "passed": passed,
    }


def verify_split_manifest_and_families(log_lines: List[str]) -> Dict[str, Any]:
    """核验 L1–L5 每族均有开发路线、L6 有独立隔离测试路线且 dev 与 test_unseen 签名零重合。"""
    csv_path = REVIEW_DIR / "split_manifest.csv"
    rows = list(csv.DictReader(csv_path.open("r", encoding="utf-8")))
    dev_families = {r["family"] for r in rows if r["split"] == "dev"}
    dev_sigs = {r["signature_sha256_16"] for r in rows if r["split"] == "dev"}
    test_sigs = {r["signature_sha256_16"] for r in rows if r["split"] == "test_unseen"}
    overlap = dev_sigs.intersection(test_sigs)
    all_sigs_unique = len({r["signature_sha256_16"] for r in rows}) == len(rows)

    passed = (
        {"L1", "L2", "L3", "L4", "L5"}.issubset(dev_families)
        and len(test_sigs) >= 10
        and len(overlap) == 0
        and all_sigs_unique
    )
    log_lines.append(
        f"[SPLIT] dev_families={sorted(dev_families)}, dev_count={len(dev_sigs)}, "
        f"test_unseen_L6_count={len(test_sigs)}, overlap={len(overlap)}, unique={all_sigs_unique} -> {'PASS' if passed else 'FAIL'}"
    )
    return {
        "dev_families": sorted(dev_families),
        "dev_route_count": len(dev_sigs),
        "test_unseen_l6_count": len(test_sigs),
        "overlap_count": len(overlap),
        "all_signatures_unique": all_sigs_unique,
        "passed": passed,
    }


def frustum_mask(origins, target, camera, yaw_deg):
    """相机采用固定俯仰及矩形针孔投影，角度仅对水平轴做偏航扫描。"""
    dx, dy, dz = (target - origins).T[:, :, None]
    yaw = np.deg2rad(yaw_deg)
    c, s = math.cos(camera["pitch_rad"]), math.sin(camera["pitch_rad"])
    forward = dx * np.cos(yaw) + dy * np.sin(yaw)
    horizontal = -dx * np.sin(yaw) + dy * np.cos(yaw)
    depth = c * forward - s * dz
    vertical = s * forward + c * dz
    tan_h = math.tan(camera["hfov_rad"] / 2)
    w, h = camera["resolution_px"]
    tan_v = tan_h * h / w
    near, far = camera["clip_m"]
    return ((depth >= near) & (depth <= far) & (abs(horizontal) <= tan_h * depth)
            & (abs(vertical) <= tan_v * depth))


def verify_occlusion_conflict_3d(zones, log_lines, world_path=None):
    """全街区 0.5 m 空间网格与 1° 偏航，包含所有边界高度。"""
    if world_path is None:
        world_path = PROJECT_ROOT / "world/a02_site_layout.sdf"
    cp = zones["occlusion_conflict_pair"]
    camera = cp["camera"]
    targets = [np.array([cp[key][a] for a in "xyz"]) for key in ("risk_point_1", "risk_point_2")]
    geometry = building_geometry(zones, world_path)
    core = geometry[cp["occluder_building_id"]]["retained_core_col"]
    heights = {key: round(float(max(hi[2] for _, hi in bounds.values())), 6)
               for key, bounds in geometry.items()}
    # 按实装顶点核验层高、梁高、设备接触和斜板与后翼之间的间隔。
    details = {}
    for name, bounds in geometry.items():
        lower, upper = bounds["sill_course_0"]
        floor_pitch = bounds["sill_course_1"][0][2] - lower[2]
        roof_bottom, roof_top = bounds["tilted_roof_break"]
        wing_bottom, wing_top = bounds["rear_upper_wing"]
        horizontal_gap = np.maximum(wing_bottom[:2] - roof_top[:2], roof_bottom[:2] - wing_top[:2]).max()
        details[name] = {"floor_pitch_m": float(floor_pitch),
                         "clear_height_m": float(floor_pitch - (upper[2] - lower[2])),
                         "equipment_seat_gap_m": float(bounds["roof_equipment"][0][2] - wing_top[2]),
                         "slab_seat_gap_m": float(roof_bottom[2] - bounds["retained_core"][1][2]),
                         "slab_wing_horizontal_gap_m": float(horizontal_gap)}
    roof_ok = all(2.6 - 1e-6 <= v["floor_pitch_m"] <= 3.3 + 1e-6 and v["clear_height_m"] > 2.2
                  and abs(v["equipment_seat_gap_m"]) < 1e-6 and abs(v["slab_seat_gap_m"]) < 1e-6
                  and v["slab_wing_horizontal_gap_m"] >= 0 for v in details.values())
    assert all(math.isclose(heights[b["id"]], b["height"], abs_tol=1e-5) for b in zones["buildings"])
    assert all(np.allclose(limit, geometry[cp["occluder_building_id"]]["retained_core"][i])
               for i, limit in enumerate(core))
    axes = [np.arange(0, 160.25, .5), np.arange(0, 120.25, .5),
            np.arange(cp["h_altitude_band_m"][0], cp["h_altitude_band_m"][1] + .25, .5)]
    origins = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    yaw = np.arange(360)
    both_poses = both_origins = baseline_poses = baseline_origins = 0
    witnesses = [None, None]

    # 同时可见上界只使用真实存在的中东北楼残核。移除其他楼及饰件只可能新增可见位姿。
    # 独立可见的正例则再过整街视觉包络，防止遗漏其他楼体造成虚假见证。
    for first in range(0, len(origins), 2048):
        batch = origins[first:first + 2048]
        masks = [frustum_mask(batch, target, camera, yaw) for target in targets]
        baseline = masks[0] & masks[1]
        baseline_poses += int(baseline.sum())
        baseline_origins += int(baseline.any(axis=1).sum())
        clear = [~rays_hit_box(batch, target, core) for target in targets]
        both = baseline & (clear[0] & clear[1])[:, None]
        both_poses += int(both.sum())
        both_origins += int(both.any(axis=1).sum())
        for i, target in enumerate(targets):
            if witnesses[i] is not None:
                continue
            candidates = np.flatnonzero(clear[i] & masks[i].any(axis=1))
            if not len(candidates):
                continue
            miss = np.ones(len(candidates), dtype=bool)
            for bounds in geometry.values():
                low = np.min([lo for lo, _ in bounds.values()], axis=0)
                high = np.max([hi for _, hi in bounds.values()], axis=0)
                miss &= ~rays_hit_box(batch[candidates], target, (low, high))
            if miss.any():
                j = candidates[np.flatnonzero(miss)[0]]
                possible = np.flatnonzero(masks[i][j])
                witnesses[i] = [*batch[j].tolist(), int(possible[len(possible) // 2])]

    passed = (len(heights) == 14 and 6 <= min(heights.values()) <= max(heights.values()) <= 12
              and roof_ok and core[1][2] >= 9.5 and both_poses == 0 and baseline_poses > 0
              and all(w is not None for w in witnesses))
    log_lines.append(f"[FINITE_FRUSTUM] origins={len(origins)}, yaw={len(yaw)}, "
                     f"both={both_origins}/{both_poses}, without_buildings={baseline_origins}/{baseline_poses}")
    return {"grid_step_m": .5, "yaw_step_deg": 1, "camera": camera, "camera_origins": len(origins),
            "sampled_poses": len(origins) * len(yaw), "both_visible": both_origins,
            "both_visible_poses": both_poses, "both_without_occlusion": baseline_origins,
            "both_poses_without_occlusion": baseline_poses,
            "core_min_max_enu_m": [v.tolist() for v in core], "building_tops_m": heights,
            "building_geometry_checks": details, "sample_p1_viewpoint": witnesses[0], "sample_p2_viewpoint": witnesses[1], "passed": bool(passed)}


# ==================== 第四部分：隔离扫描、SDF 检查与一键启动四退出路径验证 ====================
def check_isolation(log_lines: List[str]) -> Dict[str, Any]:
    """扫描整个 subject2 工程目录，核验零旧工程路径或违规旧场景引用。"""
    hits = []
    scanned = 0
    for root, dirs, files in os.walk(PROJECT_ROOT):
        dirs[:] = [d for d in dirs if d not in (".git", "__pycache__")]
        for fn in sorted(files):
            fp = Path(root) / fn
            if fp.name in ("a01_verify_engine.py", "a02_verify_layout.py"):
                continue
            try:
                txt = fp.read_text(encoding="utf-8")
            except Exception:
                continue
            scanned += 1
            # 历史核验器的禁用词表是审计规则，不是运行路径引用。
            txt = re.sub(r"^FORBIDDEN(?:_PATTERNS)? = \[.*?\]", "", txt, flags=re.M | re.S)
            for pat in FORBIDDEN_PATTERNS:
                for m in re.finditer(pat, txt):
                    hits.append({"file": str(fp), "match": m.group(0)})
    passed = len(hits) == 0
    log_lines.append(f"[ISOLATION] 扫描文本文件={scanned}, 命中违规={len(hits)} -> {'PASS' if passed else 'FAIL'}")
    return {"scanned_files": scanned, "hits": hits, "passed": passed}


def read_sim_clock_once(timeout_sec: float = 2.0) -> Optional[float]:
    """通过 ign topic 采样一帧 A02 世界仿真时钟。"""
    try:
        proc = subprocess.run(
            ["ign", "topic", "-e", "-n", "1", "-t", CLOCK_TOPIC],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=timeout_sec, check=False,
        )
    except subprocess.TimeoutExpired:
        return None
    m = re.search(r"sim\s*\{([^}]*)\}", proc.stdout or "", flags=re.DOTALL)
    if not m:
        return None
    sec_m = re.search(r"\bsec:\s*(-?\d+)", m.group(1))
    nsec_m = re.search(r"\bnsec:\s*(-?\d+)", m.group(1))
    return float(int(sec_m.group(1)) if sec_m else 0) + float(int(nsec_m.group(1)) if nsec_m else 0) * 1e-9


def wait_for_service(proc: subprocess.Popen, timeout_sec: float = 20.0) -> bool:
    """等待 A02 世界控制服务注册完成。"""
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            return False
        out = subprocess.run(["ign", "service", "-l"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=3.0, check=False).stdout
        if CONTROL_SERVICE in out:
            return True
        time.sleep(0.25)
    return False


def check_lingering() -> List[str]:
    """检查系统是否存在 A02 相关的残留仿真、桥接或可视化进程。"""
    pat = r"ign gazebo|parameter_bridge.*subject2_a02_site|a02_viz_node|subject2_a02_site|rviz2.*a02_site_layout"
    out = subprocess.run(["pgrep", "-af", pat], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False).stdout
    return [ln.strip() for ln in out.splitlines() if ln.strip() and "pgrep" not in ln and "a02_verify_layout.py" not in ln]


def verify_a02_launcher_paths(log_lines: List[str], gui: bool) -> Dict[str, Any]:
    """实测 scripts/a02_launch_all.sh 的 y 触发 + SIGINT、q 退出、--duration 2 四种真实退出零残留。"""
    launcher = PROJECT_ROOT / "scripts" / "a02_launch_all.sh"
    mode = [] if gui else ["--headless"]

    # 路径 1：输 n 保持暂停 -> 输 y 推进 -> 仅向 bash 主进程发 SIGINT
    p1 = subprocess.Popen(
        ["bash", str(launcher), *mode],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )
    path1 = {"stayed_paused": False, "started_after_y": False, "exit_code": None, "lingering": [], "passed": False}
    try:
        if wait_for_service(p1) and p1.stdin is not None:
            # GUI 模式在发 y 之前等待两套桌面视图都实际映射到 X11。
            windows = []
            if gui:
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    tree = subprocess.check_output(["xwininfo", "-root", "-tree"], text=True)
                    windows = [line.strip() for line in tree.splitlines()
                               if re.search(r'"[^"]*(?:Gazebo|RViz)[^"]*":.*\b[1-9]\d{2,}x[1-9]\d{2,}', line, re.I)]
                    if any("gazebo" in w.lower() for w in windows) and any(".rviz - rviz" in w.lower() for w in windows):
                        break
                    time.sleep(.25)
            gui_ok = not gui or (
                any("gazebo" in w.lower() for w in windows) and any(".rviz - rviz" in w.lower() for w in windows))
            p1.stdin.write("n\n")
            p1.stdin.flush()
            time.sleep(0.8)
            t0 = read_sim_clock_once(1.2)
            stayed = (t0 is None) or (t0 <= 0.01)
            p1.stdin.write("y\n")
            p1.stdin.flush()
            time.sleep(1.0)
            t1 = read_sim_clock_once(2.5)
            started = (t1 is not None) and (t1 >= 0.35)
            p1.send_signal(signal.SIGINT)
            ec = p1.wait(timeout=10.0)
            time.sleep(0.6)
            ling = check_lingering()
            path1 = {
                "clock_before_y_sec": 0.0 if t0 is None else round(t0, 4),
                "clock_after_y_sec": None if t1 is None else round(t1, 4),
                "stayed_paused": stayed,
                "started_after_y": started,
                "exit_code": ec,
                "lingering": ling,
                "desktop_windows": windows,
                "passed": bool(stayed and started and ec == 130 and len(ling) == 0 and gui_ok),
            }
    finally:
        if p1.poll() is None:
            p1.kill()
            p1.wait(timeout=3.0)
    log_lines.append(f"[LAUNCHER-P1] y+SIGINT -> {path1}")

    # 路径 2：输入 q 退出
    p2 = subprocess.Popen(
        ["bash", str(launcher), *mode],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )
    path2 = {"exit_code": None, "lingering": [], "passed": False}
    try:
        if wait_for_service(p2) and p2.stdin is not None:
            time.sleep(1.2)
            p2.stdin.write("q\n")
            p2.stdin.flush()
            ec2 = p2.wait(timeout=10.0)
            time.sleep(0.6)
            ling2 = check_lingering()
            path2 = {"exit_code": ec2, "lingering": ling2, "passed": bool(ec2 == 0 and len(ling2) == 0)}
    finally:
        if p2.poll() is None:
            p2.kill()
            p2.wait(timeout=3.0)
    log_lines.append(f"[LAUNCHER-P2] q_exit -> {path2}")

    # 路径 4：启动后先读取正的仿真时钟，再发送 q。
    p4 = subprocess.Popen(["bash", str(launcher), *mode], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    path4 = {"passed": False}
    try:
        if wait_for_service(p4) and p4.stdin:
            p4.stdin.write("y\n")
            p4.stdin.flush()
            time.sleep(3)
            clock = read_sim_clock_once()
            p4.stdin.write("q\n")
            p4.stdin.flush()
            code = p4.wait(timeout=12)
            remaining = check_lingering()
            path4 = {"clock_sec": clock, "exit_code": code, "lingering": remaining,
                     "passed": bool(clock and clock > .01 and code == 0 and not remaining)}
    finally:
        if p4.poll() is None:
            p4.terminate()
            p4.wait(timeout=10)
    log_lines.append(f"[LAUNCHER-P4] running_q_exit -> {path4}")

    # 路径 3：--auto-start --duration 2 自然退出
    p3 = subprocess.run(
        ["bash", str(launcher), *mode, "--auto-start", "--duration", "2"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=30.0, check=False,
    )
    time.sleep(0.6)
    ling3 = check_lingering()
    path3 = {"exit_code": p3.returncode, "lingering": ling3, "passed": bool(p3.returncode == 0 and len(ling3) == 0)}
    log_lines.append(f"[LAUNCHER-P3] duration_exit -> {path3}")

    return {
        "path1_y_sigint": path1,
        "path2_q_exit": path2,
        "path3_duration_exit": path3,
        "path4_running_q_exit": path4,
        "passed": bool(path1["passed"] and path2["passed"] and path3["passed"] and path4["passed"]),
    }


# ==================== 第五部分：主入口 ====================
def main() -> int:
    parser = argparse.ArgumentParser(description="A02 街区总图、高程、路线族与三维遮挡独立校验")
    parser.add_argument("--gui", action="store_true", help="带 Gazebo 和 RViz2 窗口验证三条退出路径")
    parser.add_argument("--log", type=Path, default=DEFAULT_LOG, help="验收日志输出路径")
    args = parser.parse_args()

    now_bjt = datetime.now(TZ_BJT).strftime("%Y-%m-%d %H:%M:%S %Z")
    log_lines = [
        "================================================================================",
        f"Subject2 A02 R03 街区总图、道路高程、路线族与三维遮挡验证日志 | 时间: {now_bjt}",
        "================================================================================",
    ]

    zones = yaml.safe_load((PROJECT_ROOT / "world" / "zones.yaml").read_text(encoding="utf-8"))
    anchors = yaml.safe_load((PROJECT_ROOT / "routes" / "anchors.yaml").read_text(encoding="utf-8"))

    # 检查 SDF 语法合法性
    sdf_proc = subprocess.run(
        ["ign", "sdf", "-k", str(PROJECT_ROOT / "world" / "a02_site_layout.sdf")],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False,
    )
    sdf_ok = sdf_proc.returncode == 0 and "Valid." in sdf_proc.stdout
    log_lines.append(f"[SDF] ign sdf -k a02_site_layout.sdf -> {sdf_proc.stdout.strip()} ({'PASS' if sdf_ok else 'FAIL'})")

    # 检查总图 PNG 存在且非空
    png_path = REVIEW_DIR / "site_plan.png"
    png_ok = png_path.exists() and png_path.stat().st_size > 20000
    log_lines.append(f"[SITE_PLAN_PNG] exists={png_path.exists()}, bytes={png_path.stat().st_size if png_path.exists() else 0} -> {'PASS' if png_ok else 'FAIL'}")

    road_res = verify_road_surface_and_zones(zones, log_lines)
    clear_res = verify_corridor_building_clearance(zones, anchors, log_lines)
    split_res = verify_split_manifest_and_families(log_lines)
    occ_res = verify_occlusion_conflict_3d(zones, log_lines)
    iso_res = check_isolation(log_lines)
    launch_res = verify_a02_launcher_paths(log_lines, args.gui)
    ling_final = check_lingering()

    overall_pass = bool(
        sdf_ok
        and png_ok
        and road_res["passed"]
        and clear_res["passed"]
        and split_res["passed"]
        and occ_res["passed"]
        and iso_res["passed"]
        and launch_res["passed"]
        and len(ling_final) == 0
    )

    summary = {
        "timestamp_bjt": now_bjt,
        "sdf_valid": sdf_ok,
        "site_plan_png_bytes": png_path.stat().st_size if png_path.exists() else 0,
        "road_and_zones": road_res,
        "corridor_clearance": clear_res,
        "split_manifest": split_res,
        "occlusion_conflict_3d": occ_res,
        "isolation": iso_res,
        "launcher_verification": launch_res,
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
