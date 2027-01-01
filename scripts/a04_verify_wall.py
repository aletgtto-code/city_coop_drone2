#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a04_verify_wall.py
所属步骤：A04（场景一，断墙、倾斜墙体与高大碎石路障）
功能说明：
  1. 沿 S_AVE 中心线（X ∈ [40, 74] m，步长 1.0 m）采样生成 证/wall_profiles.csv，
     逐点量取顶高、顶部余隙、南侧/北侧净隙与直行/爬升/侧绕通行性判定；
  2. 独立校验核心正例：
     - W1 (X=48 m)：2.0 m 直行受阻、顶部余隙 >= 所需包络+余距（上方可行）；
     - W2 (X=62.5 m)：顶部超出走廊上限 10.0 m（上方不可行）、北侧净隙 >= 1.7 m（侧向可行）；
  3. 三维射线-碰撞块校验：证明 L 墙前视点看不见墙后标记 M1，H 换位后可见；
  4. 启动 Ignition Gazebo Fortress Ogre2 实景采集 4 组原图至 证/wall_views/，并用
     高对比度橙红标记像素计数双重验证：L_front_blocked.png == 0 px、H_shifted_visible.png > 0 px；
  5. 绘制纵剖与侧隙双联示意图 证/wall_views/wall_profile_chart.png；
  6. 核查隔离边界与 scripts/a04_launch_all.sh 三退出路径零残留。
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
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import xml.etree.ElementTree as ET
import yaml
from PIL import Image


PROJECT_ROOT = Path(__file__).resolve().parent.parent
WORLD_FILE = PROJECT_ROOT / "world" / "zones" / "wall.sdf"
META_FILE = PROJECT_ROOT / "world" / "zones" / "wall_meta.yaml"
WORLD_NAME = "subject2_a04_wall"
BRIDGE_BIN = "/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge"
REVIEW_DIR = Path("/home/a/city_coop_drone/review/subject2_review/A04/R02")
VIEWS_DIR = REVIEW_DIR / "wall_views"
TZ_BJT = timezone(timedelta(hours=8))

FORBIDDEN_PATTERNS = [r"subject1", r"s01_empty_cam", r"s03_urban_block", r"s04_dual_uav", r"s05_dual_uav_cam", r"handoff/PLAN\.md"]


def seg_hits_aabb(p0, p1, bmin, bmax) -> bool:
    """Kay-Kajiya Slab 三维线段-AABB 相交测试。"""
    tmin, tmax = 0.0, 1.0
    for i in range(3):
        d = p1[i] - p0[i]
        if abs(d) < 1e-12:
            if p0[i] < bmin[i] or p0[i] > bmax[i]:
                return False
        else:
            t1 = (bmin[i] - p0[i]) / d
            t2 = (bmax[i] - p0[i]) / d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return False
    return True


def compute_profiles(meta: Dict, log_lines: List[str]) -> Tuple[List[Dict], Dict[str, Any]]:
    """逐米计算 X ∈ [40, 74] m 剖面顶高、顶部余隙、侧隙与通行性判定并写出 wall_profiles.csv。"""
    obs = meta["obstacles"]
    y_min_road, y_max_road = meta["road_y_bounds_m"]
    y_c = meta["road_center_y_m"]
    hw = meta["corridor_half_width_m"]
    z_min_c, z_max_c = meta["corridor_z_bounds_m"]
    r_uav = meta["uav_envelope_radius_m"]
    hz_uav = meta["uav_envelope_half_height_m"]
    m_stat = meta["static_clearance_margin_m"]
    # 垂直所需最小余隙 = 机体全高 (2*hz_uav) + 底部余距 (m_stat)；水平侧绕最小净宽 = 机体全宽 (2*r_uav) + 两侧余距 (2*m_stat)
    req_vert = 2.0 * hz_uav + m_stat
    req_lat = 2.0 * r_uav + 2.0 * m_stat

    rows = []
    for x in range(40, 75):
        xf = float(x)
        # 在走廊宽度 [y_c - hw, y_c + hw] 内的最大障碍顶高
        h_top_corridor = 0.0
        # 2.0 m 基准高度（±hz_uav）处的横向占用区间
        occ_intervals = []
        active_ids = []
        for o in obs:
            if o["x_min"] <= xf <= o["x_max"]:
                if max(o["y_min"], y_c - hw) < min(o["y_max"], y_c + hw):
                    h_top_corridor = max(h_top_corridor, float(o["z_max"]))
                    active_ids.append(o["id"])
                if o["z_max"] > (meta["reference_z_m"] - hz_uav - m_stat):
                    occ_intervals.append((float(o["y_min"]), float(o["y_max"])))

        # 合并横向占用区间计算道路南侧/北侧连续最大净隙（以 road_y_bounds 为街面边界）
        south_gap = y_max_road - y_min_road
        north_gap = y_max_road - y_min_road
        if occ_intervals:
            occ_min_y = min(iv[0] for iv in occ_intervals)
            occ_max_y = max(iv[1] for iv in occ_intervals)
            south_gap = max(0.0, occ_min_y - y_min_road)
            north_gap = max(0.0, y_max_road - occ_max_y)
        best_lat_gap = max(south_gap, north_gap)

        top_clearance = z_max_c - h_top_corridor
        straight_ok = h_top_corridor <= (meta["reference_z_m"] - hz_uav - m_stat)
        climb_ok = top_clearance >= req_vert
        sidestep_ok = best_lat_gap >= req_lat

        rows.append({
            "x_m": x,
            "h_top_corridor_m": round(h_top_corridor, 2),
            "top_clearance_m": round(top_clearance, 2),
            "south_gap_m": round(south_gap, 2),
            "north_gap_m": round(north_gap, 2),
            "straight_at_2m_ok": int(straight_ok),
            "climb_over_ok": int(climb_ok),
            "sidestep_ok": int(sidestep_ok),
            "obstacles_hit": ";".join(active_ids) if active_ids else "NONE",
        })

    csv_path = REVIEW_DIR / "wall_profiles.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    w1 = next(r for r in rows if r["x_m"] == 48)
    w2 = next(r for r in rows if r["x_m"] == 62)
    w1_ok = (w1["straight_at_2m_ok"] == 0) and (w1["climb_over_ok"] == 1) and (w1["h_top_corridor_m"] >= 4.0)
    w2_ok = (w2["straight_at_2m_ok"] == 0) and (w2["climb_over_ok"] == 0) and (w2["sidestep_ok"] == 1) and (w2["north_gap_m"] >= 4.0)

    log_lines.append(f"[PROFILE] W1@48m={w1} -> {'PASS' if w1_ok else 'FAIL'}")
    log_lines.append(f"[PROFILE] W2@62m={w2} -> {'PASS' if w2_ok else 'FAIL'}")
    return rows, {"w1": w1, "w2": w2, "req_vert_m": req_vert, "req_lat_m": req_lat, "passed": bool(w1_ok and w2_ok)}


def verify_raycast_occlusion(meta: Dict, log_lines: List[str]) -> Dict[str, Any]:
    """用三维 Slab 射线校验 L_front_blocked 无法直视 M1、H_shifted_visible 可直视 M1。"""
    m1 = next(m for m in meta["behind_wall_markers"] if m["id"] == "M1_behind_W1")
    target = (m1["x"], m1["y"], m1["z"])
    p_l = tuple(meta["cameras"]["L_front_blocked"]["pos"])
    p_h = tuple(meta["cameras"]["H_shifted_visible"]["pos"])

    def hits_any(orig):
        for o in meta["obstacles"]:
            if seg_hits_aabb(orig, target, (o["x_min"], o["y_min"], o["z_min"]), (o["x_max"], o["y_max"], o["z_max"])):
                return o["id"]
        return None

    l_hit = hits_any(p_l)
    h_hit = hits_any(p_h)
    passed = (l_hit is not None) and (h_hit is None)
    log_lines.append(f"[RAYCAST-M1] L_front hit={l_hit}, H_shifted hit={h_hit} -> {'PASS' if passed else 'FAIL'}")
    return {"l_front_occluded_by": l_hit, "h_shifted_occluded_by": h_hit, "passed": passed}


def capture_views(meta: Dict, log_lines: List[str]) -> Dict[str, Any]:
    """采集 4 路 Ogre2 实景渲染原图并按橙红像素数量双重验证墙后标记可见性。"""
    VIEWS_DIR.mkdir(parents=True, exist_ok=True)
    topics = {k: v["topic"] for k, v in meta["cameras"].items()}
    env = os.environ.copy()
    env.setdefault("DISPLAY", ":0")
    env["IGN_GAZEBO_RESOURCE_PATH"] = f"{PROJECT_ROOT / 'world'}:{PROJECT_ROOT / 'world' / 'assets'}:{env.get('IGN_GAZEBO_RESOURCE_PATH', '')}"

    gz = subprocess.Popen(["ign", "gazebo", "-s", "-r", "-v", "2", str(WORLD_FILE)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, preexec_fn=os.setsid)
    br = subprocess.Popen([BRIDGE_BIN] + [f"{t}@sensor_msgs/msg/Image[ignition.msgs.Image" for t in topics.values()], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, preexec_fn=os.setsid)

    grabber = r"""
import os, sys, time, json, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image as RosImage
from PIL import Image
out_dir, topics = sys.argv[1], json.loads(sys.argv[2])
rclpy.init(); node = Node("a04_grab"); got = {}
qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
def mk(n):
    def cb(msg):
        if n in got: return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        Image.fromarray(arr, mode="RGB").save(os.path.join(out_dir, f"{n}.png"))
        got[n] = [int(msg.width), int(msg.height)]
    return cb
subs = [node.create_subscription(RosImage, t, mk(n), qos) for n, t in topics.items()]
dl = time.monotonic() + 28.0
while time.monotonic() < dl and len(got) < len(topics):
    rclpy.spin_once(node, timeout_sec=0.25)
node.destroy_node(); rclpy.shutdown(); print(json.dumps(got))
"""
    gs = Path("/tmp/subject2_a04_grab.py")
    gs.write_text(grabber, encoding="utf-8")
    try:
        res = subprocess.run(["bash", "-lc", f"source /opt/ros/humble/setup.bash && python3 {gs} '{VIEWS_DIR}' '{json.dumps(topics)}'"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, timeout=45.0, check=False)
        got = json.loads(res.stdout.strip().splitlines()[-1]) if res.stdout.strip() else {}
        view_stats = {}
        for name in topics:
            fp = VIEWS_DIR / f"{name}.png"
            if not fp.exists():
                view_stats[name] = {"exists": False}
                continue
            arr = np.asarray(Image.open(fp), dtype=np.uint8)
            # 统计高饱和橙红色墙后标记像素数（R>160, G<100, B<90, R-G>90）
            red_px = int(((arr[:, :, 0] > 160) & (arr[:, :, 1] < 100) & (arr[:, :, 2] < 90) & ((arr[:, :, 0].astype(int) - arr[:, :, 1].astype(int)) > 90)).sum())
            mag = float(((arr[:, :, 0] > 200) & (arr[:, :, 1] < 40) & (arr[:, :, 2] > 200)).mean())
            view_stats[name] = {"bytes": fp.stat().st_size, "red_marker_px": red_px, "magenta_ratio": round(mag, 5), "mean_lum": round(float(arr.mean()), 1)}
            log_lines.append(f"  [VIEW] {name}: bytes={fp.stat().st_size}, red_marker_px={red_px}, magenta={mag:.5f}, lum={float(arr.mean()):.1f}")
        l_px = view_stats.get("L_front_blocked", {}).get("red_marker_px", -1)
        h_px = view_stats.get("H_shifted_visible", {}).get("red_marker_px", -1)
        all_mag_ok = all(v.get("magenta_ratio", 1.0) < 0.005 for v in view_stats.values())
        passed = (len(got) == len(topics)) and (l_px == 0) and (h_px >= 80) and all_mag_ok
        log_lines.append(f"[VIEWS-VISIBILITY] L_front red_px={l_px} (expect 0), H_shifted red_px={h_px} (expect >=80) -> {'PASS' if passed else 'FAIL'}")
        return {"views": view_stats, "passed": passed}
    finally:
        gs.unlink(missing_ok=True)
        for p in (br, gz):
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGTERM); p.wait(timeout=4.0)
                except Exception:
                    try:
                        os.killpg(os.getpgid(p.pid), signal.SIGKILL); p.wait(timeout=2.0)
                    except Exception:
                        pass
        time.sleep(0.8)


def plot_profile_chart(rows: List[Dict], meta: Dict, out_png: Path) -> None:
    """绘制 A04 场景一纵剖面高度图与横向可用净隙双联图。"""
    xs = [r["x_m"] for r in rows]
    htop = [r["h_top_corridor_m"] for r in rows]
    sgap = [r["south_gap_m"] for r in rows]
    ngap = [r["north_gap_m"] for r in rows]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13, 7.5), dpi=150, sharex=True)
    ax1.fill_between(xs, 0, htop, step="mid", color="#C0392B", alpha=0.55, label="Corridor Obstacle Height h_top (m)")
    ax1.axhline(2.0, color="#00BFFF", linestyle="--", linewidth=1.8, label="Reference Altitude z_ref = 2.0 m")
    ax1.axhline(10.0, color="#2C3E50", linestyle="-.", linewidth=1.8, label="Corridor Upper Bound = 10.0 m")
    ax1.annotate("W1: Climb-Over\n4.4m (Top Gap 5.6m)", xy=(48, 4.4), xytext=(42.5, 7.2), fontsize=8.5, fontweight="bold",
                 bbox=dict(boxstyle="round,pad=0.25", fc="#D4EFDF", ec="#1E8449"), arrowprops=dict(arrowstyle="->", color="#1E8449"))
    ax1.annotate("W2: Over-Limit\n11.2m (Sidestep North!)", xy=(62.5, 11.2), xytext=(54.5, 11.5), fontsize=8.5, fontweight="bold",
                 bbox=dict(boxstyle="round,pad=0.25", fc="#FADBD8", ec="#C0392B"), arrowprops=dict(arrowstyle="->", color="#C0392B"))
    ax1.axvspan(51, 58, color="#2ECC71", alpha=0.16, label="Post-W1 Recovery Segment")
    ax1.set_ylim(0, 13.0)
    ax1.set_ylabel("Height Z (m) [ENU]")
    ax1.set_title("Subject2 A04 Zone 1 (Z1_WALL): Longitudinal Height Profile & Lateral Sidestep Clearance", fontweight="bold")
    ax1.legend(loc="upper left", fontsize=8.2)
    ax1.grid(True, linestyle=":", alpha=0.45)

    ax2.plot(xs, ngap, color="#2980B9", linewidth=2.2, label="North Lateral Gap (m)")
    ax2.plot(xs, sgap, color="#8E44AD", linewidth=1.8, linestyle="--", label="South Lateral Gap (m)")
    ax2.axhline(1.70, color="#E67E22", linestyle="-.", linewidth=1.6, label="Min Sidestep Width Req (1.70 m)")
    ax2.annotate("North Gap = 5.2 m\n(Feasible!)", xy=(62.5, 5.2), xytext=(64.0, 6.4), fontsize=8.5, fontweight="bold",
                 bbox=dict(boxstyle="round,pad=0.2", fc="#EBF5FB", ec="#2980B9"), arrowprops=dict(arrowstyle="->", color="#2980B9"))
    ax2.set_ylim(0, 13.0)
    ax2.set_xlabel("East X along S_AVE (m) [ENU]")
    ax2.set_ylabel("Lateral Clearance (m)")
    ax2.legend(loc="lower left", fontsize=8.2)
    ax2.grid(True, linestyle=":", alpha=0.45)

    plt.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def check_isolation(log_lines: List[str]) -> Dict[str, Any]:
    hits, scanned = [], 0
    for root, dirs, files in os.walk(PROJECT_ROOT):
        dirs[:] = [d for d in dirs if d not in (".git", "__pycache__")]
        for fn in sorted(files):
            fp = Path(root) / fn
            if fp.suffix in (".png", ".npz", ".obj") or "verify" in fp.name:
                continue
            try:
                txt = fp.read_text(encoding="utf-8")
            except Exception:
                continue
            scanned += 1
            for pat in FORBIDDEN_PATTERNS:
                for m in re.finditer(pat, txt):
                    hits.append({"file": str(fp), "match": m.group(0)})
    passed = len(hits) == 0
    log_lines.append(f"[ISOLATION] scanned={scanned}, hits={len(hits)} -> {'PASS' if passed else 'FAIL'}")
    return {"scanned_files": scanned, "hits": hits, "passed": passed}


def check_lingering() -> List[str]:
    out = subprocess.run(["pgrep", "-af", r"ign gazebo|parameter_bridge.*subject2_a04_wall|rviz2.*a04_wall"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False).stdout
    return [ln.strip() for ln in out.splitlines() if ln.strip() and "pgrep" not in ln and "a04_verify_wall.py" not in ln]


def verify_launcher(log_lines: List[str]) -> Dict[str, Any]:
    launcher = PROJECT_ROOT / "scripts" / "a04_launch_all.sh"
    ctrl = f"/world/{WORLD_NAME}/control"

    def wait_srv(p):
        dl = time.monotonic() + 20.0
        while time.monotonic() < dl:
            if p.poll() is not None: return False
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
        if not m: return None
        sm = re.search(r"\bsec:\s*(-?\d+)", m.group(1)); nm = re.search(r"\bnsec:\s*(-?\d+)", m.group(1))
        return float(int(sm.group(1)) if sm else 0) + float(int(nm.group(1)) if nm else 0) * 1e-9

    p1 = subprocess.Popen(["bash", str(launcher), "--headless"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    r1 = {"passed": False}
    try:
        if wait_srv(p1) and p1.stdin:
            time.sleep(1.2); p1.stdin.write("n\n"); p1.stdin.flush(); time.sleep(0.8); t0 = read_clk()
            p1.stdin.write("y\n"); p1.stdin.flush(); time.sleep(1.5); t1 = read_clk()
            p1.send_signal(signal.SIGINT); ec = p1.wait(timeout=12.0); time.sleep(0.8); ling = check_lingering()
            r1 = {"clock_before_y": 0.0 if t0 is None else round(t0, 3), "clock_after_y": None if t1 is None else round(t1, 3), "exit_code": ec, "lingering": ling, "passed": bool(((t0 is None) or t0 <= 0.01) and (t1 is not None and t1 >= 0.3) and len(ling) == 0)}
    finally:
        if p1.poll() is None: p1.kill(); p1.wait(timeout=3.0)
    p2 = subprocess.Popen(["bash", str(launcher), "--headless"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    r2 = {"passed": False}
    try:
        if wait_srv(p2) and p2.stdin:
            time.sleep(1.2); p2.stdin.write("q\n"); p2.stdin.flush(); ec2 = p2.wait(timeout=12.0); time.sleep(0.8); ling2 = check_lingering()
            r2 = {"exit_code": ec2, "lingering": ling2, "passed": bool(ec2 == 0 and len(ling2) == 0)}
    finally:
        if p2.poll() is None: p2.kill(); p2.wait(timeout=3.0)
    p3 = subprocess.run(["bash", str(launcher), "--headless", "--auto-start", "--duration", "2"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=35.0, check=False)
    time.sleep(0.8); ling3 = check_lingering()
    r3 = {"exit_code": p3.returncode, "lingering": ling3, "passed": bool(p3.returncode == 0 and len(ling3) == 0)}
    log_lines.append(f"[LAUNCHER] P1={r1} | P2={r2} | P3={r3}")
    return {"path1_y_sigint": r1, "path2_q_exit": r2, "path3_duration_exit": r3, "passed": bool(r1["passed"] and r2["passed"] and r3["passed"])}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--log", type=Path, default=REVIEW_DIR / "verify_a04.log")
    args = parser.parse_args()
    REVIEW_DIR.mkdir(parents=True, exist_ok=True)
    now_bjt = datetime.now(TZ_BJT).strftime("%Y-%m-%d %H:%M:%S %Z")
    log_lines = [f"Subject2 A04 R01 场景一（断墙/高墙/碎石路障）验收日志 | 时间: {now_bjt}"]

    sdf_ok = subprocess.run(["ign", "sdf", "-k", str(WORLD_FILE)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False).stdout.strip() == "Valid."
    # 自动 XML 审查：严禁 <visual> 直接子元素出现 <scale>（必须置于 <geometry><mesh><scale> 内）
    xml_root = ET.parse(WORLD_FILE).getroot()
    bad_scales = [
        vis.attrib.get("name", "?")
        for vis in xml_root.iter("visual")
        if vis.find("scale") is not None
    ]
    mesh_scales = len([m for m in xml_root.iter("mesh") if m.find("scale") is not None])
    ign_p = subprocess.run(["ign", "sdf", "-p", str(WORLD_FILE)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False).stdout
    ign_p_scales = ign_p.count("<scale>")
    scale_schema_ok = (len(bad_scales) == 0) and (mesh_scales >= 7) and (ign_p_scales == mesh_scales)
    log_lines.append(f"[SDF] valid={sdf_ok}, bad_visual_scale_children={bad_scales}, mesh_scales={mesh_scales}, ign_sdf_p_scales={ign_p_scales}, scale_schema_ok={scale_schema_ok}")
    meta = yaml.safe_load(META_FILE.read_text(encoding="utf-8"))
    rows, prof_res = compute_profiles(meta, log_lines)
    plot_profile_chart(rows, meta, VIEWS_DIR / "wall_profile_chart.png")
    ray_res = verify_raycast_occlusion(meta, log_lines)
    view_res = capture_views(meta, log_lines)
    iso_res = check_isolation(log_lines)
    launch_res = verify_launcher(log_lines)
    ling_final = check_lingering()

    overall = bool(sdf_ok and scale_schema_ok and prof_res["passed"] and ray_res["passed"] and view_res["passed"] and iso_res["passed"] and launch_res["passed"] and len(ling_final) == 0)
    summary = {"timestamp_bjt": now_bjt, "sdf_valid": sdf_ok, "sdf_scale_schema": {"bad_visual_scale_children": bad_scales, "mesh_scales": mesh_scales, "ign_sdf_p_scales": ign_p_scales, "passed": scale_schema_ok}, "profiles": prof_res, "raycast_occlusion": ray_res, "views": view_res, "isolation": iso_res, "launcher": launch_res, "lingering_final": ling_final, "overall_pass": overall}
    log_lines.extend(["\n=== JSON_SUMMARY_BEGIN ===", json.dumps(summary, ensure_ascii=False, indent=2), "=== JSON_SUMMARY_END ==="])
    args.log.write_text("\n".join(log_lines) + "\n", encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if overall else 1


if __name__ == "__main__":
    sys.exit(main())
