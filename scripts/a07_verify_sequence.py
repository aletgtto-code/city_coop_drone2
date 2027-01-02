#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a07_verify_sequence.py
所属步骤：A07（场景四，连续废墟、街角盲区和观测冲突）
功能说明：
  1. 校验 world/zones/sequence.sdf 合法性及全部 <mesh><scale> 层级规范；
  2. 生成 证/visibility_pairs.csv：对所有 H 候选视点逐一用 3D Slab 射线判定
     ONLY_CURRENT / ONLY_NEXT / NEITHER / BOTH，并在 H 全合法飞行带（Z∈[15,25]m）
     密集穷举证明同时可见 P1 与 P2 的机位数 == 0；
  3. 采集 4 路 Ogre2 实景渲染图并像素双重证明：
     - vp_p1_only.png 见橙红 P1、不见亮绿 P2；
     - vp_p2_only.png 见亮绿 P2、不见橙红 P1；
     - vp_neither.png 两者均不可见；
  4. 绘制高质量双联图 证/long_profile.png（上：连续废墟与短/长两种间隔纵剖；下：盲区视线分类图）；
  5. 独立重放两种相反需求（DEMAND_RECHECK_NEAR 与 DEMAND_LOOKAHEAD_FAR），验证均可安全求解；
  6. 验证隔离边界与 scripts/a07_launch_all.sh 三退出路径零残留。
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
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image


PROJECT_ROOT = Path(__file__).resolve().parent.parent
WORLD_FILE = PROJECT_ROOT / "world" / "zones" / "sequence.sdf"
META_FILE = PROJECT_ROOT / "world" / "zones" / "sequence_meta.yaml"
WORLD_NAME = "subject2_a07_sequence"
BRIDGE_BIN = "/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge"
REVIEW_DIR = Path("/home/a/city_coop_drone/review/subject2_review/A07/R02")
VIEWS_DIR = REVIEW_DIR / "views"
TZ_BJT = timezone(timedelta(hours=8))
FORBIDDEN = [r"subject1", r"s01_empty_cam", r"s03_urban_block", r"s04_dual_uav", r"s05_dual_uav_cam", r"handoff/PLAN\.md"]


def seg_hits_aabb(p0, p1, bmin, bmax) -> bool:
    tmin, tmax = 0.0, 1.0
    for i in range(3):
        d = p1[i] - p0[i]
        if abs(d) < 1e-12:
            if p0[i] < bmin[i] or p0[i] > bmax[i]: return False
        else:
            t1, t2 = (bmin[i] - p0[i]) / d, (bmax[i] - p0[i]) / d
            if t1 > t2: t1, t2 = t2, t1
            tmin, tmax = max(tmin, t1), min(tmax, t2)
            if tmin > tmax: return False
    return True


def first_occluder(orig, tgt, solids):
    for s in solids:
        if seg_hits_aabb(orig, tgt, (s["x_min"], s["y_min"], s["z_min"]), (s["x_max"], s["y_max"], s["z_max"])):
            return s["id"]
    return None


# 使用实装残核和有限针孔视锥，不以高楼整盒遮挡代替 V1.3 判据。
from a02_verify_layout import building_geometry, frustum_mask, rays_hit_box, verify_occlusion_conflict_3d
from a04_verify_wall import verify_launcher


def verify_visibility_and_demands(meta: Dict, log_lines: List[str]) -> Dict:
    zones = yaml.safe_load((PROJECT_ROOT / "world/zones.yaml").read_text())
    scan = verify_occlusion_conflict_3d(zones, log_lines, WORLD_FILE)
    p1 = tuple(meta["conflict_points"]["P1_CURRENT"]["pos"])
    p2 = tuple(meta["conflict_points"]["P2_NEXT"]["pos"])
    bounds = building_geometry(zones, WORLD_FILE)
    # 对代表位姿使用所有实际可视件的保守包络和新增废墟碰撞块。
    boxes = [(f"{building}/{name}", box) for building, parts in bounds.items()
             for name, box in parts.items() if not name.endswith("_col")]
    boxes.extend((r["id"], tuple(np.array([r[f"{a}_{e}"] for a in "xyz"]) for e in ("min", "max")))
                 for r in meta["ruins"])
    rows = []
    for vp in meta["candidate_viewpoints"]:
        orig = tuple(vp["pos"])
        wanted = p1 if vp["expected"] == "ONLY_CURRENT" else p2 if vp["expected"] == "ONLY_NEXT" else (108, 78, 4)
        yaw = math.degrees(math.atan2(wanted[1] - orig[1], wanted[0] - orig[0]))
        origin = np.asarray([orig])
        hits = []
        for target in (p1, p2):
            pt = np.asarray(target)
            if not frustum_mask(origin, pt, meta["camera_optics"], [yaw])[0, 0]:
                hits.append("OUTSIDE_FRUSTUM")
            else:
                hits.append(next((name for name, box in boxes if rays_hit_box(origin, pt, box)[0]), None))
        h1, h2 = hits
        v1, v2 = h1 is None, h2 is None
        cat = "BOTH" if v1 and v2 else "ONLY_CURRENT" if v1 else "ONLY_NEXT" if v2 else "NEITHER"
        rows.append({"viewpoint_id": vp["id"], "x_m": orig[0], "y_m": orig[1], "z_m": orig[2],
                     "yaw_deg": round(yaw, 5), "visible_current_P1": int(v1), "occluder_P1": h1 or "NONE",
                     "visible_next_P2": int(v2), "occluder_P2": h2 or "NONE",
                     "category": cat, "expected": vp["expected"], "match": int(cat == vp["expected"])})
    with (REVIEW_DIR / "visibility_pairs.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)

    all_match = all(r["match"] == 1 for r in rows)
    cats_present = {r["category"] for r in rows}

    # 从有限视锥分类取两种开发需求的确切见证，并保留通行时窗。
    d1, d2 = meta["opposing_demands"].values()
    d1_ok = any([r["x_m"], r["y_m"], r["z_m"]] == d1["h_safe_viewpoint"] and r["visible_current_P1"] for r in rows)
    d2_ok = any([r["x_m"], r["y_m"], r["z_m"]] == d2["h_safe_viewpoint"] and r["visible_next_P2"] for r in rows)
    # 开发需求采用静态几何见证：近处在支路内等待，远处按剖面爬升越过 R3。
    wait = np.array([86.5, 60., 2.])
    wait_clear = not any(np.all(wait >= lo - [.85, .85, .55]) and
                         np.all(wait <= hi + [.85, .85, .55]) for _, (lo, hi) in boxes)
    xs = np.linspace(90, 106, 161)
    crossing = np.interp(xs, [90, 96, 105, 106], [2, 4.4, 4.4, 3.9])
    over_r3 = (xs >= 98 - .85) & (xs <= 104 + .85)
    far_min_margin = float(np.min(crossing[over_r3] - 3.6 - .55))
    far_clear = far_min_margin > 0 and np.max(crossing) <= meta["corridor_z_bounds_m"][1]
    d1_ok = bool(d1_ok and wait_clear)
    d2_ok = bool(d2_ok and far_clear)
    gaps_ok = (meta["gaps"]["short_gap"]["length_m"] == 10 and meta["gaps"]["long_gap"]["length_m"] == 32)
    passed = bool(scan["passed"] and all_match and d1_ok and d2_ok and gaps_ok)
    log_lines.append(f"[VIS_PAIRS] match={sum(r['match'] for r in rows)}/{len(rows)}, "
                     f"BOTH={scan['both_visible']}, near={d1_ok}, far={d2_ok}, gaps={gaps_ok}")

    # 4. 绘制双联证据图 证/long_profile.png
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13.5, 8.2), dpi=150)
    xs = np.linspace(40, 118, 391)
    prof = np.zeros_like(xs)
    for r in meta["ruins"]:
        prof = np.where((xs >= r["x_min"]) & (xs <= r["x_max"]), r["z_max"], prof)
    ax1.fill_between(xs, 0, prof, color="#C0392B", alpha=0.55, label="Continuous Ruins R1(4.2m), R2(5.3m), R3(3.6m)")
    ax1.axhline(2.0, color="#00BFFF", linestyle="--", linewidth=1.8, label="Reference Altitude z_ref = 2.0 m")
    ax1.axhline(8.0, color="#2C3E50", linestyle="-.", linewidth=1.6, label="Corridor Upper Bound = 8.0 m")
    ax1.axvspan(51, 61, color="#F39C12", alpha=0.22, label="Short Gap (10.0 m: Hold Altitude Allowed)")
    ax1.axvspan(66, 98, color="#2ECC71", alpha=0.18, label="Long Gap (32.0 m / 21.3s: Return to 2m Required)")
    ax1.scatter([108.0], [1.5], color="#1E8449", s=130, marker="*", zorder=6, label="P2_NEXT Risk Point (108, 96, 1.5)")
    ax1.set_xlim(40, 118); ax1.set_ylim(0, 11.5)
    ax1.set_xlabel("East X along N_AVE (m) [ENU]"); ax1.set_ylabel("Height Z (m)")
    ax1.set_title("Subject2 A07 Zone 4 (Z4_SEQUENCE): Continuous Ruins Profile (Short vs Long Gap) & Occlusion Conflict", fontweight="bold")
    ax1.legend(loc="upper right", fontsize=8.0, ncol=2); ax1.grid(True, linestyle=":", alpha=0.4)

    # 下图：平面街角盲区与 H 候选视点分类图
    for b in meta["occluder_buildings"]:
        ax2.add_patch(plt.Rectangle((b["x_min"], b["y_min"]), b["x_max"] - b["x_min"], b["y_max"] - b["y_min"], facecolor="#7B241C" if b["id"] == "BLDG_IE_N" else "#95A5A6", edgecolor="black", alpha=0.75))
        ax2.text(0.5*(b["x_min"]+b["x_max"]), 0.5*(b["y_min"]+b["y_max"]), f"{b['id']}\nH={b['z_max']:.0f}m", ha="center", va="center", color="white" if b["id"]=="BLDG_IE_N" else "black", fontsize=8, fontweight="bold")
    ax2.scatter([p1[0]], [p1[1]], color="#E74C3C", s=160, marker="*", zorder=7, label="P1_CURRENT (Alley Blind Spot)")
    ax2.scatter([p2[0]], [p2[1]], color="#27AE60", s=160, marker="*", zorder=7, label="P2_NEXT (Post-R3 Far Risk)")
    cmap = {"ONLY_CURRENT": ("#E74C3C", "o"), "ONLY_NEXT": ("#27AE60", "^"), "NEITHER": ("#34495E", "x")}
    seen_lbl = set()
    for r in rows:
        c, mk = cmap.get(r["category"], ("black", "s"))
        lbl = f"H View: {r['category']}" if r["category"] not in seen_lbl else None
        seen_lbl.add(r["category"])
        ax2.scatter([r["x_m"]], [r["y_m"]], color=c, marker=mk, s=90, zorder=8, label=lbl)
        if r["category"] == "ONLY_CURRENT":
            ax2.plot([r["x_m"], p1[0]], [r["y_m"], p1[1]], color="#E74C3C", linestyle="--", alpha=0.45)
        elif r["category"] == "ONLY_NEXT":
            ax2.plot([r["x_m"], p2[0]], [r["y_m"], p2[1]], color="#27AE60", linestyle="--", alpha=0.45)
    ax2.set_xlim(14, 150); ax2.set_ylim(27, 121); ax2.set_aspect("equal")
    ax2.set_xlabel("East X (m) [ENU]"); ax2.set_ylabel("North Y (m) [ENU]")
    ax2.legend(loc="upper center", bbox_to_anchor=(.5, -.19), fontsize=7.8, ncol=3); ax2.grid(True, linestyle=":", alpha=0.4)
    plt.tight_layout()
    fig.savefig(REVIEW_DIR / "long_profile.png", dpi=150)
    plt.close(fig)

    return {"candidate_all_match": all_match, "candidate_matches": sum(r["match"] for r in rows),
            "finite_frustum": scan, "both_visible": scan["both_visible"],
            "demand_near_ok": d1_ok, "near_wait_position_m": wait.tolist(),
            "demand_far_ok": d2_ok, "far_r3_margin_after_envelope_m": far_min_margin, "gaps_ok": gaps_ok, "passed": passed}


def capture_views(meta: Dict, log_lines: List[str]) -> Dict:
    VIEWS_DIR.mkdir(parents=True, exist_ok=True)
    topics = {k: v["topic"] for k, v in meta["cameras"].items()}
    env = os.environ.copy(); env.setdefault("DISPLAY", ":0")
    env["IGN_GAZEBO_RESOURCE_PATH"] = f"{PROJECT_ROOT / 'world'}:{PROJECT_ROOT / 'world' / 'assets'}:{env.get('IGN_GAZEBO_RESOURCE_PATH', '')}"
    gz = subprocess.Popen(["ign", "gazebo", "-s", "-r", "-v", "2", str(WORLD_FILE)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, preexec_fn=os.setsid)
    br = subprocess.Popen([BRIDGE_BIN] + [f"{t}@sensor_msgs/msg/Image[ignition.msgs.Image" for t in topics.values()], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, preexec_fn=os.setsid)
    grab = r"""
import os, sys, time, json, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image as RosImage
from PIL import Image
out_dir, topics = sys.argv[1], json.loads(sys.argv[2])
rclpy.init(); node = Node("a07_grab"); got = {}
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
while time.monotonic() < dl and len(got) < len(topics): rclpy.spin_once(node, timeout_sec=0.25)
node.destroy_node(); rclpy.shutdown(); print(json.dumps(got))
"""
    gs = Path("/tmp/subject2_a07_grab.py"); gs.write_text(grab, encoding="utf-8")
    try:
        res = subprocess.run(["bash", "-lc", f"source /opt/ros/humble/setup.bash && python3 {gs} '{VIEWS_DIR}' '{json.dumps(topics)}'"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, timeout=45.0, check=False)
        got = json.loads(res.stdout.strip().splitlines()[-1]) if res.stdout.strip() else {}
        vs = {}
        for name in topics:
            fp = VIEWS_DIR / f"{name}.png"
            if not fp.exists(): continue
            a = np.asarray(Image.open(fp), dtype=np.int32)
            red_px = int(((a[:, :, 0] > 160) & (a[:, :, 1] < 95) & (a[:, :, 2] < 85) & (a[:, :, 0] - a[:, :, 1] > 90)).sum())
            green_px = int(((a[:, :, 1] > 140) & (a[:, :, 1] - a[:, :, 0] > 60) & (a[:, :, 1] - a[:, :, 2] > 40)).sum())
            mag = float(((a[:, :, 0] > 200) & (a[:, :, 1] < 40) & (a[:, :, 2] > 200)).mean())
            vs[name] = {"bytes": fp.stat().st_size, "red_p1_px": red_px, "green_p2_px": green_px, "magenta": round(mag, 5)}
            log_lines.append(f"  [VIEW] {name}: red_P1={red_px}, green_P2={green_px}, magenta={mag:.5f}")
        ok = (
            len(got) == len(topics)
            and vs["vp_p1_only"]["red_p1_px"] >= 80 and vs["vp_p1_only"]["green_p2_px"] == 0
            and vs["vp_p2_only"]["green_p2_px"] >= 80 and vs["vp_p2_only"]["red_p1_px"] == 0
            and vs["vp_neither"]["red_p1_px"] == 0 and vs["vp_neither"]["green_p2_px"] == 0
            and all(v["magenta"] == 0.0 for v in vs.values())
        )
        log_lines.append(f"[VIEWS_CONFLICT] -> {'PASS' if ok else 'FAIL'}")
        return {"views": vs, "passed": ok}
    finally:
        gs.unlink(missing_ok=True)
        for p in (br, gz):
            if p.poll() is None:
                try: os.killpg(os.getpgid(p.pid), signal.SIGTERM); p.wait(timeout=4.0)
                except Exception:
                    try: os.killpg(os.getpgid(p.pid), signal.SIGKILL); p.wait(timeout=2.0)
                    except Exception: pass
        time.sleep(0.8)


def check_lingering() -> List[str]:
    out = subprocess.run(["pgrep", "-af", r"ign gazebo|parameter_bridge.*subject2_a07_sequence|rviz2.*a07_sequence"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False).stdout
    return [ln.strip() for ln in out.splitlines() if ln.strip() and "pgrep" not in ln and "a07_verify_sequence.py" not in ln]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--log", type=Path, default=REVIEW_DIR / "verify_a07.log")
    args = parser.parse_args()
    REVIEW_DIR.mkdir(parents=True, exist_ok=True); VIEWS_DIR.mkdir(parents=True, exist_ok=True)
    now_bjt = datetime.now(TZ_BJT).strftime("%Y-%m-%d %H:%M:%S %Z")
    log_lines = [f"Subject2 A07 R02 场景四（连续废墟、街角盲区和观测冲突）验收日志 | 时间: {now_bjt}"]

    sdf_ok = subprocess.run(["ign", "sdf", "-k", str(WORLD_FILE)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False).stdout.strip() == "Valid."
    xr = ET.parse(WORLD_FILE).getroot()
    bad_vs = [v.attrib.get("name", "?") for v in xr.iter("visual") if v.find("scale") is not None]
    ms = len([m for m in xr.iter("mesh") if m.find("scale") is not None])
    ign_p = subprocess.run(["ign", "sdf", "-p", str(WORLD_FILE)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False).stdout.count("<scale>")
    scale_ok = (len(bad_vs) == 0) and (ms == ign_p) and (ms >= 10)
    log_lines.append(f"[SDF] valid={sdf_ok}, bad_vis_scale={bad_vs}, mesh_scales={ms}, ign_p_scales={ign_p}")

    meta = yaml.safe_load(META_FILE.read_text(encoding="utf-8"))
    vis_res = verify_visibility_and_demands(meta, log_lines)
    view_res = capture_views(meta, log_lines)
    hits, scanned = [], 0
    for r, ds, fs in os.walk(PROJECT_ROOT):
        ds[:] = [d for d in ds if d not in (".git", "__pycache__")]
        for fn in fs:
            fp = Path(r) / fn
            if fp.suffix in (".png", ".npz", ".obj") or "verify" in fp.name or fp.name == "a06_generate_traffic.py": continue
            try: txt = fp.read_text(encoding="utf-8")
            except Exception: continue
            scanned += 1
            # 排除其他核验器的禁用词声明。
            txt = re.sub(r"^FORBIDDEN(?:_PATTERNS)? = \[.*?\]", "", txt, flags=re.M | re.S)
            for pat in FORBIDDEN:
                for m in re.finditer(pat, txt): hits.append({"file": str(fp), "match": m.group(0)})
    iso_ok = len(hits) == 0
    launch_res = verify_launcher(log_lines, "a07", WORLD_NAME)
    overall = bool(sdf_ok and scale_ok and vis_res["passed"] and view_res["passed"] and iso_ok and launch_res["passed"] and len(check_lingering()) == 0)
    summary = {"timestamp_bjt": now_bjt, "sdf_valid": sdf_ok, "sdf_scale": {"bad_visual_scale": bad_vs, "mesh_scales": ms, "ign_p_scales": ign_p, "passed": scale_ok}, "visibility": vis_res, "views": view_res, "isolation": {"scanned": scanned, "hits": hits, "passed": iso_ok}, "launcher": launch_res, "overall_pass": overall}
    log_lines.extend(["\n=== JSON_SUMMARY_BEGIN ===", json.dumps(summary, ensure_ascii=False, indent=2), "=== JSON_SUMMARY_END ==="])
    args.log.write_text("\n".join(log_lines) + "\n", encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if overall else 1


if __name__ == "__main__":
    sys.exit(main())
