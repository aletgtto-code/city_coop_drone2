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
REVIEW_DIR = Path("/home/a/city_coop_drone/review/subject2_review/A07/R01")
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


def verify_visibility_and_demands(meta: Dict, log_lines: List[str]) -> Dict:
    solids = meta["occluder_buildings"] + meta["ruins"]
    p1 = tuple(meta["conflict_points"]["P1_CURRENT"]["pos"])
    p2 = tuple(meta["conflict_points"]["P2_NEXT"]["pos"])

    # 1. 候选视点分类表 -> 证/visibility_pairs.csv
    rows = []
    for vp in meta["candidate_viewpoints"]:
        orig = tuple(vp["pos"])
        h1 = first_occluder(orig, p1, solids)
        h2 = first_occluder(orig, p2, solids)
        v1, v2 = (h1 is None), (h2 is None)
        cat = "BOTH" if (v1 and v2) else ("ONLY_CURRENT" if v1 else ("ONLY_NEXT" if v2 else "NEITHER"))
        rows.append({
            "viewpoint_id": vp["id"], "x_m": orig[0], "y_m": orig[1], "z_m": orig[2],
            "visible_current_P1": int(v1), "occluder_P1": h1 or "NONE",
            "visible_next_P2": int(v2), "occluder_P2": h2 or "NONE",
            "category": cat, "expected": vp["expected"], "match": int(cat == vp["expected"]),
        })
    with (REVIEW_DIR / "visibility_pairs.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)

    all_match = all(r["match"] == 1 for r in rows)
    cats_present = {r["category"] for r in rows}

    # 2. H 合法高度带密集网格穷举（Z∈[15,25], X∈[40,140], Y∈[30,116], 距建筑外扩 2m）
    both_cnt, only1, only2, neither, total = 0, 0, 0, 0, 0
    for z in np.linspace(15.0, 25.0, 6):
        for x in np.arange(40.0, 140.1, 4.0):
            for y in np.arange(30.0, 116.1, 4.0):
                inside = any((b["x_min"] - 2 <= x <= b["x_max"] + 2 and b["y_min"] - 2 <= y <= b["y_max"] + 2 and z <= b["z_max"] + 2) for b in meta["occluder_buildings"])
                if inside: continue
                total += 1
                v1 = first_occluder((float(x), float(y), float(z)), p1, solids) is None
                v2 = first_occluder((float(x), float(y), float(z)), p2, solids) is None
                if v1 and v2: both_cnt += 1
                elif v1: only1 += 1
                elif v2: only2 += 1
                else: neither += 1

    # 3. 两种相反需求独立确定性重放安全解验证
    d1 = meta["opposing_demands"]["DEMAND_RECHECK_NEAR"]
    d2 = meta["opposing_demands"]["DEMAND_LOOKAHEAD_FAR"]
    d1_ok = first_occluder(tuple(d1["h_safe_viewpoint"]), p1, solids) is None
    d2_ok = first_occluder(tuple(d2["h_safe_viewpoint"]), p2, solids) is None
    # 校验两种间隔明确存在
    short_len = meta["gaps"]["short_gap"]["length_m"]
    long_len = meta["gaps"]["long_gap"]["length_m"]
    gaps_ok = (short_len <= 12.0) and (long_len >= 25.0) and (meta["gaps"]["long_gap"]["duration_at_vnom_s"] >= 15.0)

    passed = bool(all_match and {"ONLY_CURRENT", "ONLY_NEXT", "NEITHER"}.issubset(cats_present) and both_cnt == 0 and d1_ok and d2_ok and gaps_ok)
    log_lines.append(f"[VIS_PAIRS] all_match={all_match}, total_H={total}, onlyP1={only1}, onlyP2={only2}, BOTH={both_cnt}, neither={neither}, d1_ok={d1_ok}, d2_ok={d2_ok}, gaps_ok={gaps_ok} -> {'PASS' if passed else 'FAIL'}")

    # 4. 绘制双联证据图 证/long_profile.png
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13.5, 8.2), dpi=150)
    xs = np.linspace(40, 118, 391)
    prof = np.zeros_like(xs)
    for r in meta["ruins"]:
        prof = np.where((xs >= r["x_min"]) & (xs <= r["x_max"]), r["z_max"], prof)
    ax1.fill_between(xs, 0, prof, color="#C0392B", alpha=0.55, label="Continuous Ruins R1(4.2m), R2(5.3m), R3(3.6m)")
    ax1.axhline(2.0, color="#00BFFF", linestyle="--", linewidth=1.8, label="Reference Altitude z_ref = 2.0 m")
    ax1.axhline(10.0, color="#2C3E50", linestyle="-.", linewidth=1.6, label="Corridor Upper Bound = 10.0 m")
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
        c, mk = cmap[r["category"]]
        lbl = f"H View: {r['category']}" if r["category"] not in seen_lbl else None
        seen_lbl.add(r["category"])
        ax2.scatter([r["x_m"]], [r["y_m"]], color=c, marker=mk, s=90, zorder=8, label=lbl)
        if r["category"] == "ONLY_CURRENT":
            ax2.plot([r["x_m"], p1[0]], [r["y_m"], p1[1]], color="#E74C3C", linestyle="--", alpha=0.45)
        elif r["category"] == "ONLY_NEXT":
            ax2.plot([r["x_m"], p2[0]], [r["y_m"], p2[1]], color="#27AE60", linestyle="--", alpha=0.45)
    ax2.set_xlim(30, 140); ax2.set_ylim(28, 114); ax2.set_aspect("equal")
    ax2.set_xlabel("East X (m) [ENU]"); ax2.set_ylabel("North Y (m) [ENU]")
    ax2.legend(loc="lower left", fontsize=7.8, ncol=2); ax2.grid(True, linestyle=":", alpha=0.4)
    plt.tight_layout()
    fig.savefig(REVIEW_DIR / "long_profile.png", dpi=150)
    plt.close(fig)

    return {"candidate_all_match": all_match, "grid_total_legal_h": total, "only_p1": only1, "only_p2": only2, "both_visible": both_cnt, "neither": neither, "demand_near_ok": d1_ok, "demand_far_ok": d2_ok, "gaps_ok": gaps_ok, "passed": passed}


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
            and all(v["magenta"] < 0.005 for v in vs.values())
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


def verify_launcher(log_lines: List[str]) -> Dict:
    launcher = PROJECT_ROOT / "scripts" / "a07_launch_all.sh"
    ctrl = f"/world/{WORLD_NAME}/control"
    def ws(p):
        dl = time.monotonic() + 20.0
        while time.monotonic() < dl:
            if p.poll() is not None: return False
            if ctrl in subprocess.run(["ign", "service", "-l"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=3.0, check=False).stdout: return True
            time.sleep(0.3)
        return False
    def rc():
        try: out = subprocess.run(["ign", "topic", "-e", "-n", "1", "-t", f"/world/{WORLD_NAME}/clock"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=2.0, check=False).stdout
        except subprocess.TimeoutExpired: return None
        m = re.search(r"sim\s*\{([^}]*)\}", out or "", flags=re.DOTALL)
        if not m: return None
        sm = re.search(r"\bsec:\s*(-?\d+)", m.group(1)); nm = re.search(r"\bnsec:\s*(-?\d+)", m.group(1))
        return float(int(sm.group(1)) if sm else 0) + float(int(nm.group(1)) if nm else 0) * 1e-9

    p1 = subprocess.Popen(["bash", str(launcher), "--headless"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    r1 = {"passed": False}
    try:
        if ws(p1) and p1.stdin:
            time.sleep(1.2); p1.stdin.write("n\n"); p1.stdin.flush(); time.sleep(0.8); t0 = rc()
            p1.stdin.write("y\n"); p1.stdin.flush(); time.sleep(1.5); t1 = rc()
            p1.send_signal(signal.SIGINT); ec = p1.wait(timeout=12.0); time.sleep(0.8); l1 = check_lingering()
            r1 = {"clock_before_y": 0.0 if t0 is None else round(t0, 3), "clock_after_y": None if t1 is None else round(t1, 3), "exit_code": ec, "lingering": l1, "passed": bool(((t0 is None) or t0 <= 0.01) and (t1 is not None and t1 >= 0.3) and len(l1) == 0)}
    finally:
        if p1.poll() is None: p1.kill(); p1.wait(timeout=3.0)
    p2 = subprocess.Popen(["bash", str(launcher), "--headless"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    r2 = {"passed": False}
    try:
        if ws(p2) and p2.stdin:
            time.sleep(1.2); p2.stdin.write("q\n"); p2.stdin.flush(); ec2 = p2.wait(timeout=12.0); time.sleep(0.8); l2 = check_lingering()
            r2 = {"exit_code": ec2, "lingering": l2, "passed": bool(ec2 == 0 and len(l2) == 0)}
    finally:
        if p2.poll() is None: p2.kill(); p2.wait(timeout=3.0)
    p3 = subprocess.run(["bash", str(launcher), "--headless", "--auto-start", "--duration", "2"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=35.0, check=False)
    time.sleep(0.8); l3 = check_lingering()
    r3 = {"exit_code": p3.returncode, "lingering": l3, "passed": bool(p3.returncode == 0 and len(l3) == 0)}
    log_lines.append(f"[LAUNCHER] P1={r1} | P2={r2} | P3={r3}")
    return {"path1_y_sigint": r1, "path2_q_exit": r2, "path3_duration_exit": r3, "passed": bool(r1["passed"] and r2["passed"] and r3["passed"])}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--log", type=Path, default=REVIEW_DIR / "verify_a07.log")
    args = parser.parse_args()
    REVIEW_DIR.mkdir(parents=True, exist_ok=True); VIEWS_DIR.mkdir(parents=True, exist_ok=True)
    now_bjt = datetime.now(TZ_BJT).strftime("%Y-%m-%d %H:%M:%S %Z")
    log_lines = [f"Subject2 A07 R01 场景四（连续废墟、街角盲区和观测冲突）验收日志 | 时间: {now_bjt}"]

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
            for pat in FORBIDDEN:
                for m in re.finditer(pat, txt): hits.append({"file": str(fp), "match": m.group(0)})
    iso_ok = len(hits) == 0
    launch_res = verify_launcher(log_lines)
    overall = bool(sdf_ok and scale_ok and vis_res["passed"] and view_res["passed"] and iso_ok and launch_res["passed"] and len(check_lingering()) == 0)
    summary = {"timestamp_bjt": now_bjt, "sdf_valid": sdf_ok, "sdf_scale": {"bad_visual_scale": bad_vs, "mesh_scales": ms, "ign_p_scales": ign_p, "passed": scale_ok}, "visibility": vis_res, "views": view_res, "isolation": {"scanned": scanned, "hits": hits, "passed": iso_ok}, "launcher": launch_res, "overall_pass": overall}
    log_lines.extend(["\n=== JSON_SUMMARY_BEGIN ===", json.dumps(summary, ensure_ascii=False, indent=2), "=== JSON_SUMMARY_END ==="])
    args.log.write_text("\n".join(log_lines) + "\n", encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if overall else 1


if __name__ == "__main__":
    sys.exit(main())
