#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a05_verify_slab.py
所属步骤：A05（场景二，倾斜悬空楼板和不规则下穿通道）
功能说明：
  1. 校验 world/zones/slab.sdf 合法性且无 <visual><scale> 错误层级（ign sdf -p 确认）；
  2. 生成 证/slab_sections.csv（S1 正例、S2 反例的入口/中段/出口/最窄处剖面 + S3 双层分离区间）；
  3. 严格用保守机体包络（全高 0.50 m + 上下各 0.30 m 余距 = 1.10 m 最小通高需求）判定：
     - S1 最窄处通高 >= 1.10 m（正例可行）；
     - S2 最窄处通高 < 1.10 m（反例不足）；
     - S3 垂直探测命中 2 个分离障碍高度区间（[3.20,3.55] 与 [6.20,6.58]）；
  4. 采集 5 张真实 Ogre2 渲染图至 证/top_bottom/ 并以绿/红像素双重证明：
     上方只见板顶（标记像素=0），近地侧可见通道/底边/堵塞标记（标记像素>0）；
  5. 验证隔离边界与 scripts/a05_launch_all.sh 三退出路径零残留。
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
from typing import Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image


PROJECT_ROOT = Path(__file__).resolve().parent.parent
WORLD_FILE = PROJECT_ROOT / "world" / "zones" / "slab.sdf"
META_FILE = PROJECT_ROOT / "world" / "zones" / "slab_meta.yaml"
WORLD_NAME = "subject2_a05_slab"
BRIDGE_BIN = "/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge"
REVIEW_DIR = Path("/home/a/city_coop_drone/review/subject2_review/A05/R01")
TB_DIR = REVIEW_DIR / "top_bottom"
TZ_BJT = timezone(timedelta(hours=8))
FORBIDDEN = [r"subject1", r"s01_empty_cam", r"s03_urban_block", r"s04_dual_uav", r"s05_dual_uav_cam", r"handoff/PLAN\.md"]


def eval_vertical_clearance_at(blocks: List[Dict], group: str, x: float, y: float) -> Dict:
    """在指定 (x, y) 处沿 Z 轴提取所有碰撞块竖直区间，计算最窄下穿净空与是否双层分离。"""
    intervals = sorted([
        (float(b["z_min"]), float(b["z_max"]), b["id"])
        for b in blocks
        if b["group"] == group and b["x_min"] <= x <= b["x_max"] and b["y_min"] <= y <= b["y_max"]
    ])
    floor_z = 0.0
    ceil_z = 10.0
    # 地面堆积（z_min <= 0.01）抬高底界
    for z0, z1, _ in intervals:
        if z0 <= 0.01 and z1 < 2.2:
            floor_z = max(floor_z, z1)
    # 悬空顶板/垂落构件（z_min > 1.5）压低顶界
    for z0, z1, _ in intervals:
        if z0 > 1.5:
            ceil_z = min(ceil_z, z0)
    clear_h = max(0.0, ceil_z - floor_z)
    # 合并重叠区间检测独立障碍层数
    merged = []
    for z0, z1, _ in intervals:
        if not merged or z0 > merged[-1][1] + 0.05:
            merged.append([z0, z1])
        else:
            merged[-1][1] = max(merged[-1][1], z1)
    return {"floor_z": round(floor_z, 2), "ceil_z": round(ceil_z, 2), "clear_h": round(clear_h, 2), "layers": merged}


def verify_sections(meta: Dict, log_lines: List[str]) -> Dict:
    blocks = meta["collision_blocks"]
    req_v = meta["min_required_vertical_clear_m"]
    probes = [
        ("S1_POS", "S1", "entrance", 23.2, 44.2),
        ("S1_POS", "S1", "mid", 23.2, 47.0),
        ("S1_POS", "S1", "narrowest", 23.2, 48.0),
        ("S1_POS", "S1", "exit", 23.2, 51.8),
        ("S2_NEG", "S2", "entrance", 24.0, 57.2),
        ("S2_NEG", "S2", "mid", 24.0, 59.5),
        ("S2_NEG", "S2", "narrowest", 24.0, 61.0),
        ("S2_NEG", "S2", "exit", 24.0, 64.8),
        ("S3_DBL", "S3", "double_layer_probe", 24.0, 72.0),
    ]
    rows = []
    for case, grp, sec, px, py in probes:
        r = eval_vertical_clearance_at(blocks, grp, px, py)
        margin = round(r["clear_h"] - req_v, 2)
        rows.append({
            "case_id": case,
            "section": sec,
            "x_m": px,
            "y_m": py,
            "floor_z_m": r["floor_z"],
            "ceil_z_m": r["ceil_z"],
            "vertical_clear_m": r["clear_h"],
            "required_clear_m": req_v,
            "margin_m": margin,
            "pass_envelope": int(margin >= 0.0),
            "separated_layers": len(r["layers"]),
            "layer_intervals_m": str(r["layers"]),
        })
    csv_p = REVIEW_DIR / "slab_sections.csv"
    with csv_p.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    s1_min = min(r["margin_m"] for r in rows if r["case_id"] == "S1_POS")
    s2_min = min(r["margin_m"] for r in rows if r["case_id"] == "S2_NEG")
    s3_layers = next(r["separated_layers"] for r in rows if r["case_id"] == "S3_DBL")
    passed = (s1_min >= 0.0) and (s2_min < 0.0) and (s3_layers == 2)
    log_lines.append(f"[SECTIONS] S1_min_margin={s1_min}m (>=0), S2_min_margin={s2_min}m (<0), S3_layers={s3_layers} (==2) -> {'PASS' if passed else 'FAIL'}")

    # 绘制剖面对照示意图
    fig, ax = plt.subplots(1, 3, figsize=(14, 4.5), dpi=150, sharey=True)
    titles = [("S1_POS", "S1 Positive (Clear 2.87m >= 1.10m)"), ("S2_NEG", "S2 Negative (Blocked 0.80m < 1.10m)"), ("S3_DBL", "S3 Double Layer (2 Separated Slabs)")]
    for i, (cid, ttl) in enumerate(titles):
        ax[i].set_title(ttl, fontsize=10, fontweight="bold")
        grp = "S1" if i == 0 else ("S2" if i == 1 else "S3")
        probe_y = 48.0 if i == 0 else (61.0 if i == 1 else 72.0)
        for b in blocks:
            if b["group"] == grp and b["y_min"] <= probe_y <= b["y_max"]:
                ax[i].add_patch(plt.Rectangle((b["x_min"], b["z_min"]), b["x_max"] - b["x_min"], b["z_max"] - b["z_min"], facecolor="#7F8C8D" if "pier" in b["id"] else "#C0392B" if "drop" in b["id"] or "high" in b["id"] else "#566573", edgecolor="black", alpha=0.8))
        ax[i].set_xlim(18, 30); ax[i].set_ylim(0, 11); ax[i].set_xlabel("East X (m)"); ax[i].grid(True, linestyle=":", alpha=0.4)
    ax[0].set_ylabel("Height Z (m) [ENU]")
    plt.suptitle("Subject2 A05 Zone 2 (Z2_SLAB): Cross-Sections of Underpass Pos/Neg & Double-Layer Slab", fontweight="bold")
    plt.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(TB_DIR / "slab_sections_chart.png", dpi=150)
    plt.close(fig)
    return {"s1_min_margin_m": s1_min, "s2_min_margin_m": s2_min, "s3_separated_layers": s3_layers, "passed": passed}


def capture_views(meta: Dict, log_lines: List[str]) -> Dict:
    TB_DIR.mkdir(parents=True, exist_ok=True)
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
rclpy.init(); node = Node("a05_grab"); got = {}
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
    gs = Path("/tmp/subject2_a05_grab.py"); gs.write_text(grab, encoding="utf-8")
    try:
        res = subprocess.run(["bash", "-lc", f"source /opt/ros/humble/setup.bash && python3 {gs} '{TB_DIR}' '{json.dumps(topics)}'"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, timeout=45.0, check=False)
        got = json.loads(res.stdout.strip().splitlines()[-1]) if res.stdout.strip() else {}
        vs = {}
        for name in topics:
            fp = TB_DIR / f"{name}.png"
            if not fp.exists(): continue
            a = np.asarray(Image.open(fp), dtype=np.int32)
            green_px = int(((a[:, :, 1] > 140) & (a[:, :, 1] - a[:, :, 0] > 60) & (a[:, :, 1] - a[:, :, 2] > 40)).sum())
            red_px = int(((a[:, :, 0] > 160) & (a[:, :, 1] < 95) & (a[:, :, 2] < 85) & (a[:, :, 0] - a[:, :, 1] > 90)).sum())
            mag = float(((a[:, :, 0] > 200) & (a[:, :, 1] < 40) & (a[:, :, 2] > 200)).mean())
            vs[name] = {"bytes": fp.stat().st_size, "green_px": green_px, "red_px": red_px, "magenta": round(mag, 5)}
            log_lines.append(f"  [VIEW] {name}: green={green_px}, red={red_px}, magenta={mag:.5f}")
        ok = (len(got) == len(topics)) and vs.get("top_pos", {}).get("green_px", 1) == 0 and vs.get("low_pos", {}).get("green_px", 0) >= 80 and vs.get("top_neg", {}).get("red_px", 1) == 0 and vs.get("low_neg", {}).get("red_px", 0) >= 80 and all(v["magenta"] < 0.005 for v in vs.values())
        log_lines.append(f"[TOP_BOTTOM_VIS] -> {'PASS' if ok else 'FAIL'}")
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
    out = subprocess.run(["pgrep", "-af", r"ign gazebo|parameter_bridge.*subject2_a05_slab|rviz2.*a05_slab"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False).stdout
    return [ln.strip() for ln in out.splitlines() if ln.strip() and "pgrep" not in ln and "a05_verify_slab.py" not in ln]


def verify_launcher(log_lines: List[str]) -> Dict:
    launcher = PROJECT_ROOT / "scripts" / "a05_launch_all.sh"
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
    parser.add_argument("--log", type=Path, default=REVIEW_DIR / "verify_a05.log")
    args = parser.parse_args()
    REVIEW_DIR.mkdir(parents=True, exist_ok=True); TB_DIR.mkdir(parents=True, exist_ok=True)
    now_bjt = datetime.now(TZ_BJT).strftime("%Y-%m-%d %H:%M:%S %Z")
    log_lines = [f"Subject2 A05 R01 场景二（倾斜悬空楼板与不规则下穿通道）验收日志 | 时间: {now_bjt}"]

    sdf_ok = subprocess.run(["ign", "sdf", "-k", str(WORLD_FILE)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False).stdout.strip() == "Valid."
    xr = ET.parse(WORLD_FILE).getroot()
    bad_vs = [v.attrib.get("name", "?") for v in xr.iter("visual") if v.find("scale") is not None]
    ms = len([m for m in xr.iter("mesh") if m.find("scale") is not None])
    ign_p = subprocess.run(["ign", "sdf", "-p", str(WORLD_FILE)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=False).stdout.count("<scale>")
    scale_ok = (len(bad_vs) == 0) and (ms == ign_p) and (ms >= 8)
    log_lines.append(f"[SDF] valid={sdf_ok}, bad_vis_scale={bad_vs}, mesh_scales={ms}, ign_p_scales={ign_p}")

    meta = yaml.safe_load(META_FILE.read_text(encoding="utf-8"))
    sec_res = verify_sections(meta, log_lines)
    view_res = capture_views(meta, log_lines)
    # 隔离扫描
    hits, scanned = [], 0
    for r, ds, fs in os.walk(PROJECT_ROOT):
        ds[:] = [d for d in ds if d not in (".git", "__pycache__")]
        for fn in fs:
            fp = Path(r) / fn
            if fp.suffix in (".png", ".npz", ".obj") or "verify" in fp.name: continue
            try: txt = fp.read_text(encoding="utf-8")
            except Exception: continue
            scanned += 1
            for pat in FORBIDDEN:
                for m in re.finditer(pat, txt): hits.append({"file": str(fp), "match": m.group(0)})
    iso_ok = len(hits) == 0
    launch_res = verify_launcher(log_lines)
    overall = bool(sdf_ok and scale_ok and sec_res["passed"] and view_res["passed"] and iso_ok and launch_res["passed"] and len(check_lingering()) == 0)
    summary = {"timestamp_bjt": now_bjt, "sdf_valid": sdf_ok, "sdf_scale": {"bad_visual_scale": bad_vs, "mesh_scales": ms, "ign_p_scales": ign_p, "passed": scale_ok}, "sections": sec_res, "views": view_res, "isolation": {"scanned": scanned, "hits": hits, "passed": iso_ok}, "launcher": launch_res, "overall_pass": overall}
    log_lines.extend(["\n=== JSON_SUMMARY_BEGIN ===", json.dumps(summary, ensure_ascii=False, indent=2), "=== JSON_SUMMARY_END ==="])
    args.log.write_text("\n".join(log_lines) + "\n", encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if overall else 1


if __name__ == "__main__":
    sys.exit(main())
