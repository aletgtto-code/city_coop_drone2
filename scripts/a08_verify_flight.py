#!/usr/bin/env python3
"""在 Fortress 重新运行 A08，独立测制动、平滑性、包络和退出。"""
import argparse
import csv
import hashlib
import math
import os
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from a08_generate_airframe import MODEL, ROOT, SETTINGS, estimate_inertia
from a08_world import INIT, ROLES, WORLD, run_world

DT = SETTINGS["physics"]["dt"]
LIMITS = SETTINGS["limits"]
CONTROL = f"/world/{WORLD}/control"


def csv_output(path, rows):
    with path.open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def trace(directory, role):
    return np.genfromtxt(directory / f"{role}_trace.csv", delimiter=",", names=True, dtype=None,
                         encoding="utf8")


def vectors(data, names):
    return np.column_stack([data[name] for name in names])


def stop_process(process):
    """验证工具回收自己开的组；一键入口自身的退出另作带 PID 核查。"""
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def environment(build):
    env = os.environ.copy()
    env["IGN_GAZEBO_RESOURCE_PATH"] = f"{ROOT}/models/airframe:{ROOT}/world"
    env["IGN_GAZEBO_SYSTEM_PLUGIN_PATH"] = str(build)
    env["IGN_PARTITION"] = f"subject2-a08-verify-{uuid.uuid4().hex}"
    return env


def simulate(output, profile, build, seconds):
    """非交互标定跑相同物理步，改变发行速率，记录真实仿真墙钟耗时。"""
    directory = output / profile
    directory.mkdir()
    run_world(directory, profile, fast=True)
    path = directory / "open_field.sdf"
    start = time.monotonic()
    with (directory / "gazebo.log").open("w") as log:
        subprocess.run(["ign", "sdf", "-k", str(path)], env=environment(build), check=True,
                       stdout=log, stderr=subprocess.STDOUT, timeout=20)
        subprocess.run(["ign", "gazebo", "-s", "-r", "--iterations", str(round(seconds/DT)), "-v", "2",
                        str(path)], check=True, stdout=log, stderr=subprocess.STDOUT,
                       timeout=100, env=environment(build))
    (directory / "wall_time_s.txt").write_text(f"{time.monotonic()-start:.4f}\n")
    return {role: trace(directory, role) for role in ROLES}


def measurement(rows, case):
    """以减速达到 -0.08 m/s² 为响应起点，末端速度持续不足 0.05 m/s 为停止。"""
    axis = case["axis"]
    direction = int(case["sign"])
    stop = float(case["stop_s"])
    end = float(case["end_s"])
    speed = rows["v"+axis]*direction
    t = rows["t"]
    i0 = np.searchsorted(t, stop)
    i1 = np.flatnonzero((t > stop) & (t < end) & (rows["a"+axis]*direction < -.08))[0]
    candidates = np.flatnonzero((t >= t[i1]) & (t < end-.25) & (abs(speed) < .05))
    i2 = next(i for i in candidates if np.max(abs(speed[i:i+25])) < .05)
    v = speed[i0]
    delay = t[i1] - stop
    distance = (rows[axis][i2] - rows[axis][i0])*direction
    residual = max(.00001, distance - v*delay)
    return {**case, "speed_before_m_s": float(v), "response_latency_s": float(delay),
            "stop_time_s": float(t[i2]-stop), "stop_distance_m": float(distance),
            "equivalent_brake_m_s2": float(v*v/(2*residual))}


def brake_check(output, calibration, holdout):
    """初批拟合不利界；冻结后只用第二批检验。误差余量与物理表面间距分别建账。"""
    records = {}
    for name, data in (("calibration", calibration), ("holdout", holdout)):
        records[name] = []
        for role in ROLES:
            path = output / name / f"{role}_cases.csv"
            with path.open() as stream:
                records[name].extend(measurement(data[role], case) for case in csv.DictReader(stream))
    budgets = {}
    for row in records["calibration"]:
        key = (row["role"], row["axis"])
        delay, brake = budgets.get(key, (0, math.inf))
        budgets[key] = (max(delay, row["response_latency_s"]),
                        min(brake, row["equivalent_brake_m_s2"]))
    for name, observations in records.items():
        for row in observations:
            measured_delay, measured_brake = budgets[(row["role"], row["axis"])]
            delay = math.ceil((measured_delay + SETTINGS["limits"]["actuator_tau_s"])/DT)*DT
            brake = math.floor(measured_brake*.85*100)/100
            speed = float(row["command_speed_m_s"])
            path = speed*delay + speed*speed/(2*brake) + .12
            row.update(profile=name, budget_latency_s=delay, budget_brake_m_s2=brake,
                       position_error_allowance_m=.12, brake_budget_m=path,
                       static_warning_m=path+LIMITS["static_margin_m"],
                       moving_warning_m=path+LIMITS["traffic_margin_m"],
                       budget_surplus_m=path-row["stop_distance_m"])
    rows = records["calibration"] + records["holdout"]
    csv_output(output / "step_response.csv", rows)
    figure, axes = plt.subplots(1, 2, figsize=(11, 4.6), sharex=True, sharey=True)
    for role, ax in zip(ROLES, axes):
        for name, marker in (("calibration", "o"), ("holdout", "+")):
            group = [row for row in records[name] if row["role"] == role]
            ax.scatter([r["speed_before_m_s"] for r in group], [r["stop_distance_m"] for r in group],
                       s=24, marker=marker, label=name)
        group = [r for r in records["holdout"] if r["role"] == role]
        for direction in "xyz":
            index = {float(r["command_speed_m_s"]): r["brake_budget_m"] for r in group
                     if r["axis"] == direction}
            xs = sorted(index)
            ax.plot(xs, [index[x] for x in xs], ":", label=f"{direction.upper()} budget")
        ax.set(title=f"{role} / simulated braking", xlabel="Speed (m/s)", ylabel="Distance (m)")
        ax.grid(alpha=.3)
        ax.legend(fontsize=8)
    figure.tight_layout()
    figure.savefig(output / "braking.png", dpi=180)
    plt.close(figure)
    return records["holdout"]


def hull_check(output):
    """核验全部可视桨尖、四个实体转盘、倾角扫掠和惯量正定。"""
    model = ET.parse(MODEL / "model.sdf").find("model")
    radius = SETTINGS["physics"]["rotor_diameter"]/2
    farthest = 0.0
    blade_min, blade_max = math.inf, -math.inf
    for path in (MODEL / "meshes").glob("blade_*.obj"):
        vertices = np.array([[float(x) for x in row.split()[1:]] for row in path.read_text().splitlines()
                             if row.startswith("v ")])
        farthest = max(farthest, np.linalg.norm(vertices[:, :2], axis=1).max())
        blade_min = min(blade_min, vertices[:, 2].min())
        blade_max = max(blade_max, vertices[:, 2].max())
    disks = [part for part in model.find("link").findall("collision")
             if part.get("name").startswith("rotor_disk")]
    tilted_xy, tilted_z = 0.0, 0.0
    for disk in disks:
        x, y, z, _, _, _ = map(float, disk.findtext("pose").split())
        length = float(disk.findtext("geometry/cylinder/length"))
        r = float(disk.findtext("geometry/cylinder/radius"))
        span = math.hypot(x, y) + r
        extent_z = z + length/2
        tilted_xy = max(tilted_xy, math.hypot(span, extent_z))
        tilted_z = max(tilted_z, extent_z+span*math.sin(LIMITS["tilt_rad"]))
    _, center, tensor = estimate_inertia()
    moments = np.linalg.eigvalsh(tensor)
    assert min(moments) > 0 and 2*max(moments) < sum(moments)
    rotor_spacing = SETTINGS["physics"]["rotor_z"]-SETTINGS["physics"]["rear_rotor_z"]
    blade_gap = rotor_spacing-(blade_max-blade_min)
    assert len(disks) == 4 and farthest <= radius and blade_gap > .005
    assert tilted_xy <= LIMITS["hull_radius_m"] and tilted_z <= LIMITS["hull_half_height_m"]
    (output / "envelope.md").write_text(
        f"""# A08 碰撞与扫掠包络

- 四个实体圆盘覆盖正反桨叶，桨尖径向极值 {farthest:.6f} m，碰撞盘半径 {radius:.6f} m。前后旋转层的桨叶垂向净距至少 {blade_gap:.5f} m。
- 机身、机臂、机腹和脚架使用独立碰撞件。验收包络计入 {LIMITS['tilt_rad']} rad 倾角，
  旋翼圆盘保守径、高上界 {tilted_xy:.5f} m 和 {tilted_z:.5f} m，
  使用 {LIMITS['hull_radius_m']} m 半径、{LIMITS['hull_half_height_m']} m 半高的外包圆柱。
- 离线告警还应为静物、人车、双机分别保留 {LIMITS['static_margin_m']}、{LIMITS['traffic_margin_m']}、
  {LIMITS['inter_vehicle_margin_m']} m 表面余距。动态人车需额外加入相对运动余量，双机计双方制动。
- 机身质量加四片旋翼的质量共 {SETTINGS['physics']['mass']} kg；无风悬停推力
  {SETTINGS['physics']['mass']*SETTINGS['physics']['gravity']:.5f} N。
  机体重心偏置为 {center} m，主惯量 {moments} kg·m²，正定且满足惯量三角不等式。
  桨盘质量按独立旋翼刚体建模，主体惯量来自分部近似和并轴变换。
""", encoding="utf8")
    return farthest, tilted_xy, tilted_z


def flight_check(output, data, holdout):
    """从引擎状态查速度/加速度、起点、悬停、隔离与逐步积分一致性。"""
    checks = []
    for profile, vehicles in data.items():
        for role, raw in vehicles.items():
            t, xyz = raw["t"], vectors(raw, ("x", "y", "z"))
            assert len(t) > 100
            diff_t = np.diff(t)
            assert np.max(abs(diff_t-DT)) < 1e-7
            vel = vectors(raw, ("vx", "vy", "vz"))
            accel = vectors(raw, ("ax", "ay", "az"))
            resid = np.linalg.norm(np.diff(xyz, axis=0) - vel[1:]*diff_t[:, None], axis=1).max()
            v_xy = np.linalg.norm(vel[:, :2], axis=1).max()
            v_z = np.abs(vel[:, 2]).max()
            # 接地冲量单列；飞行控制加速度限值只用于离地状态。
            air = xyz[:, 2] > .14 if profile == "ground" else np.ones(len(xyz), dtype=bool)
            a_xy = np.linalg.norm(accel[air, :2], axis=1).max()
            a_z = np.abs(accel[air, 2]).max()
            contact_a = np.linalg.norm(accel[~air], axis=1).max(initial=0)
            vlim = SETTINGS["roles"][role]
            assert resid < 4e-4, (profile, role, resid)
            assert v_xy <= vlim["speed_xy"] and v_z <= vlim["speed_z"], (profile, role, v_xy, v_z)
            assert a_xy <= LIMITS["measured_accel_xy"], (profile, role, a_xy)
            assert a_z <= LIMITS["measured_accel_z"], (profile, role, a_z)
            tilt = float(np.max(np.arccos(np.clip(np.cos(raw["roll"])*np.cos(raw["pitch"]), -1, 1))))
            assert tilt < LIMITS["tilt_rad"]
            assert np.max(abs(raw["wz"])) <= LIMITS["yaw_rate_rad_s"]
            if profile in ("calibration", "holdout", "demo"):
                lo, hi = (1, 10) if role == "L" else (15, 25)
                assert xyz[:, 2].min() >= lo and xyz[:, 2].max() <= hi, (profile, role, xyz[:, 2].max())
            checks.append(dict(profile=profile, role=role, samples=len(t), max_xy_m_s=v_xy, max_z_m_s=v_z,
                               max_xy_m_s2=a_xy, max_z_m_s2=a_z, max_tilt_rad=tilt, contact_accel_m_s2=contact_a,
                               max_xyz_step_resid_m=resid,
                               min_z_m=xyz[:, 2].min(), max_z_m=xyz[:, 2].max()))
    csv_output(output / "flight_limits.csv", checks)
    demo = data["demo"]
    for role in ROLES:
        raw = demo[role]
        p = INIT[role]
        xyz = vectors(raw, ("x", "y", "z"))
        drift = np.linalg.norm(xyz[raw["t"] <= 10] - (p["x"], p["y"], p["z"]), axis=1).max()
        assert drift <= .2, (role, drift)
    high, low = demo["H"], demo["L"]
    assert np.max(abs(high["x"][high["t"] < 19] - INIT["H"]["x"])) < .01
    assert np.max(low["x"][low["t"] < 19] - INIT["L"]["x"]) > 3
    stationary = (low["t"] >= 22) & (low["t"] < 24)
    assert np.max(abs(low["vx"][stationary])) < .12 and np.max(high["vx"][stationary]) > 1
    approach = data["approach"]
    lpos = vectors(approach["L"], ("x", "y", "z"))
    hpos = vectors(approach["H"], ("x", "y", "z"))
    delta = hpos-lpos
    euclidean = np.linalg.norm(delta, axis=1)
    radius = math.hypot(LIMITS["hull_radius_m"], LIMITS["hull_half_height_m"])
    lowest = float(np.min(euclidean)-2*radius)
    assert lowest >= LIMITS["inter_vehicle_margin_m"]
    assert np.min(euclidean) < euclidean[0]-5
    assert euclidean[-1] > euclidean[0]-.12
    brake_time = 6.0
    brake_index = np.searchsorted(approach["L"]["t"], brake_time)
    warning = LIMITS["inter_vehicle_margin_m"]
    for role in ROLES:
        speed = np.linalg.norm(vectors(approach[role], ("vx", "vy", "vz"))[brake_index])
        budget = next(row for row in holdout if row["role"] == role and row["axis"] == "x")
        warning += (speed*budget["budget_latency_s"] + speed**2/(2*budget["budget_brake_m_s2"])
                    + budget["position_error_allowance_m"])
    warning_margin = float(euclidean[brake_index]-2*radius-warning)
    assert warning_margin > 0, warning_margin
    for role, raw in data["ground"].items():
        assert raw["z"].max() > 1.5 and .07 < raw["z"][-1] < .105, (role, raw["z"][-1])
    csv_output(output / "separation.csv", [dict(t=t, center_m=d, conservative_surface_m=d-2*radius)
               for t, d in zip(approach["L"]["t"], euclidean)])
    csv_output(output / "pair_brake.csv", [dict(t=brake_time, warning_budget_m=warning,
               surface_at_brake_m=euclidean[brake_index]-2*radius, warning_surplus_m=warning_margin)])
    return checks, lowest, warning_margin


def write_main_trace(output, data):
    """同一时刻合并双机实测与保守表面距，提供控制与可重复性原始证据。"""
    with (output / "flight_trace.csv").open("w") as stream:
        name = output / "demo" / "L_trace.csv"
        fields = name.read_text().splitlines()[0].split(",")
        output_csv = csv.writer(stream)
        output_csv.writerow(("role", "center_distance_m", "surface_distance_lower_bound_m", "takeover", *fields))
        envelope_radius = math.hypot(LIMITS["hull_radius_m"], LIMITS["hull_half_height_m"])
        with (output / "demo" / "L_trace.csv").open() as l, (output / "demo" / "H_trace.csv").open() as h:
            readers = [csv.DictReader(l), csv.DictReader(h)]
            for left, right in zip(*readers):
                distance = math.dist([float(left[x]) for x in "xyz"], [float(right[x]) for x in "xyz"])
                for role, row in zip(ROLES, (left, right)):
                    output_csv.writerow((role, distance, distance-2*envelope_radius,
                                         row["source"] == "hold", *(row[x] for x in fields)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--build", type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir()
    build = args.build or output / "build"
    if args.build is None:
        with (output / "build.log").open("w") as log:
            subprocess.run(["cmake", "-S", str(ROOT/"src/flight"), "-B", str(build),
                            "-DCMAKE_BUILD_TYPE=Release"], check=True, stdout=log, stderr=subprocess.STDOUT)
            subprocess.run(["cmake", "--build", str(build), "-j", "2"], check=True, stdout=log,
                           stderr=subprocess.STDOUT)
    hull_values = hull_check(output)
    data = {profile: simulate(output, profile, build, seconds)
            for profile, seconds in (("calibration", 650), ("holdout", 650), ("demo", 35),
                                     ("approach", 18), ("ground", 16))}
    # 完全重置后独立重跑整段示例，比较原始浮点遥测摘要。
    (output / "repeat").mkdir()
    simulate(output / "repeat", "demo", build, 35)
    for role in ROLES:
        hashes = [hashlib.sha256((d / f"{role}_trace.csv").read_bytes()).hexdigest()
                  for d in (output / "demo", output / "repeat/demo")]
        assert hashes[0] == hashes[1], hashes
    holdout = brake_check(output, data["calibration"], data["holdout"])
    surplus = min(row["budget_surplus_m"] for row in holdout)
    assert surplus > 0, surplus
    checks, closest, pair_margin = flight_check(output, data, holdout)
    write_main_trace(output, data)
    summary = (f"独立制动复测 {len(holdout)}/{len(holdout)} 通过，最小预算余量 {surplus:.4f} m\n"
               f"双机错层靠近保守表面净距 {closest:.4f} m，双方制动预警余量 {pair_margin:.4f} m\n"
               f"桨尖/包络径/半高上界 {hull_values}\n"
               f"连续物理采样 {sum(c['samples'] for c in checks)} 行，冷重放 SHA-256 一致\n")
    (output / "summary.txt").write_text(summary)
    print(summary, end="")


if __name__ == "__main__":
    main()
