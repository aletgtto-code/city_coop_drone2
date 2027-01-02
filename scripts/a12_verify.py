#!/usr/bin/env python3
"""冷启、整街物理回放与完整 RGB-D 录制。各任务使用全新 Gazebo 和 ROS 名空间。"""
import argparse
from collections import Counter
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml

import a08_verify_interfaces as ui
from a08_verify_flight import environment, stop_process, trace
from a11_verify import check_case, output_csv, save_seams
from a12_release import CURRICULUM, RELEASE, ROOT, TASKS, WITNESSES, WORLD, instantiate, verify_release, witness

ui.WORLD = WORLD
ui.CONTROL = f"/world/{WORLD}/control"


class GpuSample:
    """采样各设备已用显存，保留本底和设备绝对峰值，不推算单进程占用。"""
    def __init__(self):
        self.history = []
        self.done = threading.Event()
        self.baseline = self.sample()
        self.worker = threading.Thread(target=self.poll, daemon=True)
        self.worker.start()

    @staticmethod
    def sample():
        result = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                                text=True, capture_output=True, timeout=12, check=True)
        return max(int(line) for line in result.stdout.splitlines())

    def poll(self):
        while not self.done.is_set():
            # 显存采样短暂超时时保留其余有效点，避免提前结束观测。
            try:
                self.history.append((time.monotonic(), self.sample()))
            except subprocess.TimeoutExpired:
                pass
            self.done.wait(.35)

    def close(self):
        self.done.set()
        self.worker.join(timeout=4)


def native(root, build):
    """对冻结父世界及每个切片重跑完整脚本，用实际求解器轨迹核验边界。"""
    rows, gates, views = [], [], []
    for key, configuration in TASKS.items():
        case = WITNESSES.get(key, key)
        run = root / case
        path = instantiate(run, key, fast=True)
        mission = json.loads((run / "mission.json").read_text())
        seconds = float(mission["stop_s"])
        started = time.monotonic()
        env = environment(build)
        with (run / "gazebo.log").open("w") as log:
            subprocess.run(["ign", "gazebo", "-s", "-r", "--iterations", str(round(seconds/.01)),
                            "-v", "2", str(path)], stdout=log, stderr=subprocess.STDOUT,
                           env=env, timeout=300, check=True)
        row, gate, blocked, sight, failures = check_case(
            run, case, reference=witness(key), events=configuration["events"])
        assert not failures, (key, failures)
        rows.append(dict(task=key, elapsed_s=time.monotonic()-started, **row))
        gates.extend(gate)
        views.extend(sight)
        print(key, row["status"], row["L_clock_end_s"], flush=True)
    output_csv(root / "witness.csv", rows)
    output_csv(root / "gates.csv", gates)
    output_csv(root / "viewpoint_turns.csv", views)
    save_seams(root)
    with (root / "seams_precheck.csv").open() as stream:
        seams = list(csv.DictReader(stream))
    full = root / "l5_development"
    mission = json.loads((full / "mission.json").read_text())
    world = ET.parse(full / "witness_world.sdf").find("world")
    models = Counter(model.get("name") for model in world.findall("model"))
    assert all(models[name] == 1 for name in mission["events"])
    full_gates = [gate for gate in gates if gate["case"] == "l5_development"]
    assert all(first["t_s"] < second["t_s"] for first,second in zip(full_gates,full_gates[1:]))
    for row in seams:
        when = float(row["t_s"])
        previous = [gate["gate"] for gate in full_gates if gate["t_s"] <= when]
        following = [gate["gate"] for gate in full_gates if gate["t_s"] > when]
        row.update(run_id=mission["run_id"], event_models="ped_cross|ped_pause|traffic_vehicle",
                   previous_gate=previous[-1] if previous else "start",
                   next_gate=following[0] if following else "finish",
                   event_duplicates=0,message_age="N/A",map="N/A",safety_layer="N/A",policy_memory="N/A")
    output_csv(root / "seams.csv", seams)


def clock_from_file(run):
    """从真实 DART 输出读时钟，避免轮询传输层干扰实时吞吐。"""
    path = run / "L_trace.csv"
    if not path.is_file():
        return 0.
    with path.open("rb") as stream:
        end = stream.seek(0, os.SEEK_END)
        stream.seek(max(0, end-2048))
        for line in reversed(stream.read().splitlines()[:-1]):
            try:
                return float(line.split(b",", 2)[1])
            except (IndexError, ValueError):
                continue
    return 0.


def stamps_from_capture(run, nominal):
    path = run / "views" / f"{nominal:.2f}" / "capture.json"
    try:
        return json.loads(path.read_text())
    except (FileNotFoundError,json.JSONDecodeError):
        return None


def validate_frames(run, interval_end):
    """按期望的 10 Hz 时间网格统计缺帧，避免只以收到的帧作分母。"""
    with (run / "sync_frames.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    hit = Counter((int(row["stamp_ns"]), row["status"]) for row in rows)
    eligible = round(min(interval_end, clock_from_file(run)) * 10)
    matched = sum(hit[(index * 100_000_000, "paired")] > 0 for index in range(1, eligible + 1))
    assert eligible and matched
    return eligible, matched, sum(row["status"] == "incomplete" for row in rows)


def use_environment(build):
    env = environment(build)
    env["QT_QPA_PLATFORM"] = "xcb"
    return env


def interactive(run, key, build, mode):
    """真实入口测停钟、资源和退出。汲取同次进程的窗口与第一组相机原始帧。"""
    env = use_environment(build)
    options = ["--headless"] if mode != "gui" else []
    argv = ["bash", str(ROOT / "scripts/a12_launch_all.sh"), "--task", key, "--evidence",
            "--output", str(run), *options]
    created = time.monotonic()
    gpu = GpuSample() if mode == "reset" else None
    with run.with_suffix(".console.txt").open("w") as console:
        process = ui.launch(argv, env, stdin=subprocess.PIPE, stdout=console, stderr=subprocess.STDOUT)
        try:
            def status():
                message = run.with_suffix(".console.txt").read_text(errors="replace")
                if process.poll() is not None:
                    raise RuntimeError(message)
                return message

            def send(letter):
                process.stdin.write(letter)
                process.stdin.flush()

            ui.until(lambda: "仿真保持暂停" in status(), timeout=75)
            ready = time.monotonic()
            before = ui.sim_seconds(env)
            before_cache = len((run / "sync_frames.csv").read_text().splitlines()) if (
                run / "sync_frames.csv").is_file() else 0
            assert before == 0 and before_cache <= 1
            assert not (run/"views").exists()
            mission = json.loads((run / "mission.json").read_text())
            apps = {}
            if mode == "gui":
                def visible():
                    windows = ui.windows(ui.process_groups(run / "process_groups.csv"), env)
                    return windows if {"gazebo", "rviz"} <= windows.keys() else None
                apps = ui.until(visible, timeout=25)
                for name, window in apps.items():
                    try:
                        ui.capture_window(window, run / f"{name}_before_y.png", env)
                    except AssertionError:
                        # XWD 非真彩时保留窗口编号，机载证据仍由 Ogre2 采集。
                        (run / f"{name}_before_y_x11.txt").write_text(window)
            send(b"n\n")
            ui.until(lambda: "仍暂停" in status())
            assert ui.sim_seconds(env) == 0
            started = time.monotonic()
            send(b"y\n")
            deadline = mission["stop_s"] + .10 if mode == "video" else 3.25

            def advanced():
                status()
                clock = clock_from_file(run)
                return clock if clock >= deadline and stamps_from_capture(run, 1.) else None

            after = ui.until(advanced, timeout=1000 if mode == "video" else 35)
            active_wall = time.monotonic() - started
            for name, window in apps.items():
                try:
                    ui.capture_window(window, run / f"{name}_after_y.png", env)
                except AssertionError:
                    (run / f"{name}_after_y_x11.txt").write_text(window)
            if mode == "reset":
                send(b"q\n")
                code = process.wait(timeout=25)
                assert code == 0
            else:
                process.send_signal(signal.SIGINT)
                code = process.wait(timeout=25)
                assert code == 130, code
            groups = ui.process_groups(run / "process_groups.csv")
            ui.until(lambda: ui.count_remaining(groups) == 0, timeout=8)
            capture = stamps_from_capture(run, 1.)
            stamp = capture["stamp_ns"]
            for role in ("L", "H"):
                assert all(capture[role][field] == stamp for field in
                           ("rgb_stamp_ns", "depth_stamp_ns", "pose_stamp_ns"))
                rows = trace(run, role)
                assert rows["t"][0] <= .010001 and np.all(rows["epoch"] == 0)
                position = np.array([rows[axis][0] for axis in "xyz"])
                assert np.max(np.abs(position-np.asarray(mission["initial"][role][:3]))) < .0001
            expected, frames, incomplete = validate_frames(run, 3. if mode != "video" else deadline-.15)
            if gpu:
                gpu.close()
                assert gpu.history
                output_csv(run / "gpu_samples.csv",
                           [dict(wall_s=t-created, gpu_used_mib=value) for t, value in gpu.history])
            return dict(task=key, mode=mode, parent_sha256=mission["parent_sha256"],
                        reset_wall_s=ready-created, clock_before_y_s=before, cache_before_y=0,
                        first_rgbd_s=stamp/1e9, sim_s=after, active_wall_s=active_wall,
                        wall_s_per_sim_s=active_wall/after, expected_rgbd_groups=expected,
                        paired_rgbd_groups=frames, missing_rgbd_groups=expected-frames,
                        incomplete_all=incomplete, event_model_count=len(mission["events"]),
                        event_offset_s=mission["traffic_offset_s"], gpu_baseline_mib=gpu.baseline if gpu else "",
                        gpu_peak_mib=max(value for _, value in gpu.history) if gpu else "",
                        exit_code=code, process_groups_remaining=0,
                        ign_partition=(run/"ign_partition").read_text().strip())
        finally:
            if gpu:
                gpu.close()
            stop_process(process)


def resets(root, build, *, resume=False):
    """连续跨档且每次都释放上一轮世界、图像缓存、事件时钟和旧命名空间。"""
    config = yaml.safe_load(CURRICULUM.read_text())
    plan = config["reset_sequence"]
    assert len(plan) >= 11 and all(a != b for a, b in zip(plan, plan[1:]))
    rows = []
    if resume:
        # 保留已完整结束的同父世界结果；中断的下一轮必须冷启补测。
        with (root/"reset.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        assert [row["task"] for row in rows] == plan[:len(rows)]
        assert all(row["parent_sha256"] == verify_release() and row["process_groups_remaining"] == "0"
                   and row["missing_rgbd_groups"] == "0" for row in rows)
    for index, key in enumerate(plan, start=1):
        if index <= len(rows):
            continue
        row = interactive(root / f"{index:02}_{key}", key, build, "reset")
        row = dict(launch=index, previous_task=plan[index-2] if index > 1 else "", **row)
        assert row["ign_partition"] not in {r["ign_partition"] for r in rows}
        assert row["parent_sha256"] == verify_release()
        rows.append(row)
        output_csv(root / "reset.csv", rows)
        print(row, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--mode", choices=("native", "reset", "video", "gui"), required=True)
    parser.add_argument("--resume", action="store_true", help="保留该轮已完成的跨档复位采证")
    parser.add_argument("--build", type=Path, default=Path.home()/".cache/subject2/a08-flight")
    args = parser.parse_args()
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=args.mode == "reset" and args.resume)
    if args.mode == "native":
        native(root, args.build)
    elif args.mode == "reset":
        resets(root, args.build, resume=args.resume)
    else:
        row = interactive(root / "full", "full", args.build, args.mode)
        output_csv(root / f"{args.mode}_checks.csv", [row])
        print(row, flush=True)


if __name__ == "__main__":
    main()
