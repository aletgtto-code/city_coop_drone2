#!/usr/bin/env python3
"""顺序执行同一套机载相机采证，独立检查默认暂停和会话退出。"""
import argparse
import csv
import os
from pathlib import Path
import signal
import subprocess
import time

import a08_verify_interfaces as ui
from a08_verify_flight import csv_output, environment, stop_process
from a09_world import ROOT, SAMPLES, WORLD

ui.WORLD = WORLD


def read_if_present(path):
    return path.read_text(errors="replace") if path.exists() else ""


def acquire(root,zone,gui,*,aligned_collisions=False):
    """两种方式均从暂停态启动；采证取按键之后的物理时刻。"""
    directory=root/zone
    env=environment(Path.home()/".cache/subject2/a08-flight")
    env["QT_QPA_PLATFORM"]="xcb"
    command=["bash",str(ROOT/"scripts/a09_launch_all.sh"),"--zone",zone,
             "--evidence","--output",str(directory)]
    if not gui:
        command.append("--headless")
    if aligned_collisions:
        command.append("--aligned-collisions")
    console=root/f"{zone}_console.txt"
    with console.open("w") as stream:
        proc=ui.launch(command,env,stdin=subprocess.PIPE,stdout=stream,stderr=subprocess.STDOUT)
        try:
            def waiting():
                value=read_if_present(console)
                if proc.poll() is not None:
                    raise RuntimeError(value)
                return "仿真保持暂停" in value
            ui.until(waiting,timeout=70)
            apps={}
            if gui and zone=="z1":
                def window_ready():
                    found=ui.windows(ui.process_groups(directory/"process_groups.csv"),env)
                    return found if {"gazebo","rviz"}<=found.keys() else None
                apps=ui.until(window_ready,timeout=20)
            proc.stdin.write(b"n\n")
            proc.stdin.flush()
            ui.until(lambda: "仍暂停" in read_if_present(console))
            before=ui.sim_seconds(env)
            assert before==0, before
            # 某些 X11 可视格式不是 XWD 真彩，仍以进程组确认双窗并保留机载原图。
            def desktop_capture(label):
                for app, window in apps.items():
                    try:
                        ui.capture_window(window, directory/f"{app}_{label}.png", env)
                    except (AssertionError, subprocess.SubprocessError) as error:
                        (directory/f"{app}_{label}_x11.txt").write_text(f"窗口 {window}；XWD 截图不可用：{error!r}\n")
            desktop_capture("before_y")
            proc.stdin.write(b"y\n")
            proc.stdin.flush()

            def evidence_ready():
                if proc.poll() is not None:
                    raise RuntimeError(read_if_present(console)+read_if_present(directory/"viz.log"))
                return all((directory/"views"/f"{t:.2f}"/"capture.json").is_file() for t in SAMPLES[zone])
            ui.until(evidence_ready,timeout=42)
            after=ui.sim_seconds(env)
            assert after>=max(SAMPLES[zone]),(after,SAMPLES[zone])
            desktop_capture("after_y")
            # 用一条自然退出和一条仅发送给启动器 SIGINT 的路径验证回收。
            if zone=="z1":
                proc.send_signal(signal.SIGINT)
                assert proc.wait(timeout=15)==130
            else:
                proc.stdin.write(b"q\n")
                proc.stdin.flush()
                assert proc.wait(timeout=15)==0
            groups=ui.process_groups(directory/"process_groups.csv")
            remaining=ui.count_remaining(groups)
            assert remaining==0,groups
            return dict(zone=zone,mode="gui" if gui else "egl",paused_s=before,
                        active_s=after,exit_code=proc.returncode,remaining=remaining)
        finally:
            stop_process(proc)


def exit_matrix(launcher, output, *, extra=()):
    """使用实窗、独立 Gazebo 分区及仿真时钟验证四种交互退出。"""
    output.mkdir(parents=True, exist_ok=True)
    records = []
    for profile in ("sigint", "paused_q", "running_q", "duration"):
        dest = output / profile
        env = environment(Path.home()/".cache/subject2/a08-flight")
        env["QT_QPA_PLATFORM"] = "xcb"
        flags = ("--auto-start", "--duration", "2") if profile == "duration" else ()
        console = output / f"{profile}.log"
        with console.open("w") as stream:
            proc = ui.launch(["bash", str(launcher), *extra, "--output", str(dest), *flags],
                             env, stdin=subprocess.PIPE, stdout=stream, stderr=subprocess.STDOUT)
            try:
                def wait_for(text):
                    def ready():
                        log = read_if_present(console)
                        if proc.poll() is not None:
                            raise RuntimeError(log)
                        return text in log
                    return ui.until(ready, timeout=70)

                def send(key):
                    proc.stdin.write(key + b"\n")
                    proc.stdin.flush()

                paused = advanced = None
                windows = {}
                if profile != "duration":
                    wait_for("仿真保持暂停")
                    def live_windows():
                        result = ui.windows(ui.process_groups(dest/"process_groups.csv"), env)
                        return result if {"gazebo", "rviz"} <= result.keys() else None
                    windows = ui.until(live_windows, timeout=20)
                    paused = ui.sim_seconds(env)
                    assert paused == 0
                    if profile == "paused_q":
                        send(b"q")
                    else:
                        send(b"y")
                        wait_for("仿真已开始")
                        advanced = ui.until(lambda: val if (val := ui.sim_seconds(env)) > .1 else None)
                        if profile == "sigint":
                            proc.send_signal(signal.SIGINT)
                        else:
                            send(b"q")
                code = proc.wait(timeout=45)
                groups = ui.process_groups(dest/"process_groups.csv")
                remains = ui.count_remaining(groups)
                assert code == (130 if profile == "sigint" else 0) and remains == 0
                records.append(dict(profile=profile, clock_before_y_s=paused, clock_after_y_s=advanced,
                                    exit_code=code, remaining=remains, windows=str(windows)))
            finally:
                stop_process(proc)
    csv_output(output/"four_exits.csv", records)
    return records


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--mode",choices=("gui","egl","exits"),required=True)
    parser.add_argument("--aligned-collisions",action="store_true",help="在 A09 相机下重放 A10 碰撞层")
    parser.add_argument("--zones",nargs="+",choices=SAMPLES,default=tuple(SAMPLES))
    args=parser.parse_args()
    root=args.output.resolve()
    if args.mode == "exits":
        exit_matrix(ROOT/"scripts/a09_launch_all.sh", root)
        return
    # 只跳过已通过且有完整记录的采证窗口；失败目录须另行留档。
    root.mkdir(exist_ok=True)
    saved = root / "workflow_checks.csv"
    records = list(csv.DictReader(saved.open())) if saved.exists() else []
    completed = {row["zone"] for row in records if row["remaining"] == "0"}
    for zone in args.zones:
        if zone in completed:
            continue
        row=acquire(root,zone,args.mode=="gui",aligned_collisions=args.aligned_collisions)
        records.append(row)
        print(row,flush=True)
        csv_output(root/"workflow_checks.csv",records)


if __name__=="__main__":
    main()
