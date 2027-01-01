#!/usr/bin/env python3
"""顺序执行同一套机载相机采证，独立检查默认暂停和会话退出。"""
import argparse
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
            for app,window in apps.items():
                ui.capture_window(window,directory/f"{app}_before_y.png",env)
            proc.stdin.write(b"y\n")
            proc.stdin.flush()

            def evidence_ready():
                if proc.poll() is not None:
                    raise RuntimeError(read_if_present(console)+read_if_present(directory/"viz.log"))
                return all((directory/"views"/f"{t:.2f}"/"capture.json").is_file() for t in SAMPLES[zone])
            ui.until(evidence_ready,timeout=42)
            after=ui.sim_seconds(env)
            assert after>=max(SAMPLES[zone]),(after,SAMPLES[zone])
            for app,window in apps.items():
                ui.capture_window(window,directory/f"{app}_after_y.png",env)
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


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--mode",choices=("gui","egl"),required=True)
    parser.add_argument("--aligned-collisions",action="store_true",help="在 A09 相机下重放 A10 碰撞层")
    parser.add_argument("--zones",nargs="+",choices=SAMPLES,default=tuple(SAMPLES))
    args=parser.parse_args()
    root=args.output.resolve()
    root.mkdir()
    records=[]
    for zone in args.zones:
        row=acquire(root,zone,args.mode=="gui",aligned_collisions=args.aligned_collisions)
        records.append(row)
        print(row,flush=True)
        csv_output(root/"workflow_checks.csv",records)


if __name__=="__main__":
    main()
