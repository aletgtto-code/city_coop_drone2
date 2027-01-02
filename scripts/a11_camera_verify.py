#!/usr/bin/env python3
"""在同一受限轨迹上运行 A09 机载双视角，验收按键、同步与退出。"""
import argparse
import json
from pathlib import Path
import signal
import subprocess

import a08_verify_interfaces as ui
from a08_verify_flight import csv_output, environment, stop_process
from a11_world import ROOT, WORLD

ui.WORLD=WORLD
SELECTED=("z1","z2_s1_s3","z3_vehicle","z4_east","z4_west")


def run(directory,case,mode,first_only=False):
    """单个相机回放从冷启动开始，截图只采该次子进程的窗口。"""
    case_dir=directory/case
    build=Path.home()/".cache/subject2/a08-flight"
    env=environment(build)
    env["QT_QPA_PLATFORM"]="xcb"
    args=["bash",str(ROOT/"scripts/a11_launch_all.sh"),"--case",case,"--evidence","--output",str(case_dir)]
    if mode=="egl":
        args.append("--headless")
    console=directory/f"{case}_console.txt"
    with console.open("w") as stream:
        proc=ui.launch(args,env,stdin=subprocess.PIPE,stdout=stream,stderr=subprocess.STDOUT)
        try:
            def text():
                value=console.read_text(errors="replace")
                if proc.poll() is not None:
                    raise RuntimeError(value)
                return value
            ui.until(lambda:"仿真保持暂停" in text(),timeout=65)
            apps={}
            if mode=="gui":
                def windows():
                    found=ui.windows(ui.process_groups(case_dir/"process_groups.csv"),env)
                    return found if {"gazebo","rviz"} <= found.keys() else None
                apps=ui.until(windows,timeout=20)
            proc.stdin.write(b"n\n")
            proc.stdin.flush()
            ui.until(lambda:"仍暂停" in text())
            initial=ui.sim_seconds(env)
            assert initial==0
            for key,window in apps.items():
                ui.capture_window(window,case_dir/f"{key}_before_y.png",env)
            proc.stdin.write(b"y\n")
            proc.stdin.flush()
            spec=json.loads((case_dir/"mission.json").read_text())
            targets=spec["camera_samples_s"] if mode=="egl" and not first_only else [1.]
            markers=[case_dir/"views"/f"{t:.2f}"/"capture.json" for t in targets]
            timeout=max(30.,max(targets)*1.4+22)
            def frames_ready():
                text()
                return all(item.is_file() for item in markers)
            ui.until(frames_ready,timeout=timeout)
            after=ui.sim_seconds(env)
            for key,window in apps.items():
                ui.capture_window(window,case_dir/f"{key}_after_y.png",env)
            proc.send_signal(signal.SIGINT)
            exit_code=proc.wait(timeout=20)
            assert exit_code==130, (exit_code, console.read_text(errors="replace"))
            recorded=ui.process_groups(case_dir/"process_groups.csv")
            ui.until(lambda: ui.count_remaining(recorded)==0,timeout=5)
            count=0
            for item in markers:
                sample=json.loads(item.read_text())
                t=sample["stamp_ns"]
                for role in ("L","H"):
                    assert all(sample[role][field]==t for field in ("rgb_stamp_ns","depth_stamp_ns","pose_stamp_ns"))
                count+=1
            return dict(case=case,mode=mode,initial_s=initial,final_s=after,synchronized_views=count,
                        exit_code=exit_code,remaining=0)
        finally:
            stop_process(proc)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--mode",choices=("egl","gui"),default="egl")
    parser.add_argument("--cases",nargs="+",default=SELECTED)
    parser.add_argument("--first-only", action="store_true", help="只采首个整秒帧，供总装同位姿对照")
    args=parser.parse_args()
    directory=args.output.resolve()
    directory.mkdir()
    rows=[]
    for case in args.cases:
        row=run(directory,case,args.mode,args.first_only)
        rows.append(row)
        csv_output(directory/"camera_checks.csv",rows)
        print(row,flush=True)


if __name__=="__main__":
    main()
