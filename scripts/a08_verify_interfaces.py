#!/usr/bin/env python3
"""独立核查 A08 实时指令、时钟回卷、渲染和三条退出路径。"""
import argparse
import csv
import os
import re
import select
import signal
import struct
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np
from PIL import Image as PillowImage

from a08_generate_airframe import ROOT
from a08_verify_flight import CONTROL, environment, stop_process, trace
from a08_world import ROLES, WORLD, run_world

LAUNCH = ROOT / "scripts/a08_launch_all.sh"


def launch(argv, env, **kwargs):
    return subprocess.Popen(argv, env=env, start_new_session=True, **kwargs)


def command(argv, env, **kwargs):
    return subprocess.check_output(argv, env=env, timeout=12, text=True, **kwargs)


def until(probe, timeout=9):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        answer = probe()
        if answer:
            return answer
        time.sleep(.12)
    raise TimeoutError(f"Timed out: {probe.__name__}")


def world_control(env, request):
    result = command(["ign", "service", "-s", CONTROL, "--reqtype", "ignition.msgs.WorldControl",
                      "--reptype", "ignition.msgs.Boolean", "--timeout", "5000", "--req", request], env)
    assert "data: true" in result, (request, result)


def wait_world(env):
    until(lambda: CONTROL in command(["ign", "service", "-l"], env))


def sim_seconds(env):
    output = command(["ign", "topic", "-e", "-n", "1", "-t", f"/world/{WORLD}/clock"], env)
    sim = re.search(r"\bsim\s*\{([^}]*)}", output)
    if not sim:
        raise ValueError(output)
    fields = {key: int(value) for key, value in re.findall(r"(sec|nsec): (\d+)", sim[1])}
    return fields.get("sec", 0) + fields.get("nsec", 0)*1e-9


def live_epoch(env, role):
    output = command(["ign", "topic", "-e", "-n", "1", "-t", f"/{role}/command_epoch"], env)
    return re.search(r'data: "([0-9]+)"', output)[1]


def live_command(env, role, t, token, speed):
    """显式发送带仿真秒/纳秒和回合令牌的 FLU 指令。"""
    seconds, nanos = divmod(round(t*1e9), 1000000000)
    header = (f'header: {{stamp: {{sec: {seconds} nsec: {nanos}}} '
              f'data: {{key: "command_epoch" value: "{token}"}}}}')
    command(["ign", "topic", "-t", f"/{role}/command", "-m", "ignition.msgs.Twist",
             "-p", f"{header} linear: {{x: {speed}}}"], env)


def verify_live(directory, build):
    """丢包触发 TTL；过期包和前次回合延迟包不会重新驱动任何机体。"""
    directory.mkdir()
    run_world(directory, "live")
    env = environment(build)
    with (directory / "gazebo.log").open("w") as log:
        process = launch(["ign", "gazebo", "-s", "-v", "2", str(directory / "open_field.sdf")],
                         env, stdout=log, stderr=subprocess.STDOUT)
        try:
            wait_world(env)
            world_control(env, "pause: false")
            old = live_epoch(env, "L")
            # 冻结时钟直到传输发布结束，避免 CLI 启动耗时掺入指令龄。
            world_control(env, "pause: true")
            t = sim_seconds(env)
            live_command(env, "L", t, old, 1.2)
            world_control(env, "pause: false")
            time.sleep(1.2)
            world_control(env, "pause: true")
            live_command(env, "L", t, old, 2.6)
            world_control(env, "pause: false")
            time.sleep(.35)
            world_control(env, "pause: false, reset: {all: true}")
            new = until(lambda: (token if (token := live_epoch(env, "L")) != old else None))
            world_control(env, "pause: true")
            live_command(env, "L", sim_seconds(env), old, 2.7)
            world_control(env, "pause: false")
            time.sleep(.35)
            world_control(env, "pause: true")
            live_command(env, "L", sim_seconds(env), new, .9)
            world_control(env, "pause: false")
            time.sleep(1.3)
        finally:
            stop_process(process)
    low, high = (trace(directory, role) for role in ROLES)
    breaks = np.flatnonzero(np.diff(low["t"]) < 0)+1
    assert len(breaks) == 1, breaks
    before, after = np.split(low, breaks)
    assert "live" in before["source"] and "live" in after["source"]
    assert np.max(before["cmd_x"]) == 1.2 and np.max(after["cmd_x"]) == .9
    assert before["source"][-1] == "hold" and after["source"][-1] == "hold"
    assert np.max(abs(high["vx"])) < .001 and np.max(abs(high["cmd_x"])) == 0
    assert abs(after["x"][0] - 14) < .002 and abs(after["vx"][0]) < .002
    assert abs(after["t"][0]) < .03
    (directory / "checks.txt").write_text(
        f"TTL、过期、错误回合、回卷与隔离通过\nL 回卷后首样本 t={after['t'][0]}s，"
        f"x={after['x'][0]}m，vx={after['vx'][0]} m/s；H 最大 |vx|={np.max(abs(high['vx']))}\n")


def windows(groups, env):
    """只查本次启动的 X11 顶层窗，跳过所有其他窗口。"""
    match = {}
    listing = command(["xprop", "-root", "_NET_CLIENT_LIST"], env)
    for win in re.findall(r"0x[0-9a-f]+", listing):
        info = command(["xprop", "-id", win, "_NET_WM_PID"], env)
        key = re.search(r"= (\d+)", info)
        if key:
            try:
                group = os.getpgid(int(key[1]))
            except ProcessLookupError:
                continue
            if group in groups:
                match[groups[group]] = win
    return match


def capture_window(window, path, env):
    """只抓取已匹配进程组的单一窗口，解码 XWD 32bpp 真彩色。"""
    dump = subprocess.check_output(["xwd", "-silent", "-id", window], env=env, timeout=10)
    header = struct.unpack(">25I", dump[:100])
    offset, _, form, _, width, height, _, endian, _, _, _, bits, stride, _, red, green, blue = header[:17]
    assert form == 2 and bits == 32 and (red, green, blue) == (0xff0000, 0xff00, 0xff)
    offset += header[19]*12
    pixels = np.frombuffer(dump, dtype="<u4" if endian == 0 else ">u4",
                           offset=offset, count=height*(stride//4)).reshape(height, -1)[:, :width]
    rgb = np.stack([(pixels >> bit) & 0xff for bit in (16, 8, 0)], axis=-1).astype("uint8")
    assert np.quantile(rgb, .90) > 20, "窗口像素未就绪"
    PillowImage.fromarray(rgb).save(path)


def process_groups(path):
    with path.open() as stream:
        return {int(pid): name for name, pid in csv.reader(stream)}


def count_remaining(groups):
    remain = 0
    for group in groups:
        try:
            os.killpg(group, 0)
            remain += 1
        except ProcessLookupError:
            pass
    return remain


def gui_run(directory, profile, build, *, target_s=11.2):
    """以真实 bash 入口验证 y、暂停、ROS 时钟并记录子进程退出。"""
    env = environment(build)
    # XCB 便于在 X11 窗口登记表中按本进程组取证。
    env["QT_QPA_PLATFORM"] = "xcb"
    auxiliary = []
    if profile == "duration":
        auxiliary = ["--headless", "--auto-start", "--duration", "2"]
    process = launch(["bash", str(LAUNCH), "--output", str(directory), *auxiliary], env,
                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    console = bytearray()

    def drain(timeout=.1):
        if select.select([process.stdout], [], [], timeout)[0]:
            console.extend(os.read(process.stdout.fileno(), 65536))

    def send(value):
        process.stdin.write(value+b"\n")
        process.stdin.flush()

    def waiting():
        drain()
        if process.poll() is not None:
            raise RuntimeError(console.decode())
        return "仿真保持暂停".encode() in console

    before = after = 0.0
    try:
        if profile in ("int", "q"):
            until(waiting, timeout=65)
            groups = process_groups(directory / "process_groups.csv")
            if profile == "int":
                def active_windows():
                    current = windows(process_groups(directory / "process_groups.csv"), env)
                    return current if {"gazebo", "rviz"} <= current.keys() else None

                apps = until(active_windows, timeout=15)
                before = sim_seconds(env)
                assert before == 0
                send(b"n")
                until(lambda: (drain(), "仍暂停".encode() in console)[1])
                assert sim_seconds(env) == 0
                for name, window in apps.items():
                    capture_window(window, directory / f"{name}_before_y.png", env)
                send(b"y")
                until(lambda: (drain(), "仿真已开始".encode() in console)[1])
                after = until(lambda: sec if (sec := sim_seconds(env)) > target_s else 0, timeout=25)
                for name, window in apps.items():
                    capture_window(window, directory / f"{name}_after_y.png", env)
                process.send_signal(signal.SIGINT)
            else:
                send(b"q")
        code = process.wait(timeout=35)
        drain()
        assert code == (130 if profile == "int" else 0), (code, console.decode())
        groups = process_groups(directory / "process_groups.csv")
        remaining = count_remaining(groups)
        assert remaining == 0, groups
        return dict(profile=profile, before_y_s=before, after_y_s=after, exit_code=code,
                    process_groups_remaining=remaining)
    finally:
        stop_process(process)
        if directory.exists():
            (directory / "console.txt").write_bytes(console)


def verify_gui(output, build):
    results = [gui_run(output / profile, profile, build) for profile in ("int", "q", "duration")]
    with (output / "gui_checks.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)


def render(directory, build):
    """在独立 Ogre2 传感器变体采集五视图与低速桨视频。"""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    directory.mkdir()
    run_world(directory, "demo", capture=True)
    names = ("front", "side", "top", "quarter", "below", "high")
    env = environment(build)
    env["ROS_DOMAIN_ID"] = "91"
    os.environ["ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]
    rclpy.init()
    node = rclpy.create_node("a08_render_evidence")
    images = {}
    clip = []

    def receive(name, message):
        """消息与渲染器原尺寸一致；无投影贴图或人工合成飞行。"""
        rows = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
        rgb = rows[:, :message.width*3].reshape(message.height, message.width, 3)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR) if message.encoding == "rgb8" else rgb.copy()
        images.setdefault(name, bgr)
        if name == "quarter" and len(clip) < 44:
            clip.append(bgr)

    for name in names:
        node.create_subscription(Image, f"/a08/inspection/{name}",
                                 lambda message, name=name: receive(name, message),
                                 qos_profile_sensor_data)
    with (directory / "gazebo.log").open("w") as log, (directory / "bridge.log").open("w") as bridge_log:
        gz = launch(["ign", "gazebo", "-s", "--headless-rendering", "-v", "2",
                     str(directory / "open_field.sdf")], env, stdout=log, stderr=subprocess.STDOUT)
        bridge = None
        try:
            wait_world(env)
            bridge = launch(["/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge",
                             *(f"/a08/inspection/{n}@sensor_msgs/msg/Image[ignition.msgs.Image" for n in names)],
                            env, stdout=bridge_log, stderr=subprocess.STDOUT)
            time.sleep(.65)
            world_control(env, "pause: false")
            deadline = time.monotonic()+40
            while time.monotonic() < deadline and (len(images) < len(names) or len(clip) < 44):
                rclpy.spin_once(node, timeout_sec=.45)
            assert len(images) == len(names) and len(clip) == 44, (images.keys(), len(clip))
        finally:
            if bridge:
                stop_process(bridge)
            stop_process(gz)
            node.destroy_node()
            rclpy.shutdown()
    for name, image in images.items():
        assert np.std(image) > 12
        cv2.imwrite(str(directory / f"{name}.png"), image)
    video = cv2.VideoWriter(str(directory / "rotors_slow.mp4"), cv2.VideoWriter_fourcc(*"mp4v"),
                            20, (clip[0].shape[1], clip[0].shape[0]))
    for frame in clip:
        video.write(frame)
    video.release()
    assert max(cv2.absdiff(a, b).mean() for a, b in zip(clip, clip[1:])) > .02
    # 用 Ogre2 顶视图同视锥的针孔投影叠画轴距和两层桨盘，保留原图。
    import matplotlib.pyplot as plt
    from a08_generate_airframe import PHYSICS
    from matplotlib.patches import Circle
    figure, ax = plt.subplots(figsize=(10.8, 7.2))
    ax.imshow(cv2.cvtColor(images["top"], cv2.COLOR_BGR2RGB))
    f = 540/np.tan(.76/2)
    points = []
    for front, side in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        z = PHYSICS["rotor_z" if front > 0 else "rear_rotor_z"]
        scale = f/(1.18-z)
        center = (540-side*PHYSICS["rotor_y"]*scale, 360-front*PHYSICS["rotor_x"]*scale)
        points.append(center)
        ax.add_patch(Circle(center, PHYSICS["rotor_diameter"]*scale/2,
                            edgecolor="#91e2ff", facecolor="none", linewidth=1.3, linestyle="--"))
        ax.plot(*center, color="#f7d171", marker="+", markersize=13)
    ax.plot(*zip(points[0], points[2]), color="#f7d171", linewidth=1.4)
    ax.text(540, 355, "438.8 mm diagonal", color="#f7d171", ha="center", fontsize=13,
            bbox={"facecolor": "#17222b", "edgecolor": "none", "pad": 5})
    ax.text(21, 692, "Rotor diameter 274.32 mm  |  ENU top projection", color="white", fontsize=11,
            bbox={"facecolor": "#17222b", "edgecolor": "none", "pad": 5})
    ax.set_axis_off()
    figure.subplots_adjust(0, 0, 1, 1)
    figure.savefig(directory / "scale_overlay.png", dpi=120)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--build", type=Path,
                        default=Path(os.getenv("XDG_CACHE_HOME", Path.home()/".cache"))/"subject2/a08-flight")
    parser.add_argument("--check", choices=("live", "gui", "render"), required=True)
    args = parser.parse_args()
    directory = args.output.resolve()
    if args.check == "live":
        verify_live(directory, args.build)
    elif args.check == "gui":
        directory.mkdir()
        verify_gui(directory, args.build)
    else:
        render(directory, args.build)


if __name__ == "__main__":
    main()
