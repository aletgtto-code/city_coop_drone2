#!/usr/bin/env python3
"""A09 逐区实例化经过 A08 标定的机体，装调两个机载坐标系中的 RGB-D。"""
import argparse
import csv
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from a08_generate_airframe import MODEL, PHYSICS, ROOT, child, fmt, geometry, write_xml
from a08_world import ROLES, base_world, look_at
from a06_generate_traffic import eval_ped_cross, eval_ped_pause_turn, eval_veh_merge_out

CAMERAS = yaml.safe_load((ROOT / "config/cameras.yaml").read_text())
WORLD = "subject2_a09_cameras"
SOURCES = dict(z1="wall", z2="slab", z3="traffic", z4="sequence", z4_far="sequence")
# 开发采证位姿：H 的近、远视点对应 A07 实测的 50° 两类换位机位。
START = {
    "calibration": ((14, 24, 2, 0), (14, 29, 16, 0)),
    "z1": ((40, 24, 2.1, 0), (40, 24, 17, 0)),
    "z2": ((24, 38.5, 1.8, math.pi/2), (26, 33, 17, math.pi/2)),
    "z3": ((80, 33, 2.7, 1.55), (76, 44, 17, .67)),
    "z4": ((98, 60, 2.4, 0), (104, 47, 17, math.pi/2)),
    "z4_far": ((117.5, 96, 2.1, math.pi), (108, 109, 17, -math.pi/2)),
}
# 顶视只用于定位证据；它与机载主题分开，永不参与可见性阈值。
OVERVIEW = {
    "calibration": (20, 26, 0), "z1": (51, 24, 0), "z2": (24, 52, 0),
    "z3": (83, 56, 0), "z4": (102, 61, 0), "z4_far": (108, 95, 0),
}
ACTORS = {"traffic_vehicle":eval_veh_merge_out, "ped_cross":eval_ped_cross,
          "ped_pause":eval_ped_pause_turn}
SAMPLES = {"calibration": (1.0,), "z1": (1., 5., 9.), "z2": (1., 4., 8.),
           "z3": (1., 8., 12.), "z4": (1., 4., 8.), "z4_far": (1., 4., 8.)}
# A04/A05/A07 的真值提示对象只保留坐标台账，场景中的彩色球全部移除。
OVERLAYS = {"M1_behind_W1", "M2_behind_W2", "S1_clear_tag", "S2_block_tag", "P1_CURRENT", "P2_NEXT"}


def relative_camera(role):
    """返回机体 FLU 中的相机光心偏移与固定俯仰角。"""
    return np.asarray(PHYSICS["camera_mount_flu"]), CAMERAS["roles"][role]["pitch_rad"]


def geometry_board(world):
    """在两个视锥内放置有实际尺寸的黑白标定板，每块与光轴垂直。"""
    rows, cols = CAMERAS["calibration"]["squares_rows_cols"]
    cell = CAMERAS["calibration"]["cell_m"]
    distance = CAMERAS["calibration"]["optical_distance_m"]
    for role, start in zip(ROLES, START["calibration"]):
        mount, pitch = relative_camera(role)
        rotation = Rotation.from_euler("y", pitch)
        center = np.asarray(start[:3])+mount+rotation.apply((distance, 0, 0))
        model = child(world, "model", name=f"cal_board_{role}")
        child(model, "static", "true")
        child(model, "pose", fmt((*center, 0, pitch, 0)))
        link = child(model, "link", name="board")
        geometry(link, "visual", "board_border", (.016, 0, 0, 0, 0, 0), "box",
                 (.02, cell*(cols+1), cell*(rows+1)), (.85, .85, .85))
        for row in range(rows):
            for col in range(cols):
                tone = .91 if (row+col)%2 == 0 else .018
                geometry(link, "visual", f"cell_{row}_{col}",
                         (-.005, (col-(cols-1)/2)*cell, (row-(rows-1)/2)*cell, 0, 0, 0),
                         "box", (.01, cell, cell), (tone, tone, tone))


def camera_sensor(link, role, topic, pose, rgbd=True):
    """RGB 与深度共享 Ogre2 一次成像，后续 ROS 使用同一个光学坐标系。"""
    sensor = child(link, "sensor", name=f"camera_{role}", type="rgbd_camera" if rgbd else "camera")
    child(sensor, "pose", fmt(pose))
    child(sensor, "always_on", "true")
    child(sensor, "update_rate", CAMERAS["update_hz"])
    child(sensor, "topic", topic)
    camera = child(sensor, "camera")
    child(camera, "horizontal_fov", CAMERAS["hfov_rad"])
    image = child(camera, "image")
    width, height = CAMERAS["resolution_px"] if rgbd else (640, 480)
    child(image, "width", width)
    child(image, "height", height)
    child(image, "format", "R8G8B8")
    clip = child(camera, "clip")
    for key, number in zip(("near","far"), CAMERAS["clip_m"]):
        child(clip, key, number)


def commands(zone, role):
    """每个区仅作小幅连续平移或爬升，实体始终由 A08 控制器积分。"""
    paths = {
        "calibration": {"L": ((3,.75,0,0,0),(6,0,0,0,0)), "H": ((4,.7,0,0,0),(7,0,0,0,0))},
        "z1": {"L": ((2,0,0,.85,0),(7,0,0,0,0),(7.2,.9,0,0,0),(10,0,0,0,0)),
               "H": ((2,.5,0,0,0),(7,0,0,0,0))},
        "z2": {"L": ((1.2,.95,0,0,0),(7.5,0,0,0,0)), "H": ((2,.42,0,0,0),(7,0,0,0,0))},
        "z3": {"L": ((2,.64,0,0,0),(7,0,0,0,0)), "H": ((2,.48,0,0,.07),(8,0,0,0,0))},
        "z4": {"L": ((2,.40,0,0,0),(7,0,0,0,0)), "H": ((2,.55,0,0,0),(7,0,0,0,0))},
        "z4_far": {"L": ((2,.40,0,0,0),(7,0,0,0,0)), "H": ((2,.55,0,0,0),(7,0,0,0,0))},
    }
    return ((0,0,0,0,0), *paths[zone][role])


def build_world(zone, directory, *, aligned_collisions=False):
    """套用原区模型并挂接传感器，旧的固定观察相机不进入本步世界。"""
    tree = base_world()
    world = tree.find("world")
    world.set("name", WORLD)
    # 给 Ogre2 双路 RGB-D 和诊断相机留出渲染预算，物理步长仍为 0.01 s。
    world.find("physics/real_time_update_rate").text = "50"
    world.find("physics/real_time_factor").text = "0.5"
    for item in world.iter():
        if item.text and item.text.startswith("../assets/"):
            item.text = (ROOT / "world/assets" / item.text.removeprefix("../assets/")).as_uri()
    center = OVERVIEW[zone]
    view = world.find("gui/plugin/camera_pose")
    view.text = fmt(look_at((center[0]-15, center[1]-22, 20), (*center[:2], 4)))
    if zone in SOURCES:
        world.remove(world.find("model[@name='calibration_surface']"))
        source = ET.parse(ROOT / "world/zones" / f"{SOURCES[zone]}.sdf").find("world")
        for model in source.findall("model"):
            if model.find(".//sensor") is None and model.get("name") not in OVERLAYS:
                world.append(model)
    else:
        geometry_board(world)
    if zone == "z3":
        # 在每一仿真物理步由原有 A06 轨迹插值，避免外部服务引入异步延迟。
        for name,evaluate in ACTORS.items():
            actor=world.find(f"model[@name='{name}']")
            initial=evaluate(0.)
            actor.find("pose").text = fmt((*initial[:3],0,0,initial[3]))
            path=directory/f"{name}_motion.csv"
            with path.open("w") as stream:
                writer=csv.writer(stream)
                writer.writerow(("t","x","y","z","yaw"))
                for i in range(201):
                    t=i/10
                    writer.writerow((t,*evaluate(t)))
            fixture=child(actor,"plugin",filename="libsubject2_traffic_fixture.so",
                          name="subject2::TrafficFixture")
            child(fixture,"trajectory",path)
    child(child(world, "plugin", filename="ignition-gazebo-sensors-system",
                name="ignition::gazebo::systems::Sensors"), "render_engine", "ogre2")
    model = child(world, "model", name="diagnostic_overview")
    child(model, "static", "true")
    link = child(model, "link", name="anchor")
    camera_sensor(link, "overview", "/a09/overview", (*center[:2], 39, 0, math.pi/2, 0), False)
    poses = dict(zip(ROLES, START[zone]))
    for include in world.findall("include"):
        role = include.findtext("name")
        start = poses[role]
        include.find("pose").text = fmt((*start[:3], 0, 0, start[3]))
        vehicle = ET.parse(MODEL/"model.sdf").getroot()
        body = vehicle.find(".//link[@name='body']")
        mount, pitch = relative_camera(role)
        camera_sensor(body, role, f"/{role}/camera", (*mount, 0, pitch, 0))
        path = directory/f"quad_{role}_camera.sdf"
        write_xml(vehicle,path)
        include.find("uri").text = path.as_uri()
        trajectory = directory/f"{role}_commands.csv"
        with trajectory.open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(("t","x","y","z","yaw_rate"))
            writer.writerows(commands(zone,role))
        child(include.find("plugin"),"commands",trajectory)
        child(include.find("plugin"),"trace",directory/f"{role}_trace.csv")
    if aligned_collisions and zone in SOURCES:
        # 只切换可视同源碰撞层。A09 的默认经签发场景仍保留原始碰撞配置。
        from a10_geometry import refine_world
        refine_world(world)
    path = directory/"camera_world.sdf"
    write_xml(tree,path)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--zone", choices=START, default="z1")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--aligned-collisions", action="store_true")
    args = parser.parse_args()
    output=args.output.resolve()
    output.mkdir(parents=True,exist_ok=True)
    build_world(args.zone,output,aligned_collisions=args.aligned_collisions)


if __name__ == "__main__":
    main()
