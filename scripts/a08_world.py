#!/usr/bin/env python3
"""组装 A08 开阔标定场，生成审查用冻结速度指令。"""
import argparse
import csv
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from a08_generate_airframe import ROOT, SETTINGS, child, fmt, geometry, write_xml

WORLD = "subject2_a08_open"
BASE = ROOT / "world/calibration/open_field.sdf"
SITE = yaml.safe_load((ROOT / "world/zones.yaml").read_text())
ROLES = ("L", "H")
INIT = {role: SITE["dual_uav_initial_poses"][key]
        for role, key in zip(ROLES, ("low_uav_L", "high_uav_H"))}


def attach_controller(plugin, role):
    """将冻结的 YAML 参数映射到 SDF 插件，每机共享物理参数但限制独立。"""
    child(plugin, "role", role)
    physics = SETTINGS["physics"]
    for field in ("mass", "gravity", "linear_drag"):
        child(plugin, field, physics[field])
    # 不同轴高的四个旋翼计入全机重心，合力作用点维持姿态解耦。
    rotor_mass = physics["rotor_mass_each"]
    body_mass = physics["mass"]-4*rotor_mass
    x, y, z = (p*body_mass for p in physics["center_of_mass_flu"])
    z += 2*rotor_mass*(physics["rotor_z"]+physics["rear_rotor_z"])
    child(plugin, "vehicle_center_of_mass", fmt(p/physics["mass"] for p in (x, y, z)))
    for field in ("target_accel_xy", "target_accel_z", "tilt_rad", "yaw_rate_rad_s",
                  "thrust_n", "torque_nm", "actuator_tau_s", "command_ttl_s"):
        value = SETTINGS["limits"][field]
        child(plugin, field, fmt(value) if isinstance(value, list) else value)
    for field, value in SETTINGS["roles"][role].items():
        child(plugin, field, value)


def look_at(position, target):
    dx, dy, dz = (b-a for a, b in zip(position, target))
    return (*position, 0, -math.atan2(dz, math.hypot(dx, dy)), math.atan2(dy, dx))


def base_world():
    """保留 A01 物理系统与日光，换成 A03 沥青和米制标志。地面原点 z=0。"""
    sdf = ET.parse(ROOT / "world/a01_empty_engine.sdf").getroot()
    world = sdf.find("world")
    world.set("name", WORLD)
    for model in world.findall("model"):
        world.remove(model)
    world.insert(0, ET.Comment("A08 开阔标定场，A02 起点坐标；测试方框外无城市遮挡。"))
    child(world, "gravity", fmt((0, 0, -SETTINGS["physics"]["gravity"])))
    gui = child(world, "gui", fullscreen="0")
    scene = child(gui, "plugin", filename="MinimalScene", name="标定全景")
    prop = child(child(scene, "ignition-gui"), "property", key="state", type="string")
    prop.text = "docked"
    child(scene, "engine", "ogre2")
    child(scene, "scene", "scene")
    child(scene, "ambient_light", "0.54 0.55 0.59")
    child(scene, "background_color", "0.66 0.75 0.85")
    child(scene, "camera_pose", fmt(look_at((24, -2, 15.5), (14, 24, 10.2))))
    # SceneManager 将仿真实体送入渲染窗；交互插件支持选择、缩放和跟随。
    for name in ("GzSceneManager", "InteractiveViewControl", "CameraTracking", "SelectEntities",
                 "EntityContextMenuPlugin"):
        info = child(child(gui, "plugin", filename=name, name=name), "ignition-gui")
        for key, kind, value in (("state", "string", "floating"), ("showTitleBar", "bool", "false"),
                                 ("width", "double", "5"), ("height", "double", "5")):
            child(info, "property", value, type=kind, key=key)
    tree = child(child(gui, "plugin", filename="EntityTree", name="双机实体"), "ignition-gui")
    child(tree, "property", "docked", type="string", key="state")

    ground = child(world, "model", name="calibration_surface")
    child(ground, "static", "true")
    link = child(ground, "link", name="runway")
    geometry(link, "collision", "flat_ground", (14, 24, -.2, 0, 0, 0), "box", (160, 140, .4))
    geometry(link, "visual", "surroundings", (14, 24, -.21, 0, 0, 0), "box", (160, 140, .4), (.22, .25, .22))
    # 路块原宽 12 m、原长 10 m，旋转让带宽沿 Y，路表厚度隐藏在 z=0 下。
    for j, x in enumerate(range(-21, 60, 10)):
        v = child(link, "visual", name=f"asphalt_{j}")
        child(v, "pose", fmt((x, 24, -.08, 0, 0, math.pi/2)))
        child(child(child(v, "geometry"), "mesh"), "uri", "../assets/meshes/asphalt_road_tile.obj")
        m = child(v, "material")
        child(m, "ambient", "0.52 0.51 0.50 1")
        child(m, "diffuse", "0.52 0.51 0.50 1")
        pbr = child(child(m, "pbr"), "metal")
        for field, suffix in (("albedo", "albedo"), ("normal", "normal"), ("roughness", "rough")):
            child(pbr, field+"_map", f"../assets/textures/asphalt_{suffix}.png")
        child(pbr, "metalness", .04)
    for y in (18.2, 29.8):
        geometry(link, "visual", f"warning_{y}", (19, y, .004, 0, 0, 0), "box", (89.8, .10, .008),
                 (.90, .68, .09))
    for x in range(-25, 64):
        length = .5 if (x-14) % 5 == 0 else .23
        geometry(link, "visual", f"tick_{x}", (x, 27, .004, 0, 0, 0), "box", (.06, length, .008),
                 (.86, .87, .86))
    for role in ROLES:
        init = INIT[role]
        include = child(world, "include")
        child(include, "uri", "model://quad_v1")
        child(include, "name", role)
        child(include, "pose", fmt((init["x"], init["y"], init["z"], 0, 0, init["yaw_rad"])))
        plugin = child(include, "plugin", filename="libsubject2_flight.so", name="subject2::FlightSystem")
        attach_controller(plugin, role)
    return sdf


def schedule(profile, role):
    """正反各轴每档三次。独立复测用不同的持续时间和轴次序。"""
    rows = {}
    labels = []
    limit = SETTINGS["roles"][role]
    def add(t, x=0, y=0, z=0, yaw=0):
        rows[round(t, 5)] = (x, y, z, yaw)

    add(0)
    if profile == "approach":
        sign = 1 if role == "L" else -1
        add(2, x=1.4*sign)
        add(6, x=0)
        add(9, x=-1.4*sign)
        add(13, x=0)
        return rows, labels
    if profile == "ground":
        add(2, z=.55)
        add(5)
        add(7, z=-.30)
        add(14)
        return rows, labels
    if profile == "demo":
        if role == "L":
            add(10, x=1.4)
            add(14, x=1.4, yaw=.35)
            add(17, x=1.4, yaw=-.35)
            add(20)
            add(24, z=1.0)
            add(26)
            add(28, z=-1.0)
            add(30)
        else:
            add(19, x=2)
            add(23, x=2, yaw=-.38)
            add(26, x=2, yaw=.38)
            add(29)
        return rows, labels
    t = 10.6
    axes = (0, 1, 2) if profile == "calibration" else (1, 2, 0)
    for axis in axes:
        # H 的升降标定从 16 m 附近开始，正反分档均留在 15–25 m 试验带。
        if axis == 2 and role == "H":
            add(t, z=-1.04)
            add(t+3.6)
            t += 8.6
        for fraction in (1/3, 2/3, 1):
            for trial in range(3):
                base = 3.6 if axis == 2 else 4.6
                hold = base + trial*.2 + (.2 if profile == "holdout" and axis == 2 else
                                         .4 if profile == "holdout" else 0)
                for direction in (1, -1):
                    start = t
                    stop = t + hold
                    end = stop + 5
                    speed = limit["speed_z" if axis == 2 else "speed_xy"]*fraction
                    velocity = [0.0]*3
                    velocity[axis] = direction*speed
                    add(start, *velocity)
                    add(stop)
                    labels.append((role, "xyz"[axis], direction, fraction, trial+1, start, stop, end, speed))
                    t = end
        if axis == 2 and role == "H":
            add(t, z=1.04)
            add(t+3.6)
            t += 8.6
    return rows, labels


def inspection_cameras(world):
    """静态见证相机仅在采证变体挂载，和 A09 机载传感数据完全隔离。"""
    child(child(world, "plugin", filename="ignition-gazebo-sensors-system",
                name="ignition::gazebo::systems::Sensors"), "render_engine", "ogre2")
    model = child(world, "model", name="inspection_rig")
    child(model, "static", "true")
    link = child(model, "link", name="rig")
    views = {
        "front": (15.21, 24, 2.04),
        "side": (14, 22.8, 2.10),
        "top": (14, 24, 3.18),
        "quarter": (14.77, 23.21, 2.44),
        "below": (14.65, 23.42, 1.32),
        "high": (14.77, 23.21, 20.44),
    }
    for name, pos in views.items():
        sensor = child(link, "sensor", name=name, type="camera")
        child(sensor, "pose", fmt(look_at(pos, (14, 24, 20 if name == "high" else 2))))
        child(sensor, "always_on", "true")
        child(sensor, "update_rate", 20 if name == "quarter" else 3)
        child(sensor, "topic", f"/a08/inspection/{name}")
        camera = child(sensor, "camera")
        child(camera, "horizontal_fov", "0.76")
        image = child(camera, "image")
        child(image, "width", 1080)
        child(image, "height", 720)
        child(image, "format", "R8G8B8")
        clip = child(camera, "clip")
        child(clip, "near", .05)
        child(clip, "far", 150)


def run_world(directory, profile, fast=False, capture=False):
    """临时世界写当前目录的命令与遥测路径，基础 SDF 保持可移植。"""
    sdf = ET.parse(BASE).getroot()
    world = sdf.find("world")
    for element in world.iter():
        if element.text and element.text.startswith("../assets/"):
            element.text = (BASE.parent / element.text).resolve().as_uri()
    if fast:
        world.find("physics/real_time_factor").text = "0"
        world.find("physics/real_time_update_rate").text = "0"
    if capture:
        inspection_cameras(world)
    model_path = ROOT / "models/airframe/quad_v1/model.sdf"
    for include in world.findall("include"):
        # 临时 SDF 可能位于工作区外，指定本地模型文件并保持资产一致。
        uri = include.find("uri")
        if uri.text == "model://quad_v1":
            uri.text = model_path.as_uri()
        role = include.findtext("name")
        if profile == "approach":
            include.find("pose").text = "14 24 10 0 0 0" if role == "L" else "28.3 24 13.1 0 0 0"
        if profile == "ground":
            include.find("pose").text = "14 24 .086 0 0 0" if role == "L" else "18 24 .086 0 0 0"
        plugin = include.find("plugin")
        if capture:
            child(plugin, "rotor_spin_scale", .012)
        if profile != "live":
            rows, labels = schedule(profile, role)
            path = directory / f"{role}_command.csv"
            with path.open("w") as stream:
                writer = csv.writer(stream)
                writer.writerow(("t", "x", "y", "z", "yaw_rate"))
                writer.writerows((time, *values) for time, values in sorted(rows.items()))
            child(plugin, "commands", path)
            with (directory / f"{role}_cases.csv").open("w") as stream:
                writer = csv.writer(stream)
                writer.writerow(("role", "axis", "sign", "fraction", "repeat", "start_s",
                                 "stop_s", "end_s", "command_speed_m_s"))
                writer.writerows(labels)
        child(plugin, "trace", directory / f"{role}_trace.csv")
    write_xml(sdf, directory / "open_field.sdf")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", action="store_true")
    parser.add_argument("--fast", action="store_true")
    parser.add_argument("--capture", action="store_true")
    parser.add_argument("--profile", choices=("demo", "calibration", "holdout", "approach", "ground", "live"), default="demo")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.base:
        write_xml(base_world(), BASE)
    else:
        if args.output is None:
            parser.error("--output required")
        directory = args.output.resolve()
        directory.mkdir(parents=True, exist_ok=True)
        run_world(directory, args.profile, args.fast, args.capture)


if __name__ == "__main__":
    main()
