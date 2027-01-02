#!/usr/bin/env python3
"""冻结 A11 总装和可移植资源路径，按登记弧段实例化 A12 世界。"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from urllib.parse import unquote
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from a08_generate_airframe import MODEL, ROOT, child, fmt, write_xml
from a08_world import ROLES, look_at
from a09_world import ACTORS, SOURCES
from a11_routes import companion_reference, record, references, situate
from a11_world import GROUPS, compose, traffic_file

RELEASE = ROOT / "world/releases/v1"
CURRICULUM = ROOT / "config/curriculum.yaml"
EVENTS = ROOT / "world/events/integrated.yaml"
TASKS = yaml.safe_load(CURRICULUM.read_text())["tasks"]
SCHEDULE = yaml.safe_load(EVENTS.read_text())
WORLD = "subject2_a12_v1"
WITNESSES = {"z1": "z1", "z2": "z2_s1_s3", "z3": "z3_vehicle",
             "z4": "z4_east", "full": "l5_development"}
ASSET_TAGS = {"uri", "albedo_map", "normal_map", "roughness_map"}
RENDERED_SCENES = {"terrain_asphalt.obj", "terrain_ground.obj", "quad_L.sdf", "quad_H.sdf"}


def witness(task):
    """选择已验轨迹，畅通变体单独走南路同轴 24 m。"""
    if task == "clear":
        low = situate([(14, 24, 2, 0), (38, 24, 2, 0)], "L")
        return {"L": low, "H": companion_reference(low, "clear")}
    return references(WITNESSES[task])


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def resource(uri):
    """明确解析两类本地资源根，拒绝远程资源和路径越界。"""
    if not uri.startswith("model://"):
        raise ValueError(f"冻结资源需要 model URI：{uri}")
    relative = uri.removeprefix("model://")
    base = MODEL.parent if relative.startswith("quad_v1/") else ROOT / "world"
    path = (base / relative).resolve()
    if not path.is_relative_to(base.resolve()) or not path.is_file():
        raise ValueError(f"缺少冻结资源 {uri}")
    return path


def sources():
    """列出总装输入和模型内引用，脚本、场景与资产分别保留摘要。"""
    inputs = [
        "config/cameras.yaml", "config/vehicle.yaml", "config/curriculum.yaml", "routes/anchors.yaml",
        "routes/windows.yaml", "eval/private/feasibility/cases.yaml", "world/a01_empty_engine.sdf",
        "world/zones.yaml", "world/base/road_surface.npz", "world/assets/catalog.csv", "world/events/integrated.yaml",
        "world/events/traffic.yaml", "world/collision_manifest.csv", "scripts/a11_routes.py",
        "scripts/a11_world.py", "scripts/a10_geometry.py", "scripts/a09_world.py",
        "scripts/a02_build_site_and_routes.py", "scripts/a04_build_wall_zone.py",
        "world/zones/wall.sdf", "world/zones/slab.sdf", "world/zones/traffic.sdf",
        "world/zones/sequence.sdf", "models/airframe/quad_v1/model.sdf",
        "src/flight/flight_system.cc", "src/flight/traffic_fixture.cc",
    ]
    return inputs


def freeze(directory):
    """在隔离目录重建冻结文件，源世界只包含全街一份几何和三条固定事件。"""
    directory.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix="subject2-a12-freeze-") as temp:
        scratch = Path(temp)
        source = compose(scratch, "l5_development", cameras=True, camera_rate=.85)
        offset = json.loads((scratch / "mission.json").read_text())["traffic_offset_s"]
        assert offset == SCHEDULE["Z3"]["full_offset_s"], offset
        sdf = ET.parse(source).getroot()
        world = sdf.find("world")
        world.set("name", WORLD)
        world.insert(0, ET.Comment("A12 v1 冻结城市。现象与实体沿 A02 原坐标，通行 S2 采用 A11 平移 13 m 变体。"))
        world.find("gui/plugin/camera_pose").text = fmt(look_at((177, -82, 165), (80, 60, 0)))
        overview = world.find("model[@name='diagnostic_overview']/link/sensor")
        # 全街俯视相机独立于 L/H 的策略传感帧。
        overview.find("pose").text = fmt((80., 60., 151., 0., np.pi / 2., 0.))
        overview.find("camera/horizontal_fov").text = "1.31"
        for node in world.iter():
            if node.tag in ASSET_TAGS and (node.text or "").startswith("file://"):
                path = Path(unquote(node.text.removeprefix("file://")))
                name = f"releases/v1/{path.name}" if path.parent == scratch else str(path.relative_to(ROOT / "world"))
                node.text = "model://" + name
        for include in world.findall("include"):
            plugin = include.find("plugin")
            # 冻结件只有可移植资产，单次协同时表在启动切片时注入。
            for key in ("reference_path", "leader_reference_path", "trace", "contact_log"):
                node = plugin.find(key)
                if node is not None:
                    plugin.remove(node)
        for node in world.findall("model/plugin/trajectory"):
            node.text = "model://releases/v1/" + Path(node.text).name
        for artifact in sorted(RENDERED_SCENES | {f"{actor}_motion.csv" for actor in ACTORS}):
            shutil.copyfile(scratch / artifact, directory / artifact)
        write_xml(sdf, directory / "city.sdf")

    # 冻结清单既涵盖源数据，也涵盖每个可视模型依赖的 OBJ/PBR 及初态和事件开关。
    files = {name: digest(ROOT / name) for name in sources()}
    for path in sorted(directory.glob("*.sdf")):
        for node in ET.parse(path).getroot().iter():
            if node.tag not in ASSET_TAGS or not (node.text or "").startswith("model://"):
                continue
            uri = node.text
            if not uri.startswith("model://releases/v1/"):
                dependency = resource(uri)
                files[str(dependency.relative_to(ROOT))] = digest(dependency)
    outputs = {p.name: digest(p) for p in sorted(directory.iterdir()) if p.is_file() and p.name != "manifest.yaml"}
    models = {}
    for node in world.findall("model"):
        name = node.get("name")
        zone = next((zone for zone, names in GROUPS.items() if name in names), None)
        origin = f"world/zones/{SOURCES[zone]}.sdf" if zone else "world/zones.yaml"
        if name == "a11_origin_terrain":
            origin = "world/base/road_surface.npz"
        if name == "diagnostic_overview":
            origin = "config/cameras.yaml"
        models[name] = {"origin_pose_enu_rad": node.findtext("pose", "0 0 0 0 0 0"),
                        "source": origin,
                        "xml_sha256": sha256(ET.tostring(node)).hexdigest(),
                        "enabled_by": "event_allowlist" if name in ACTORS else "parent_geometry"}
    metadata = {
        "version": "v1", "plan_version": "V1.3", "world": "world/releases/v1/city.sdf", "frame": "A02_ENU_m",
        "physics": "DART", "dt_s": .01, "lighting": "A01 sun and Ogre2 scene",
        "s2_transform_m": [0, 13, 0], "initial_pose_enu_rad": {i.findtext("name"): i.findtext("pose")
                                                              for i in world.findall("include")},
        "traffic_offset_s": offset, "dynamic_allowlist": list(TASKS["full"]["events"]),
        "models": models, "inputs_sha256": dict(sorted(files.items())), "release_sha256": outputs,
    }
    (directory / "manifest.yaml").write_text(yaml.safe_dump(metadata, sort_keys=False, allow_unicode=True))


def verify_release():
    """每次装载检查父世界与全部本地资产的独立摘要。"""
    manifest = yaml.safe_load((RELEASE / "manifest.yaml").read_text())
    for base, section in ((RELEASE, "release_sha256"), (ROOT, "inputs_sha256")):
        for name, expected in manifest[section].items():
            if digest(base / name) != expected:
                raise ValueError(f"A12 v1 冻结摘要不匹配 {name}")
    return manifest["release_sha256"]["city.sdf"]


def instantiate(directory, task, *, fast=False, camera_rate=.85, overview_video=False):
    """从冻结世界载入新一轮。切片只换初态、任务范围与事件，畅通使用登记变体。"""
    parent_sha = verify_release()
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / "witness_world.sdf"
    if path.exists():
        raise FileExistsError(path)
    configuration = TASKS[task]
    refs = witness(task)
    end = {role: float(rows[-1, 0]) for role, rows in refs.items()}
    stop = max(end.values()) + 3.
    sdf = ET.parse(RELEASE / "city.sdf").getroot()
    world = sdf.find("world")
    events = configuration["events"]
    offset = SCHEDULE["Z3"]["full_offset_s"] if task == "full" else 0.
    damage = (GROUPS["z1"] - {"z1_streetscape"}) | GROUPS["z2"] | GROUPS["z4"]
    removed = []
    for model in world.findall("model"):
        name = model.get("name")
        if (name in ACTORS and name not in events) or (task == "clear" and name in damage):
            world.remove(model)
            removed.append(name)
        elif name in events:
            trajectory = model.find("plugin/trajectory")
            if task == "full":
                trajectory.text = str(resource(trajectory.text))
            else:
                trajectory.text = str(traffic_file(directory, name, ACTORS[name], offset, stop))
    factor = 0. if fast else camera_rate
    phys = world.find("physics")
    phys.find("real_time_factor").text = str(factor)
    phys.find("real_time_update_rate").text = str(100 * factor)
    if fast:
        sensor_system = world.find("plugin[@name='ignition::gazebo::systems::Sensors']")
        world.remove(sensor_system)
        world.remove(world.find("model[@name='diagnostic_overview']"))
    for include in world.findall("include"):
        role = include.findtext("name")
        first = refs[role][0]
        include.find("pose").text = fmt((*first[1:4], 0., 0., first[-1]))
        plugin = include.find("plugin")
        ref = directory / f"{role}_reference.csv"
        record(ref, refs[role])
        child(plugin, "reference_path", ref)
        if role == "H":
            # 由冻结世界的 H 继续在 DART 内读取 L 实际进度。
            child(plugin, "leader_reference_path", directory / "L_reference.csv")
        child(plugin, "trace", directory / f"{role}_trace.csv")
        child(plugin, "contact_log", directory / f"{role}_contacts.csv")
    for node in world.iter():
        if node.tag in ASSET_TAGS and (node.text or "").startswith("model://"):
            node.text = resource(node.text).as_uri()
    write_xml(sdf, path)
    # 用例配置和时基写入裁判目录，机载同步节点仅读样本时刻和记录模式。
    samples = [1., round(end["L"] * .55, 1), round(max(end.values()), 1)]
    if task == "full":
        samples = [1., 32., 46., 88., 112.5, 140., 164., 182., 205., 223., 251., 282., 305., 313.]
    initial = {role: rows[0, 1:4].tolist() + [float(rows[0, -1])] for role, rows in refs.items()}
    case = WITNESSES.get(task, task)
    metadata = dict(task=task, case=case, run_id=directory.name, parent_sha256=parent_sha,
                    arc_m=configuration["arc_m"], events=events, traffic_offset_s=offset, initial=initial,
                    removed=sorted(removed), geometry=configuration.get("geometry", "frozen_city"),
                    expected="complete", stop_s=stop, planned_endpoint_t_s=end, camera_samples_s=samples,
                    real_time_factor=factor, overview_video=overview_video)
    (directory / "mission.json").write_text(json.dumps(metadata, indent=2) + "\n")
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze-to", type=Path)
    parser.add_argument("--task", choices=TASKS, default="full")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--camera-rate", type=float, default=.85)
    parser.add_argument("--fast", action="store_true")
    parser.add_argument("--overview-video", action="store_true")
    args = parser.parse_args()
    if args.freeze_to:
        freeze(args.freeze_to.resolve())
    elif args.output and .25 <= args.camera_rate <= 2.:
        instantiate(args.output.resolve(), args.task, fast=args.fast, camera_rate=args.camera_rate,
                    overview_video=args.overview_video)
    else:
        parser.error("请提供 --freeze-to 或有效的 --output 与 --camera-rate")


if __name__ == "__main__":
    main()
