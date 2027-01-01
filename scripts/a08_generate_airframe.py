#!/usr/bin/env python3
"""从米制截面生成原创四旋翼模型及可复核尺寸表。"""
import csv
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "models/airframe/quad_v1"
SETTINGS = yaml.safe_load((ROOT / "config/vehicle.yaml").read_text())
PHYSICS = SETTINGS["physics"]
PALETTE = yaml.safe_load((MODEL / "materials/palette.yaml").read_text())


def fmt(values):
    return " ".join(f"{x:.8g}" for x in values)


def child(parent, tag, value=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if value is not None:
        node.text = str(value)
    return node


def write_xml(root, path):
    ET.indent(root, space="  ")
    path.write_text('<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n")


def mesh(name, sections, n=16):
    """按局部 +X 排列椭圆截面，倒角、端盖及平滑顶点法线均写入 OBJ。"""
    vertices = np.array([(x, y + ry * math.cos(k * math.tau / n),
                          z + rz * math.sin(k * math.tau / n))
                         for x, y, z, ry, rz in sections for k in range(n)])
    faces = []
    for ring in range(len(sections) - 1):
        for k in range(n):
            a = ring * n + k
            b = ring * n + (k + 1) % n
            c, d = b + n, a + n
            faces.extend([(a, b, c), (a, c, d)])
    end = len(vertices) - n
    faces.extend((0, k + 1, k) for k in range(1, n - 1))
    faces.extend((end, end + k, end + k + 1) for k in range(1, n - 1))
    normals = np.zeros_like(vertices)
    for face in faces:
        a, b, c = vertices[list(face)]
        normal = np.cross(b - a, c - a)
        for k in face:
            normals[k] += normal
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    with (MODEL / "meshes" / f"{name}.obj").open("w") as stream:
        stream.write("# 原创米制空气动力外形，坐标为构件前左上。\n")
        stream.writelines(f"v {fmt(v)}\n" for v in vertices)
        stream.writelines(f"vn {fmt(v)}\n" for v in normals)
        stream.writelines("f " + " ".join(f"{k+1}//{k+1}" for k in face) + "\n"
                          for face in faces)


def geometry(link, kind, name, pose, shape, size, color=None):
    """碰撞和视觉共用位姿表示，各自保有独立几何。"""
    node = child(link, kind, name=name)
    child(node, "pose", fmt(pose))
    geo = child(child(node, "geometry"), shape)
    if shape == "mesh":
        child(geo, "uri", f"model://quad_v1/meshes/{size}.obj")
    elif shape == "box":
        child(geo, "size", fmt(size))
    elif shape == "ellipsoid":
        child(geo, "radii", fmt(size))
    elif shape == "sphere":
        child(geo, "radius", size)
    else:
        child(geo, "radius", size[0])
        child(geo, "length", size[1])
    if color:
        rgb = PALETTE[color] if isinstance(color, str) else color
        material = child(node, "material")
        child(material, "ambient", fmt((*rgb, 1)))
        child(material, "diffuse", fmt((*rgb, 1)))
        child(material, "specular", "0.24 0.25 0.27 1")
        if name.endswith("_light"):
            child(material, "emissive", fmt((*rgb, 1)))
    return node


def visual(link, name, pos, shape, size, color):
    return geometry(link, "visual", name, pos, shape, size, color)


def collision(link, name, pos, shape, size):
    return geometry(link, "collision", name, pos, shape, size)


def inertia(link, mass, moments, products=(0, 0, 0), center=(0, 0, 0)):
    node = child(link, "inertial")
    child(node, "pose", fmt((*center, 0, 0, 0)))
    child(node, "mass", mass)
    tensor = child(node, "inertia")
    for name, value in zip(("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), (*moments, *products)):
        child(tensor, name, value)


def make_model():
    """机身、关节和旋翼为细分网格；桨盘碰撞固定至主机体并覆盖完整圆周。"""
    zero = (0, 0, 0, 0, 0, 0)
    mesh("fuselage", [(-.1535, 0, .005, .012, .015), (-.141, 0, .012, .041, .028),
                      (-.100, 0, .014, .053, .034), (.036, 0, .017, .056, .043),
                      (.094, 0, .009, .049, .040), (.124, 0, .006, .031, .027),
                      (.132, 0, .004, .015, .011)], 24)
    mesh("top_cover", [(-.125, 0, .036, .009, .008), (-.110, 0, .042, .040, .011),
                       (.018, 0, .047, .046, .015), (.078, 0, .040, .042, .017),
                       (.108, 0, .031, .012, .006)], 20)
    mesh("battery", [(-.143, 0, -.015, .014, .009), (-.112, 0, -.023, .039, .019),
                     (-.027, 0, -.025, .045, .019), (.013, 0, -.023, .025, .012)], 20)
    mesh("gimbal", [(-.026, 0, 0, .015, .014), (-.014, 0, 0, .030, .022),
                    (.013, 0, 0, .028, .020), (.020, 0, 0, .019, .015)])
    for sign in (-1, 1):
        # 桨叶前缘和洗出变化，由对向的正反桨分别旋转。
        mesh(f"blade_{sign}", [(.012, 0, 0, .009, .003), (.031, .004*sign, .001, .015, .0035),
                               (.088, .008*sign, .003, .014, .004), (.121, .014*sign, .005, .009, .0027),
                               (.136, .014*sign, .006, .0035, .0015), (.1365, .012*sign, .006, .0005, .0005)])
    mesh("arm", [(-.010, 0, -.003, .018, .016), (.020, 0, .001, .017, .014),
                 (.063, 0, .003, .012, .011), (.118, 0, .010, .011, .009),
                 (.151, 0, .016, .012, .007)])
    sdf = ET.Element("sdf", version="1.8")
    model = child(sdf, "model", name="quad_v1")
    model.append(ET.Comment("机体 FLU，机腹、桨盘与外廓分离，单位 m。"))
    body = child(model, "link", name="body")
    inertia(body, PHYSICS["mass"] - 4 * PHYSICS["rotor_mass_each"], PHYSICS["inertia_body"],
            PHYSICS["products_of_inertia"], PHYSICS["center_of_mass_flu"])
    for name, color in (("fuselage", "shell"), ("top_cover", "lid"), ("battery", "edge")):
        visual(body, name, zero, "mesh", name, color)
    collision(body, "body_main", (-.01, 0, .012, 0, 0, 0), "ellipsoid", (.147, .061, .055))
    collision(body, "battery_guard", (-.074, 0, -.024, 0, 0, 0), "box", (.137, .091, .043))

    # 云台架、相机镜片、鼻部避障窗、四个机脚和格栅均为独立可见构件。
    visual(body, "gimbal_suspension", (.088, 0, -.024, 0, 0, 0), "ellipsoid", (.038, .041, .016), "edge")
    visual(body, "gimbal", (.112, 0, -.057, 0, 0, 0), "mesh", "gimbal", "edge")
    collision(body, "gimbal_guard", (.110, 0, -.055, 0, 0, 0), "ellipsoid", (.044, .037, .028))
    frame = child(model, "frame", name="camera_mount", attached_to="body")
    child(frame, "pose", fmt((*PHYSICS["camera_mount_flu"], 0, 0, 0)))
    for y, z, radius in ((-.015, -.052, .008), (.007, -.052, .010), (.021, -.049, .005), (-.004, -.066, .005)):
        visual(body, f"lens_{y}", (.140, y, z, 0, math.pi/2, 0), "cylinder", (radius+.002, .006), "metal")
        visual(body, f"glass_{y}", (.145, y, z, 0, math.pi/2, 0), "cylinder", (radius, .004), "lens")
    for side in (-1, 1):
        visual(body, f"avoidance_window_{side}", (.111, .032*side, .020, 0, 0, -.2*side),
               "ellipsoid", (.013, .009, .007), "glass")
        for i in range(6):
            visual(body, f"vent_{side}_{i}", (-.091 + .012*i, .049*side, .010, 0, -.25, 0),
                   "ellipsoid", (.0028, .006, .010), "edge")
        for x in (-.094, .065):
            pos = (x, .049*side, -.067, -.18*side, 0, 0)
            visual(body, f"foot_strut_{side}_{x}", (x, .045*side, -.035, .16*side, 0, 0),
                   "cylinder", (.009, .067), "edge")
            visual(body, f"foot_{side}_{x}", pos, "ellipsoid", (.021, .013, .018), "edge")
            collision(body, f"foot_guard_{side}_{x}", pos, "ellipsoid", (.022, .014, .019))
    for index, (front, side) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        x, y = front*PHYSICS["rotor_x"], side*PHYSICS["rotor_y"]
        z = PHYSICS["rotor_z" if front > 0 else "rear_rotor_z"]
        ax, ay = front*.043, side*.048
        yaw = math.atan2(y-ay, x-ax)
        length = math.hypot(y-ay, x-ax)
        visual(body, f"hinge_{index}", (ax, ay, .019, 0, 0, 0), "cylinder", (.022, .023), "motor")
        visual(body, f"arm_{index}", (ax, ay, .018, 0, 0, yaw), "mesh", "arm", "shell")
        collision(body, f"arm_guard_{index}", ((x+ax)/2, (y+ay)/2, .025, 0, 0, yaw),
                  "box", (length+.04, .038, .038))
        # 前后桨用不同轴高，投影重叠时桨叶扫掠仍垂向分离。
        visual(body, f"motor_{index}", (x, y, (z+.027)/2, 0, 0, 0), "cylinder", (.01205, z-.027), "motor")
        visual(body, f"motor_band_{index}", (x, y, z-.005, 0, 0, 0), "cylinder", (.01205, .005), "metal")
        visual(body, f"navigation_{index}_light", (x, y-side*.011, .029, 0, 0, 0),
               "ellipsoid", (.007, .003, .003), (.88, .14, .08) if side == 1 else (.06, .68, .28))
        collision(body, f"rotor_disk_{index}", (x, y, z+.004, 0, 0, 0),
                  "cylinder", (PHYSICS["rotor_diameter"]/2, .032))
        rotor = child(model, "link", name=f"rotor_{index}")
        child(rotor, "pose", fmt((x, y, z, 0, 0, 0)))
        inertia(rotor, PHYSICS["rotor_mass_each"], (2e-6, 9e-6, 1e-5))
        visual(rotor, "hub", zero, "cylinder", (.010, .012), "edge")
        visual(rotor, "hub_top", (0, 0, .008, 0, 0, 0), "cylinder", (.006, .006), "metal")
        spin = 1 if index % 2 == 0 else -1
        for blade in (0, 1):
            visual(rotor, f"blade_{blade}", (0, 0, 0, 0, 0, blade*math.pi), "mesh", f"blade_{spin}", "blade")
        joint = child(model, "joint", name=f"spin_{index}", type="revolute")
        child(joint, "parent", "body")
        child(joint, "child", f"rotor_{index}")
        axis = child(joint, "axis")
        child(axis, "xyz", "0 0 1")
        dynamics = child(axis, "dynamics")
        child(dynamics, "damping", "0")
    write_xml(sdf, MODEL / "model.sdf")
    (MODEL / "model.config").write_text(
        '<?xml version="1.0"?>\n<!-- Gazebo 模型解析入口。 -->\n<model><name>quad_v1</name>'
        '<version>1.0</version><sdf version="1.8">model.sdf</sdf>'
        '<description>Original dimensioned urban-survey quadrotor</description></model>\n')


def estimate_inertia():
    """以质量加权重心与平行轴定理复算配置的主机体惯量。"""
    components = []
    for name, (mass, xyz, size) in SETTINGS["body_mass_proxy"].items():
        if name not in ("arm_each", "motor_each"):
            components.append((mass, xyz, size, 0.0))
            continue
        for sign_x, sign_y in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
            yaw = math.atan2(sign_y*.134, sign_x*.08) if name == "arm_each" else 0
            components.append((mass, (sign_x*xyz[0], sign_y*xyz[1], xyz[2]), size, yaw))
    weights = [component[0] for component in components]
    center = np.average([component[1] for component in components], axis=0, weights=weights)
    inertia_tensor = np.zeros((3, 3))
    for mass, xyz, size, yaw in components:
        x, y, z = np.square(size)
        local = np.diag((y+z, x+z, x+y))*mass/12
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))
        displacement = np.asarray(xyz)-center
        inertia_tensor += rotation @ local @ rotation.T
        inertia_tensor += mass*(displacement@displacement*np.eye(3)-np.outer(displacement, displacement))
    return sum(weights), center, inertia_tensor


def dimensions():
    """区分厂商公布的聚合尺寸与人工估算的分部几何。"""
    dims = [
        ("motor_diagonal", .4388, 2 * math.hypot(PHYSICS["rotor_x"], PHYSICS["rotor_y"]), "DJI", "展开后对角电机轴距"),
        ("propeller_diameter", .27432, PHYSICS["rotor_diameter"], "DJI", "10.8 inch"),
        ("length_without_props", .307, .3005, "DJI", "外形长度按机尾至镜片前缘"),
        ("width_without_props", .3875, 2 * (PHYSICS["rotor_y"] + .01205), "DJI", "电机外边缘"),
        ("height_without_props", .1495, .156, "DJI", "机脚及桨毂"),
        ("arm_attachment_to_axis", "", math.hypot(.08, PHYSICS["rotor_y"]-.048), "估算", "未独立实测"),
        ("foot_lowest", "", -.085, "估算", "相对机体原点"),
        ("gimbal_lowest", "", -.079, "估算", "相对机体原点"),
    ]
    with (MODEL / "dimensions.csv").open("w") as stream:
        out = csv.writer(stream, lineterminator="\n")
        out.writerow(("part", "reference_m", "model_m", "relative_error", "source", "note"))
        for name, reference, value, source, note in dims:
            error = abs(value/reference-1) if reference else ""
            out.writerow((name, reference, value, error, source, note))


if __name__ == "__main__":
    mass, center, tensor = estimate_inertia()
    assert np.isclose(mass+4*PHYSICS["rotor_mass_each"], PHYSICS["mass"])
    assert np.allclose(center, PHYSICS["center_of_mass_flu"], atol=1e-10)
    assert np.allclose(tensor.diagonal(), PHYSICS["inertia_body"], atol=1e-10)
    assert np.allclose(tensor[[0, 0, 1], [1, 2, 2]], PHYSICS["products_of_inertia"], atol=1e-10)
    make_model()
    dimensions()
