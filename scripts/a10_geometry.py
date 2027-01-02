#!/usr/bin/env python3
"""将 A09 的可见实体逐件转为同源碰撞体，路面涂装与裁判标识除外。"""
from copy import deepcopy
import csv
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from a08_generate_airframe import MODEL, ROOT
from a09_verify_optics import pose, surface
from a09_world import OVERLAYS, SOURCES


def shapes(node):
    """在模型坐标下读取两个 A08/A09 共用的几何与姿态约定。"""
    for link in node.findall("link"):
        base, orientation = pose(link)
        for part in link.findall("collision"):
            offset, rot = pose(part)
            yield (part.find("geometry")[0], base+orientation.apply(offset), orientation*rot)


def point_support(geometry, direction):
    """盒体、椭球与圆柱使用解析支撑点，细分网格用真实极值面的质心。"""
    kind = geometry.tag
    if kind == "box":
        half = np.fromstring(geometry.findtext("size"), sep=" ")/2
        return np.sign(direction)*half
    if kind == "cylinder":
        radius = float(geometry.findtext("radius"))
        n = np.linalg.norm(direction[:2])
        p = np.zeros(3)
        if n>1e-12:
            p[:2] = direction[:2]*radius/n
        p[2] = np.sign(direction[2])*float(geometry.findtext("length"))/2
        return p
    if kind == "capsule":
        tip = direction/np.linalg.norm(direction)*float(geometry.findtext("radius"))
        tip[2] += np.sign(direction[2])*float(geometry.findtext("length"))/2
        return tip
    if kind == "ellipsoid":
        radius = np.fromstring(geometry.findtext("radii"),sep=" ")
    elif kind == "sphere":
        radius = np.full(3,float(geometry.findtext("radius")))
    elif kind in ("mesh","plane"):
        wrapper=ET.Element("geometry"); wrapper.append(deepcopy(geometry))
        vertices=np.unique(surface(wrapper).reshape((-1,3)),axis=0)
        value=vertices@direction
        return vertices[np.isclose(value,value.max(),atol=1e-7,rtol=0)].mean(axis=0)
    else:
        raise ValueError(f"未知碰撞支撑几何 {kind}")
    return radius**2 * direction/np.linalg.norm(radius*direction)


def support(parts, direction):
    """组合几何取全机/障碍的全局支撑极值。"""
    candidate = [translation+rotation.apply(point_support(shape,rotation.inv().apply(direction)))
                 for shape,translation,rotation in parts]
    return max(candidate,key=lambda point:float(point@direction))


def vehicle():
    return ET.parse(MODEL/"model.sdf").getroot()


def physical(visual):
    """剔除无厚度标线与裁判图层，其余实体保持视觉/碰撞同源。"""
    tag=visual.get("name")
    uri=visual.findtext("geometry/mesh/uri","")
    return "marking_" not in uri and not tag.startswith(("dy_", "dyn_"))


def visual_collision(visual):
    """只复制姿态和实体几何。关联由名称稳定反查，原始视觉不变。"""
    collision=ET.Element("collision",name=f"a10_{visual.get('name')}")
    for name in ("pose","geometry"):
        element=visual.find(name)
        if element is not None:
            collision.append(deepcopy(element))
    return collision


def refine_world(world):
    """供 A11 复用的实心几何层。实体状态、TF、光照和相机保持不变。"""
    for model in world.findall("model"):
        if model.get("name") in OVERLAYS or model.find(".//sensor") is not None:
            continue
        for link in model.findall("link"):
            source=[v for v in link.findall("visual") if physical(v)]
            if not source:
                continue
            for old in link.findall("collision"):
                link.remove(old)
            for visual in source:
                link.append(visual_collision(visual))


def area_models(zone):
    source=ROOT/"world/zones"/f"{SOURCES[zone]}.sdf"
    return ET.parse(source).find("world")


def selected_visual(zone,model_id,visual_id):
    model=area_models(zone).find(f"model[@name='{model_id}']")
    visual=model.find(f".//visual[@name='{visual_id}']")
    if visual is None:
        raise ValueError((zone,model_id,visual_id))
    return deepcopy(visual)


def collision_manifest(destination):
    """列出旧包络误差与新可视/碰撞同源差值，抽查值仅在真实相应面解释。"""
    records=[]
    axes=np.vstack((np.eye(3),-np.eye(3)))
    for zone in ("z1","z2","z3","z4"):
        original=area_models(zone)
        aligned=deepcopy(original)
        refine_world(aligned)
        for model in original.findall("model"):
            if model.get("name") in OVERLAYS or model.find(".//sensor") is not None:
                continue
            identifier=model.get("name")
            old=list(shapes(model))
            # 原资产包络只需求一次；每个视觉件仍独立比对新碰撞面。
            old_support=np.array([ax@support(old,ax) for ax in axes]) if old else None
            counterpart=aligned.find(f"model[@name='{identifier}']")
            for link in model.findall("link"):
                new_link=counterpart.find(f"link[@name='{link.get('name')}']")
                position,rot=pose(link)
                for visual in link.findall("visual"):
                    name=visual.get("name")
                    active=physical(visual)
                    if active:
                        shadow=new_link.find(f"collision[@name='a10_{name}']")
                        assert ET.tostring(visual.find("geometry"))==ET.tostring(shadow.find("geometry"))
                        points=[]
                        for node in (visual,shadow):
                            p,q=pose(node)
                            spec=[(node.find("geometry")[0],position+rot.apply(p),rot*q)]
                            points.append(np.array([axis@support(spec,axis) for axis in axes]))
                        old_difference=max(abs(old_support-points[0])) if old_support is not None else ""
                        difference=float(np.max(abs(points[0]-points[1])))
                        if difference > .05:
                            raise ValueError((zone, identifier, name, difference))
                    else:
                        old_difference=difference=""
                    records.append(dict(zone=zone,asset_id=identifier,visual_id=name,
                                        active_collision=f"a10_{name}" if active else "",
                                        geometry=visual.find("geometry")[0].tag,
                                        original_asset_envelope_difference_m=old_difference,
                                        aligned_surface_difference_m=difference,
                                        disposition="same_geometry" if active else "paint"))
    with Path(destination).open("w") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(records[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)
    return records


if __name__=="__main__":
    collision_manifest(ROOT/"world/collision_manifest.csv")
