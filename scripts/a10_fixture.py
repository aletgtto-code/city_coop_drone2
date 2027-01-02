#!/usr/bin/env python3
"""A10 可重放的隔离碰撞夹具。真实模型自由积分，核对同源表面上的接触。"""
import argparse
from copy import deepcopy
import csv
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from a08_generate_airframe import MODEL, PHYSICS, SETTINGS, child, fmt, write_xml
from a08_world import attach_controller
from a08_world import base_world, look_at
from a09_verify_optics import pose, surface
from a10_geometry import point_support, selected_visual, shapes, support, vehicle, visual_collision
from a10_geometry import ROOT

WORLD="subject2_a10_contact"
T=0.60
RANGES=SETTINGS["limits"]
# 区、实体、可视件、自由空间侧的外法线、探针速度、目标速度。
# 两个侧缝样本从同一通道的相反两侧入射，测试不同旋翼接触情况。
SITES={
    "wall_crest": ("z1","W1_climb_over_wall","v_s",(0,0,1),1.5,0.),
    "rubble_edge": ("z1","W1_climb_over_wall","b1",(-1,0,0),3.,0.),
    "slab_underside": ("z2","slab_structures","s1_deck",(0,0,-1),1.5,0.),
    "narrow_underside": ("z2","slab_structures","s2_drop",(0,0,-1),1.5,0.),
    "gap_west": ("z2","slab_structures","s2_pw",(1,0,0),3.,0.),
    "gap_east": ("z2","slab_structures","s2_pe",(-1,0,0),3.,0.),
    "ground": ("z1","z1_roadway","rd_40",(0,0,1),1.5,0.),
    "corner": ("z3","corner_occluder_bldg","retained_core",(0,-1,0),3.,0.),
    "moving_body": ("z3","traffic_vehicle","body",(0,1,0),3.,4.9),
    "moving_wheel": ("z3","traffic_vehicle","wheels",(0,1,0),3.,4.9),
    "sequence_crest": ("z4","z4_ruins_sequence","v_s_R2_ruin",(0,0,1),1.5,0.),
    # 使用本轮实际破损网格与新高度的封顶件，额外验证交接面的接触。
    "w2_crest": ("z1","W2_high_sidestep_wall","v_top",(0,0,1),1.5,0.),
    "slab_cap": ("z2","slab_structures","s1_up",(0,0,1),1.5,0.),
    "damaged_roof": ("z4","BLDG_IE_N","tilted_roof_break",(0,0,1),1.5,0.),
    "two_aircraft": (None,None,None,(-1,0,0),3.,5.),
}
KINDS=("safe","close","touch")
COLOR={"safe":(.07,.6,.34),"close":(.91,.54,.11),"touch":(.83,.16,.15)}


def drift_plugin(model, velocity, glide, name, directory):
    # 只有受控的隔离撞击实验使用瞬时初速；之后每一物理步由 DART 更新。
    plugin=child(model,"plugin",filename="libsubject2_contact_probe.so",name="subject2::ContactProbe")
    child(plugin,"velocity_enu",fmt(velocity))
    child(plugin,"glide_enu",fmt(glide))
    child(plugin,"stop_s",T)
    child(plugin,"mass",PHYSICS["mass"])
    reference=ET.Element("reference")
    attach_controller(reference,"L")
    child(plugin,"center_flu",reference.findtext("vehicle_center_of_mass"))
    child(plugin,"trace",directory/f"{name}.csv")


def add_drone(world, name, xyz, angles, velocity, directory, glide=(0.,0.,0.)):
    model=child(world,"include")
    child(model,"name",name)
    child(model,"uri",(MODEL/"model.sdf").as_uri())
    child(model,"pose",fmt((*xyz,*angles)))
    drift_plugin(model,velocity,glide,name,directory)


def tile_marker(world, tile, kind, name):
    """彩色地面刻线为非碰撞引导层，和同源资产碰撞件隔离。"""
    from a08_generate_airframe import geometry
    model=child(world,"model",name=f"guide_{name}")
    child(model,"static","true")
    link=child(model,"link",name="guide")
    xyz=tile+(0,-3.5,-.9)
    geometry(link,"visual","tape",(*xyz,0,0,0),"box",(7,.20,.02),COLOR[kind])


def build(directory, selected, dt=.01, fast=False):
    """将实际源几何和两架构型相同的无人机放进隔离格，分别证实三类结果。"""
    directory.mkdir(parents=True,exist_ok=True)
    template=base_world()
    world=template.find("world")
    world.set("name",WORLD)
    for name in ("model","include"):
        for node in list(world.findall(name)):
            world.remove(node)
    world.find("gravity").text="0 0 0"
    world.find("physics/max_step_size").text=str(dt)
    world.find("physics/real_time_update_rate").text="0" if fast else str(.35/dt)
    world.find("physics/real_time_factor").text="0" if fast else "0.35"
    view=world.find("gui/plugin/camera_pose")
    view.text=fmt(look_at((15,-18,11),(0,0,4)))
    body=list(shapes(vehicle().find("model")))
    body_xy=RANGES["hull_radius_m"]
    body_z=RANGES["hull_half_height_m"]
    cases=[]
    all_sites=tuple(SITES) if selected=="all" else (selected,)
    for index,site in enumerate(all_sites):
        zone,entity,source,normal,speed,target_speed=SITES[site]
        normal=np.asarray(normal,dtype=float)
        # 地面与板底用纵向倾角，车侧和窄缝用横滚，使桨尖首先触边。
        angles=(.10,.12,.22) if site!="two_aircraft" else (0.,0.,0.)
        rot=Rotation.from_euler("xyz",angles)
        probe_tip=rot.apply(support(body,rot.inv().apply(-normal)))
        if source:
            visual=selected_visual(zone,entity,source)
            visual_local,rot_visual=pose(visual)
            geometry=visual.find("geometry")[0]
            # 归一化局部夹具坐标，形状、姿态、原始网格拓扑均保持。
            local_tip=rot_visual.apply(point_support(geometry,rot_visual.inv().apply(normal)))
            if site=="moving_wheel":
                # 左侧前后轮的最外点不连通，选前轮的真实胎侧而不是取跨轮平均。
                parent=ET.Element("geometry"); parent.append(deepcopy(geometry))
                points=rot_visual.apply(surface(parent).reshape(-1,3))
                front=points[points[:,0]>0]
                values=front@normal
                local_tip=np.unique(front[np.isclose(values,values.max(),atol=1e-7,rtol=0)],axis=0).mean(axis=0)
            margin=RANGES["traffic_margin_m"] if target_speed else RANGES["static_margin_m"]
            target_extra=0.
            inward=rot_visual.apply(point_support(geometry,rot_visual.inv().apply(-normal)))
            target_thickness=float((local_tip-inward)@normal)
        else:
            visual=None
            local_tip=support(body,normal)
            target_thickness=float((local_tip-support(body,-normal))@normal)
            margin=RANGES["inter_vehicle_margin_m"]
            target_extra=(body_xy*np.linalg.norm(normal[:2])+body_z*abs(normal[2]))-local_tip@normal
        radial=(body_xy*np.linalg.norm(normal[:2])+body_z*abs(normal[2]))
        overhang=radial-(-normal@probe_tip)+target_extra
        for column,kind in enumerate(KINDS):
            name=f"{site}_{kind}"
            # 单场景 GUI 展示三类夹具。批量时夹具之间留足距离以隔离碰撞对。
            tile=np.array((0.,(column-1)*(56. if site=="corner" else 12.),4.)) if selected!="all" else np.array((index*84.,(column-1)*72.,4.))
            tail=margin+max(0.,overhang)+.16 if kind=="safe" else (.10 if kind=="close" else -.24)
            gap=tail+(speed+target_speed)*T
            actor=f"target_{name}"
            probe=f"probe_{name}"
            if visual is None:
                add_drone(world,actor,tile,(0,0,0),normal*target_speed,directory)
            else:
                model=child(world,"model",name=actor)
                child(model,"static","true")
                child(model,"pose",fmt((*tile,0,0,0)))
                link=child(model,"link",name="surface")
                view_part=deepcopy(visual)
                location=view_part.find("pose")
                if location is None:
                    location=child(view_part,"pose")
                location.text=fmt((0.,0.,0.,*rot_visual.as_euler("xyz")))
                link.append(view_part)
                link.append(visual_collision(view_part))
                if target_speed:
                    # 移动车身/车轮沿近端局部法线，速度覆盖 A06 实测并略保守。
                    path=directory/f"{actor}_motion.csv"
                    with path.open("w") as stream:
                        writer=csv.writer(stream)
                        writer.writerow(("t","x","y","z","yaw"))
                        for t in (0.,T,1.3):
                            writer.writerow((t,*(tile+normal*target_speed*min(T,t)),0.))
                    fixture=child(model,"plugin",filename="libsubject2_traffic_fixture.so",
                                  name="subject2::TrafficFixture")
                    child(fixture,"trajectory",path)
            start=tile+local_tip-probe_tip+normal*gap
            tangent=np.cross(normal,(0,0,1)) if abs(normal[2])<.5 else np.array((1.,0.,0.))
            glide=tangent if kind!="touch" else np.zeros(3)
            add_drone(world,probe,start,angles,-normal*speed,directory,glide)
            tile_marker(world,tile,kind,name)
            cases.append(dict(case=name,site=site,kind=kind,probe=probe,actor=actor,source=source,
                              source_entity=entity,zone=zone,normal=normal.tolist(),anchor=(tile+local_tip).tolist(),
                              source_anchor_in_model=(visual_local+local_tip).tolist() if source else local_tip.tolist(),
                              glide_enu=glide.tolist(),
                              start=start.tolist(),angles=angles,probe_speed=speed,actor_speed=target_speed,
                              nominal_stop_s=T,initial_gap_m=gap,expected_end_gap_m=tail,
                              safety_m=margin,outer_extra_m=overhang,target_thickness_m=target_thickness,dt_s=dt))
    path=directory/"contact_world.sdf"
    write_xml(template,path)
    (directory/"cases.json").write_text(json.dumps(cases,indent=2)+"\n")
    return path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture",choices=(*SITES,"all"),default="slab_underside")
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--step",type=float,choices=(.01,.005),default=.01)
    parser.add_argument("--fast",action="store_true")
    args=parser.parse_args()
    build(args.output.resolve(),args.fixture,args.step,args.fast)


if __name__=="__main__":
    main()
