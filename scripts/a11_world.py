#!/usr/bin/env python3
"""以 A02 绝对坐标装配 A10 同源几何，起飞前一次性选择验收布局。"""
import argparse
from copy import deepcopy
import csv
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from a08_generate_airframe import MODEL, ROOT, child, fmt, geometry, write_xml
from a08_world import ROLES, SITE, attach_controller, base_world, look_at
from a09_world import ACTORS, OVERLAYS, camera_sensor, relative_camera
from a10_geometry import area_models, refine_world, visual_collision
from a04_build_wall_zone import render_zone_buildings
from a11_routes import CASES, references, record, terrain_height

WORLD="subject2_a11_witness"
ASSETS=ROOT/"world/assets"
TEXTURES=ASSETS/"textures"
GROUPS={
    "z1": {"W1_climb_over_wall","W2_high_sidestep_wall","W2_post_debris","z1_streetscape",
           "w1_north_collapse","w2_south_collapse","w1_source_spall","w2_source_spall"},
    "z2": {"slab_structures","s1_west_tear","s2_west_tear","s3_west_tear","s3_lower_west_tear"},
    "z3": {"traffic_vehicle","ped_cross","ped_pause"},
    "z4": {"z4_ruins_sequence","r1_from_north","r2_from_north","r3_from_north","r3_from_northeast"},
}


def material(visual,base,roughness=.85):
    """铺装和灰泥沿用 A03 PBR，保持米制 UV。"""
    node=visual.find("material")
    if node is None:
        node=child(visual,"material")
    child(node,"ambient","0.70 0.70 0.70 1")
    child(node,"diffuse","0.70 0.70 0.70 1")
    metal=child(child(node,"pbr"),"metal")
    for knob,suffix in (("albedo","albedo"),("normal","normal"),("roughness","rough")):
        path=TEXTURES/f"{base}_{suffix}.png"
        if path.is_file():
            child(metal,knob+"_map",path.as_uri())
    child(metal,"roughness",roughness)
    child(metal,"metalness",.025)


def terrain_mesh(world,directory):
    """同一地面采样网格生成视觉和实体三角面，坡道绝对坐标可重复。"""
    path=ROOT/"world/base/road_surface.npz"
    with np.load(path) as terrain:
        mask=terrain["road_mask"]
    model=child(world,"model",name="a11_origin_terrain")
    child(model,"static","true")
    link=child(model,"link",name="surface")
    # 1 m 三角网覆盖 0–160 × 0–120 m。路缘按 A02 掩码分材质，面不重叠。
    xs,ys=np.meshgrid(np.arange(161),np.arange(121))
    zs=terrain_height(xs,ys)
    for pavement in (True,False):
        name="asphalt" if pavement else "ground"
        asset=directory/f"terrain_{name}.obj"
        vertices=zip(xs.flat,ys.flat,zs.flat)
        with asset.open("w") as stream:
            stream.writelines(f"v {x} {y} {z:.7f}\n" for x,y,z in vertices)
            stream.writelines(f"vt {x/6:.6f} {y/6:.6f}\n" for x,y in zip(xs.flat,ys.flat))
            stream.write("vn 0 0 1\n")
            for y in range(120):
                for x in range(160):
                    if bool(mask[2*y+1,2*x+1])!=pavement:
                        continue
                    a=y*161+x+1
                    b,c,d=a+1,a+162,a+161
                    stream.writelines("f "+" ".join(f"{v}/{v}/1" for v in tri)+"\n"
                                      for tri in ((a,b,c),(a,c,d)))
        vis=child(link,"visual",name=name)
        child(child(child(vis,"geometry"),"mesh"),"uri",asset.as_uri())
        if pavement:
            material(vis,"asphalt")
        else:
            node=child(vis,"material")
            child(node,"ambient","0.32 0.34 0.30 1")
            child(node,"diffuse","0.40 0.42 0.36 1")
        link.append(visual_collision(vis))


def building_material(pack, metal=.04):
    """复用通过的 PBR 和绝对坐标灾损装配，保留独立的实体剖面。"""
    from a04_build_wall_zone import pbr_xml
    return pbr_xml(pack, metal)


def facade(world, definition):
    """按 A02 楼号装入真实灾损模型。中东南楼仅实例化一次，承担 Z3 街角遮挡。"""
    model = ET.fromstring(render_zone_buildings((definition["id"],), building_material))
    world.append(model)


def freeze_s2(model,spec):
    """可通行变体将 S1 的分件按 +13 m 映射到 S2 段；原型和封堵另跑。"""
    link=model.find("link")
    if spec=="passable":
        for node in list(link.findall("visual")):
            if node.get("name").startswith("s2_"):
                link.remove(node)
        for node in link.findall("visual"):
            if not node.get("name").startswith("s1_"):
                continue
            copy=deepcopy(node)
            copy.set("name",node.get("name").replace("s1_","s2_pass_",1))
            p=[float(v) for v in copy.findtext("pose").split()]
            p[1]+=13.
            copy.find("pose").text=fmt(p)
            link.append(copy)
    elif spec in ("sealed","low_gap"):
        # 独立反例的屏障占满任务允许横截面，回合开始前冻结。
        bottom=geometry(link,"visual","sealed_base",(24.,60.,.70,0,0,0),"box",(8.2,1.4,1.4))
        material(bottom,"fractured_concrete")
        low=1.40 if spec=="sealed" else 2.20
        top=9.0
        upper=geometry(link,"visual","sealed_cap",(24.,60.,(top+low)/2,0,0,0),"box",
                       (8.2,1.4,top-low))
        material(upper,"fractured_concrete")


def traffic_file(directory,name,callback,offset,stop):
    """同一事件有固定外生时钟，运动停止后保持终态。"""
    path=directory/f"{name}_motion.csv"
    with path.open("w") as stream:
        writer=csv.writer(stream,lineterminator="\n")
        writer.writerow(("t","x","y","z","yaw"))
        for n in range(round((stop+.1)*10)):
            t=n/10
            local=float(np.clip(t-offset,0.,20.))
            writer.writerow((t,*callback(local)))
    return path


def attach_traffic(entity,name,fn,offset,directory,stop):
    x,y,z,yaw=fn(0.)
    old=entity.find("pose")
    if old is not None:
        entity.remove(old)
    child(entity,"pose",fmt((x,y,z,0,0,yaw)))
    fixture=child(entity,"plugin",filename="libsubject2_traffic_fixture.so",
                  name="subject2::TrafficFixture")
    child(fixture,"trajectory",traffic_file(directory,name,fn,offset,stop))


def temporary_gate(t):
    """车辆横置封住低位巡检窗，固定时段后平滑驶离。"""
    u=np.clip((t-10.)/7.,0.,1.)
    return 80.+14*u**3*(10+u*(-15+6*u)),51.,.08,0.


def assembly(world,case,directory,refs,stop):
    """组合同一底图几何，剔除独立样板的重复道路、静态相机与楼体。"""
    spec=CASES[case]
    events=spec.get("events",[])
    family="all" if case=="l5_development" else case[:2]
    terrain_mesh(world,directory)
    for building in SITE["buildings"]:
        facade(world,building)
    offset=0.
    if case=="l5_development":
        # 外生偏置由路线计划决定，不从飞行表现动态修改。
        near=np.flatnonzero((abs(refs["L"][:,2]-45.5)<1e-8)&(abs(refs["L"][:,1]-80.)<1e-8))
        offset=max(0.,float(refs["L"][near[0],0])-5.)
    for zone,names in GROUPS.items():
        if family not in (zone,"all"):
            continue
        for node in area_models(zone).findall("model"):
            name=node.get("name")
            if name not in names or name in OVERLAYS:
                continue
            model=deepcopy(node)
            if name in ACTORS and name not in events:
                if name=="traffic_vehicle" and "temporary_blocker" in events:
                    model.set("name","temporary_blocker")
                    attach_traffic(model,"temporary_blocker",temporary_gate,0.,directory,stop)
                else:
                    continue
            elif name in ACTORS:
                attach_traffic(model,name,ACTORS[name],offset,directory,stop)
            elif name=="slab_structures":
                freeze_s2(model,spec["layout"])
            world.append(model)
    # 城区原类灾损、行人与车辆直接复用 A10 同源层；路面与 A02 楼体已按灾损碰撞件装配。
    city_models={"a11_origin_terrain",*(b["id"] for b in SITE["buildings"])}
    layer=ET.Element("world")
    for model in world.findall("model"):
        if model.get("name") not in city_models:
            layer.append(model)
    refine_world(layer)
    return offset


def compose(directory,case,*,cameras=False,fast=False,camera_rate=.85):
    """生成可冷启动的双机见证世界。仅相机证据模式启用渲染系统。"""
    directory.mkdir(parents=True,exist_ok=True)
    graph={role:[] for role in ROLES}
    refs=references(case,graph)
    stop=max(rows[-1,0] for rows in refs.values())+3.
    sdf=base_world()
    world=sdf.find("world")
    world.set("name",WORLD)
    for model in world.findall("model"):
        world.remove(model)
    offset=assembly(world,case,directory,refs,stop)
    factor=camera_rate if cameras else 1.
    phys=world.find("physics")
    phys.find("real_time_factor").text="0" if fast else str(factor)
    phys.find("real_time_update_rate").text="0" if fast else str(100*factor)
    initial=refs["L"][0,1:4]
    world.find("gui/plugin/camera_pose").text=fmt(look_at(initial+np.array((25.,-36.,31.)),
                                                       initial+np.array((13.,3.,1.))))
    if cameras:
        plugin=child(world,"plugin",filename="ignition-gazebo-sensors-system",
                     name="ignition::gazebo::systems::Sensors")
        child(plugin,"render_engine","ogre2")
        cm=child(world,"model",name="diagnostic_overview")
        child(cm,"static","true")
        link=child(cm,"link",name="anchor")
        camera_sensor(link,"overview","/a09/overview",(*initial[:2],46.,0.,math.pi/2,0.),False)
    for include in world.findall("include"):
        role=include.findtext("name")
        start=refs[role][0]
        model=ET.parse(MODEL/"model.sdf").getroot()
        if cameras:
            mount,pitch=relative_camera(role)
            body=model.find(".//link[@name='body']")
            camera_sensor(body,role,f"/{role}/camera",(*mount,0.,pitch,0.))
        source=directory/f"quad_{role}.sdf"
        write_xml(model,source)
        include.find("uri").text=source.as_uri()
        include.find("pose").text=fmt((*start[1:4],0.,0.,start[-1]))
        path=directory/f"{role}_reference.csv"
        record(path,refs[role])
        plugin=include.find("plugin")
        child(plugin,"reference_path",path)
        if role == "H":
            # 参考进度由 L 提供，物理插件在同一步读取 L 实际机位并在滞后时回防。
            child(plugin,"coordination_leader","L")
            child(plugin,"leader_reference_path",directory/"L_reference.csv")
        child(plugin,"trace",directory/f"{role}_trace.csv")
        child(plugin,"contact_log",directory/f"{role}_contacts.csv")

    world_file=directory/"witness_world.sdf"
    write_xml(sdf,world_file)
    mission=CASES[case]
    samples=(1.,round(float(refs["L"][-1,0])*.55,1),round(float(refs["L"][-1,0]),1))
    if case in ("z4_east","z4_west"):
        samples=(1.,round(float(refs["L"][-1,0])*.55,1),round(float(refs["H"][-1,0]),1))
    metadata=dict(case=case,layout=mission["layout"],expected=mission.get("verdict","complete"),
                  camera_samples_s=samples,
                  stop_s=float(stop),planned_endpoint_t_s={role:float(refs[role][-1,0]) for role in ROLES},
                  traffic_offset_s=offset,cameras=cameras,real_time_factor=0. if fast else factor)
    (directory/"mission.json").write_text(json.dumps(metadata,indent=2)+"\n")
    # 有序三维节点与停等边交给独立裁判；相机和策略主题不发布此表。
    (directory/"route_graph.json").write_text(json.dumps({"enu_time_graph":graph,"event_offset_s":offset},
                                                         indent=2)+"\n")
    return world_file


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case",choices=CASES,default="z1")
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--cameras",action="store_true")
    parser.add_argument("--fast",action="store_true")
    parser.add_argument("--camera-rate",type=float,default=.85)
    args=parser.parse_args()
    if not .25<=args.camera_rate<=2.:
        parser.error("camera-rate 必须在 0.25–2.0")
    compose(args.output.resolve(),args.case,cameras=args.cameras,fast=args.fast,camera_rate=args.camera_rate)


if __name__=="__main__":
    main()
