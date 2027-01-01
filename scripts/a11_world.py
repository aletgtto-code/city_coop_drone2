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
from a11_routes import CASES, references, record, terrain_height

WORLD="subject2_a11_witness"
ASSETS=ROOT/"world/assets"
TEXTURES=ASSETS/"textures"
GROUPS={
    "z1": {"W1_climb_over_wall","W2_high_sidestep_wall","W2_post_debris","z1_streetscape"},
    "z2": {"slab_structures"},
    "z3": {"corner_occluder_bldg","traffic_vehicle","ped_cross","ped_pause"},
    "z4": {"z4_ruins_sequence"},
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


def facade(world,definition):
    """保留 A02 楼体包络，在壳面内组装灰泥、窗带和顶部女儿墙。"""
    ident=definition["id"]
    x0,x1,y0,y1=(float(definition[key]) for key in ("x_min","x_max","y_min","y_max"))
    h=float(definition["height"])
    x,y=(x0+x1)/2,(y0+y1)/2
    w,d=x1-x0,y1-y0
    model=child(world,"model",name=ident)
    child(model,"static","true")
    b=child(model,"link",name="shell")
    base=geometry(b,"visual","plaster",(x,y,(h-.28)/2,0,0,0),"box",(w-.06,d-.06,h-.28))
    material(base,"facade_concrete")
    geometry(b,"collision","A02_hull",(x,y,h/2,0,0,0),"box",(w,d,h))
    for edge in (-1,1):
        geometry(b,"visual",f"roof_{edge}",(x,y+edge*(d/2-.14),h-.14,0,0,0),"box",
                 (w,.28,.28),(.38,.39,.37))
        for floor,z in enumerate(np.arange(3.,h-1.3,3.15)):
            geometry(b,"visual",f"band_y_{floor}_{edge}",(x,y+edge*(d/2-.016),z,0,0,0),
                     "box",(w-.8,.03,1.15),(.19,.31,.37))
            geometry(b,"visual",f"band_x_{floor}_{edge}",(x+edge*(w/2-.016),y,z,0,0,0),
                     "box",(.03,d-.8,1.15),(.19,.31,.37))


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
        top=10.65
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
            elif name=="corner_occluder_bldg":
                # A02 主楼覆盖样板楼体的大部分；只保留 y=52—53.5 的分离附楼。
                link=model.find("link")
                for node_child in list(link):
                    link.remove(node_child)
                annex=geometry(link,"visual","annex",(97.5,52.75,12.,0,0,0),"box",(17.,1.50,24.))
                material(annex,"facade_concrete")
            world.append(model)
    # 城区原类灾损、行人与车辆直接复用 A10 同源层；路面与 A02 建筑壳已分件生成。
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
