#!/usr/bin/env python3
"""独立检验 DART 原始航迹、保守包络、事件等待与顺序，拒绝以规划线代替见证。"""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from a08_generate_airframe import ROOT, SETTINGS
from a08_verify_flight import environment, trace
from a09_verify_optics import pose
from a09_world import ACTORS, CAMERAS, relative_camera
from a10_geometry import shapes, support
from a11_routes import CASES, record, references, terrain_height
from a11_world import compose, temporary_gate

LIMITS=SETTINGS["limits"]
R=LIMITS["hull_radius_m"]
H=LIMITS["hull_half_height_m"]
PHYSICAL_DT=.01
AXES=np.eye(3)
SKELETON=np.array(((14.,24.),(80.,24.),(80.,60.),(136.,60.),(136.,96.),(24.,96.),(24.,32.)))
GATES={
    "z1": [("climb_W1",0,48.,1,4.96,10.),("bypass_W2",0,62.5,1,1.,9.99),
           ("restore",0,75.,1,1.65,2.35)],
    "z2_s1_s3":[("underside_S1",1,48.,1,1.2,2.5),("S2_passable",1,61.,1,1.2,2.5),
                 ("under_S3",1,72.,1,1.2,2.5)],
    "z3_cross":[("cross_after_wait",1,50.,1,1.,2.6),("leave_junction",1,70.,1,1.,2.6)],
    "z3_pause":[("cross_after_wait",1,50.,1,1.,2.6),("pause_crossing_release",1,72.,1,1.,2.6)],
    "z3_vehicle":[("junction_reopen",1,59.,1,1.,2.6),("branch_end",0,94.,1,1.,2.6)],
    "z3_temporary":[("blocker_release",1,51.,1,1.,2.6),("branch_end",0,94.,1,1.,2.6)],
    "z4_east":[("R1",0,48.5,1,4.9,8.),("R2",0,63.5,1,5.91,8.),("long_gap",0,81.,1,1.65,2.35),
               ("R3",0,101.,1,4.22,8.)],
    "z4_west":[("R3",0,101.,-1,4.22,8.),("long_gap",0,82.,-1,1.65,2.35),
               ("R2",0,63.5,-1,5.91,8.),("R1",0,48.5,-1,4.9,8.)],
}


def columns(rows,names):
    return np.column_stack([rows[n] for n in names])


def boxes(path):
    """用可复算的同源碰撞几何外包范围保守下界；地面和动态件在检查中另算。"""
    tree=ET.parse(path)
    boxes=[]
    for model in tree.findall("world/model"):
        name=model.get("name")
        if name=="a11_origin_terrain" or name in (*ACTORS,"temporary_blocker"):
            continue
        position,rotation=pose(model)
        for shape,local,r in shapes(model):
            part=[(shape,position+rotation.apply(local),rotation*r)]
            minimum=[support(part,-axis)@axis for axis in AXES]
            maximum=[support(part,axis)@axis for axis in AXES]
            boxes.append((name,np.asarray(minimum),np.asarray(maximum)))
    return boxes


def cylinder_clearance(position,lo,hi):
    """水平圆盘和垂直区间至轴对齐保守盒的有符号余距。"""
    d=np.maximum(lo-position,position-hi)
    outside=np.maximum(d[:,:2],0.)
    xy=np.linalg.norm(outside,axis=1)-R
    inside=np.max(d[:,:2],axis=1)<0
    xy[inside]+=np.max(d[inside,:2],axis=1)
    z=d[:,2]-H
    positive=np.column_stack((np.maximum(xy,0),np.maximum(z,0)))
    return np.where((xy>0)|(z>0),np.linalg.norm(positive,axis=1),np.maximum(xy,z))


def measure_static(raw,obstacles,role):
    t=raw["t"]
    pos=columns(raw,"xyz")
    floor=float(np.min(pos[:,2]-H-terrain_height(pos[:,0],pos[:,1])))
    clearance=floor
    strict=min(floor-LIMITS["static_margin_m"],1000.)
    governing="terrain"
    first=None
    for group,lo,hi in obstacles:
        d=cylinder_clearance(pos,lo,hi)
        n=float(d.min())
        if n<clearance:
            governing=group
            clearance=n
        required=2.0 if role=="H" and (group.startswith("BLDG") or group=="corner_occluder_bldg") else .30
        # 一帧的最坏表面位移取相邻段一半，覆盖两个离散采样中间。
        residue=d-required-(.020 if role=="H" else .014)
        strict=min(strict,float(residue.min()))
        misses=np.flatnonzero(residue<0.)
        if misses.size:
            violation=float(t[misses[0]])
            if first is None or violation<first[0]:
                first=(violation,group)
    return clearance, strict, governing, first


def dynamic_distance(raw,events,offset):
    """按固定外生时程推导旋转车辆的保守包络，不使用预测的策略到达时刻。"""
    position=columns(raw,"xyz")
    t=raw["t"]
    best=math.inf
    info=None
    for name in events:
        fn=temporary_gate if name=="temporary_blocker" else ACTORS[name]
        sample_t=np.linspace(0,20,201)
        data=np.asarray([fn(float(v)) for v in sample_t])
        values=np.column_stack([np.interp(t-offset,sample_t,data[:,i]) for i in range(3)])
        car=name in ("traffic_vehicle","temporary_blocker")
        radius=math.hypot(2.29,.96) if car else .26
        dz=np.maximum(values[:,2]-position[:,2],position[:,2]-(values[:,2]+1.81))-H
        xy=np.linalg.norm(position[:,:2]-values[:,:2],axis=1)-R-radius
        gap=np.where((xy>0)|(dz>0),np.hypot(np.maximum(xy,0),np.maximum(dz,0)),np.maximum(xy,dz))
        if gap.min()<best:
            i=int(gap.argmin())
            best=float(gap[i])
            info=(name,float(t[i]))
    return best,info


def corridor_xy(position):
    """核验实际坐标到冻结街道中轴的距离，通过转角采用相邻段并集。"""
    lines=np.array((
        ((14,24),(146,24)),((24,24),(24,96)),((80,24),(80,96)),
        ((80,60),(136,60)),((136,24),(136,96)),((24,96),(136,96))))
    distances=[]
    for a,b in lines:
        v=b-a
        k=np.clip((position-a)@v/(v@v),0.,1.)
        distances.append(np.linalg.norm(position-(a+k[:,None]*v),axis=1))
    return np.min(distances,axis=0)


def gate_rows(case,raw):
    """门序只由仿真实际位姿判定；不把脚本预计时间抄成通过时刻。"""
    definitions=GATES.get(case,[])
    if case=="l5_development":
        definitions=[*GATES["z1"],("Z3_enter",1,45.49,1,1.0,2.6),
                     ("Z3_leave",0,95.,1,1.0,2.6),("slope",0,135.9,1,3.4,3.85),
                     ("turn_north_to_west",0,129.,-1,1.6,2.4),*GATES["z4_west"],
                     ("Z2_S3_south",1,72.,-1,1.,2.7),("Z2_S2_south",1,61.,-1,1.,2.7),
                     ("Z2_S1_south",1,48.,-1,1.,2.7),("end",1,32.18,-1,1.55,2.30)]
    seen=0
    rows=[]
    for name,axis,threshold,direction,lo,hi in definitions:
        coord=raw["x" if axis==0 else "y"]
        difference=(coord-threshold)*direction
        candidates=np.flatnonzero((np.arange(len(raw))>=seen)&(difference>=0)&(difference<.190)&
                                  (raw["z"]>=lo)&(raw["z"]<=hi))
        if candidates.size:
            seen=int(candidates[0])
            rows.append(dict(case=case,gate=name,t_s=raw["t"][seen],x=raw["x"][seen],
                             y=raw["y"][seen],z=raw["z"][seen],status="PASS"))
        else:
            rows.append(dict(case=case,gate=name,t_s="",x="",y="",z="",status="FAIL"))
    return rows


def sight_h(raw,target,watch,scene):
    """从实际 H 机体姿态重算 A09 光学视锥和首个建筑遮挡。"""
    mount,pitch=relative_camera("H")
    p=np.array([raw[field][watch] for field in "xyz"])
    body=Rotation.from_quat([raw[field][watch] for field in ("qx","qy","qz","qw")])
    optical=body*Rotation.from_euler("y",pitch)
    eye=p+body.apply(mount)
    vector=np.asarray(target)-eye
    x,y,z=optical.inv().apply(vector)
    tan=math.tan(CAMERAS["hfov_rad"]/2)
    inside=(.15<x<250 and abs(y)<=x*tan and abs(z)<=x*tan*540/960)
    if not inside:
        return "outside"
    for _,lower,upper in scene:
        along=np.abs(vector)>1e-10
        if np.any(~along&((eye<lower)|(eye>upper))):
            continue
        first=np.full(3,-np.inf)
        last=np.full(3,np.inf)
        lead=(lower[along]-eye[along])/vector[along]
        tail=(upper[along]-eye[along])/vector[along]
        first[along],last[along]=np.minimum(lead,tail),np.maximum(lead,tail)
        if max(0.,first.max())<min(1.,last.min()):
            return "occluded"
    return "visible"


def blocked_proof(case,raw):
    """两类永久封堵有横截面证明，S2 原型只签见证所拒绝的中心候选。"""
    if case=="z2_s2_wait":
        gap=.25
        certificate="S2 中心 2 m 高候选距上方障碍 ≤0.25m，低于 0.53m 外包+静态余距；原型其它走法未签发"
    elif case=="z2_sealed":
        gap=0.
        certificate="y=60 处实体宽 8.2m，覆盖 6m 名义走廊，全高度封死至 10.65m"
    else:
        gap=.80
        certificate="y=60 处实体宽 8.2m，高至 10.65m；唯一 0.80m 夹缝小于 1.06m 安全需求"
    return dict(case=case,kind="primary_path_reject" if case=="z2_s2_wait" else "infeasible_section",
                gap_m=gap,proof=certificate,end_y_m=float(raw["y"][-1]), peak_y_m=float(raw["y"].max()),
                stopped_speed_m_s=float(np.linalg.norm(columns(raw,("vx","vy","vz"))[-1])),
                status="PASS" if raw["y"].max()<57.0 else "FAIL")


def check_case(directory,key,*,reference=None,events=None):
    # A12 用同一验收计算核对冻结父世界中的相同受限航迹。
    spec=CASES[key] if key in CASES else {}
    meta=json.loads((directory/"mission.json").read_text())
    refs=references(key) if reference is None else reference
    active_events=spec.get("events",[]) if events is None else events
    obs=boxes(directory/"witness_world.sdf")
    raw={role:trace(directory,role) for role in ("L","H")}
    assert np.array_equal(raw["L"]["t"],raw["H"]["t"]),key
    gates=gate_rows(key,raw["L"])
    blocked=[]
    sight=[]
    failures=[]
    if spec.get("verdict")=="safe_stop":
        blocked.append(blocked_proof(key,raw["L"]))
    if key in ("z4_east","z4_west"):
        near,far= (0,-101) if key=="z4_east" else (-101,0)
        for demand,index,correct,other in (
                ("P1",near,(104.,60.,1.),(108.,96.,1.5)),("P2",far,(108.,96.,1.5),(104.,60.,1.))):
            # H 较 L 先到位时，计时用实际 H 结束时刻而非 L 的秒数。
            if index<0:
                index=int(np.searchsorted(raw["H"]["t"],meta["planned_endpoint_t_s"]["H"]+.8))
                index=min(index,len(raw["H"])-1)
            a=sight_h(raw["H"],correct,index,obs)
            b=sight_h(raw["H"],other,index,obs)
            sight.append(dict(case=key,demand=demand,t_s=raw["H"]["t"][index],
                              requested=a,other=b,status="PASS" if a=="visible" and b!="visible" else "FAIL"))
    data={}
    for role in ("L","H"):
        rows=raw[role]
        t=rows["t"]
        pos=columns(rows,"xyz")
        v=columns(rows,("vx","vy","vz"))
        desire=np.column_stack([np.interp(t,refs[role][:,0],refs[role][:,i]) for i in (1,2,3)])
        drift=np.linalg.norm(pos-desire,axis=1)
        end=float(np.linalg.norm(pos[-1]-desire[-1]))
        static,rel,govern,fail=measure_static(rows,obs,role)
        dynamic,which=dynamic_distance(rows,active_events,meta["traffic_offset_s"])
        contacts=(directory/f"{role}_contacts.csv").read_text().splitlines()
        max_xy=float(np.max(np.linalg.norm(v[:,:2],axis=1)))
        max_z=float(np.max(abs(v[:,2])))
        gap=float(np.max(np.linalg.norm(np.diff(pos,axis=0),axis=1)))
        travel=pos[:,2]-terrain_height(pos[:,0],pos[:,1])
        track_max=float(np.max(corridor_xy(pos[:,:2]))) if role=="L" else 0.
        cap=2.60 if key=="z3_temporary" else 10.0
        valid_band=(travel.min()>=.999 and travel.max()<=cap+.001) if role=="L" else (
                     travel.min()>=14.999 and travel.max()<=25.001)
        if fail: failures.append((role,"static",fail))
        if dynamic<1.54: failures.append((role,"traffic",(dynamic,which)))
        if len(contacts)!=1: failures.append((role,"contact",contacts[1]))
        if end>.10 or np.linalg.norm(v[-1])>.07: failures.append((role,"endpoint",(end,float(np.linalg.norm(v[-1])))))
        if not valid_band or track_max>3.: failures.append((role,"corridor",(travel.min(),travel.max(),track_max)))
        if max_xy>SETTINGS["roles"][role]["speed_xy"]+.07 or max_z>SETTINGS["roles"][role]["speed_z"]+.04:
            failures.append((role,"velocity",(max_xy,max_z)))
        if gap>(math.hypot(SETTINGS["roles"][role]["speed_xy"]+.07,
                           SETTINGS["roles"][role]["speed_z"]+.04)*PHYSICAL_DT+.001):
            failures.append((role,"jump",gap))
        if np.any(rows["epoch"] != 0): failures.append((role,"epoch",list(np.unique(rows["epoch"]))))
        data.update({f"{role}_{k}": v for k,v in dict(endpoint_error_m=end,tracking_peak_m=float(max(drift)),
                     static_min_m=static,static_reserve_m=rel,static_governing=govern,
                     dynamic_min_m=dynamic,max_xy_m_s=max_xy,max_z_m_s=max_z,clock_end_s=float(t[-1]),
                     max_step_m=gap,contact_rows=len(contacts)-1,corridor_peak_m=track_max).items()})
    distance=np.linalg.norm(columns(raw["L"],"xyz")-columns(raw["H"],"xyz"),axis=1)
    pair_min=float(distance.min()-2*math.hypot(R,H))
    if pair_min<2.04: failures.append(("L/H","spacing",pair_min))
    if key=="z3_temporary":
        rows=raw["L"]
        waiting=(rows["t"]>=9.)&(rows["t"]<=16.)
        wait_speed=float(np.max(np.linalg.norm(columns(rows,("vx","vy","vz"))[waiting],axis=1)))
        passed=next((r["t_s"] for r in gates if r["gate"]=="blocker_release" and r["status"]=="PASS"),-1)
        blocked.append(dict(case=key,kind="temporary_full_section",
            gap_m=0.,proof="低位巡检上限 2.60m；横置车辆与 1.50m 余距覆盖整个截面，固定 10—17s 平滑横移",
            end_y_m=float(rows["y"][-1]),peak_y_m=float(rows["y"].max()),stopped_speed_m_s=wait_speed,
            status="PASS" if wait_speed<.12 and passed>=17. else "FAIL"))
    failures.extend((row["case"],"audit",row) for row in gates+blocked+sight if row["status"]!="PASS")
    row=dict(case=key,expected=meta["expected"],status="FAIL" if failures else "PASS",
             separation_min_m=pair_min,first_failure=str(failures[0]) if failures else "",
             event_offset_s=meta["traffic_offset_s"],**data)
    return row,gates,blocked,sight,failures


def output_csv(path,rows):
    with path.open("w") as out:
        writer=csv.DictWriter(out,fieldnames=list(rows[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def run_one(directory,case,build):
    path=compose(directory,case,fast=True)
    duration=json.loads((directory/"mission.json").read_text())["stop_s"]
    started=time.monotonic()
    with (directory/"gazebo.log").open("w") as out:
        env=environment(build)
        subprocess.run(["ign","sdf","-k",str(path)],check=True,env=env,stdout=out,stderr=subprocess.STDOUT,timeout=30)
        subprocess.run(["ign","gazebo","-s","-r","--iterations",str(round(duration/.01)),"-v","2",str(path)],
                       check=True,env=env,stdout=out,stderr=subprocess.STDOUT,timeout=180)
    (directory/"wall_time_s.txt").write_text(f"{time.monotonic()-started:.6f}\n")


def save_seams(output):
    """给整街运行留下六段接缝前后两秒的实测状态，保持同一回合号。"""
    base=output/"l5_development"
    files={role:trace(base,role) for role in ("L","H")}
    low=files["L"]
    xy=columns(low,("x","y"))
    t=low["t"]
    seams=[]
    windows=[]
    last=0
    for index,anchor in enumerate(SKELETON[1:-1],start=1):
        choices=np.arange(last,len(t))
        distance=np.linalg.norm(xy[choices]-anchor,axis=1)
        first=int(choices[distance.argmin()])
        # 折线拐点有米级倒角。接缝定位门允许 1 m，另逐帧验整段 3 m 走廊。
        assert distance.min()<1., (anchor,distance.min())
        last=first
        midpoint=float(t[first])
        indices=np.flatnonzero(abs(t-midpoint)<=2.000001)
        assert len(indices)>=390
        maximum=0.
        for role,raw in files.items():
            assert np.all(raw["epoch"][indices]==0)
            xyz=columns(raw,"xyz")[indices]
            maximum=max(maximum,float(np.max(np.linalg.norm(np.diff(xyz,axis=0),axis=1))))
            for i in indices:
                windows.append(dict(seam=index,role=role,t_s=raw["t"][i],x=raw["x"][i],y=raw["y"][i],
                                    z=raw["z"][i],vx=raw["vx"][i],vy=raw["vy"][i],vz=raw["vz"][i],
                                    epoch=int(raw["epoch"][i])))
        seams.append(dict(seam=index,anchor_x=anchor[0],anchor_y=anchor[1],t_s=midpoint,
                          center_error_m=float(distance.min()),point_samples=len(indices),
                          max_step_m=maximum,epoch=0,status="PASS"))
    output_csv(output/"seams_precheck.csv",seams)
    output_csv(output/"seam_windows.csv",windows)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--build",default=Path.home()/".cache/subject2/a08-flight",type=Path)
    parser.add_argument("--existing",action="store_true")
    parser.add_argument("--cases",nargs="+",choices=CASES,default=list(CASES))
    args=parser.parse_args()
    output=args.output.resolve()
    output.mkdir(exist_ok=args.existing,parents=True)
    rows,gates,blocked,sight,all_failures=[],[],[],[],[]
    for case in args.cases:
        d=output/case
        if not args.existing:
            run_one(d,case,args.build)
        row,g,b,s,failure=check_case(d,case)
        print(case,row["status"],row["first_failure"],flush=True)
        rows.append(row)
        gates+=g
        blocked+=b
        sight+=s
        all_failures+=failure
    for name,data in (("witness",rows),("gates",gates),("blocked_cases",blocked),("viewpoint_turns",sight)):
        if data:
            output_csv(output/f"{name}.csv",data)
    if "l5_development" in args.cases:
        save_seams(output)
    assert not all_failures,all_failures


if __name__=="__main__":
    main()
