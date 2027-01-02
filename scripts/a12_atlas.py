#!/usr/bin/env python3
"""从冻结街区的实测轨迹、渲染和传感器数据生成图册和连续回放。"""
import argparse
import csv
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Rectangle
import numpy as np
import yaml

from a08_verify_flight import trace
from a08_world import SITE
from a09_verify_optics import Camera, Scene, distance_agrees, pose, surface
from a11_routes import terrain_height
from a11_verify import boxes, columns, output_csv, sight_h
from a12_release import ROOT, verify_release

ROLES = ("L", "H")
COLORS = {"L": "#ed9740", "H": "#3a91c5"}


def full_replay(source, native, evidence):
    """逐帧合成三路真实 Ogre2 视频。缺帧显式显示该画面的原时间。"""
    run = source / "full"
    native_run = native / "l5_development"
    raw = {role: trace(run, role) for role in ROLES}
    native_raw = {role: trace(native_run, role) for role in ROLES}
    for role in ROLES:
        prefix = raw[role][:len(native_raw[role])]
        assert np.array_equal(prefix, native_raw[role]), role
    # 从同一回合实测双机轨迹派生距离和阶段，不将标注写入原机载视频。
    separation, offsets, phase = collaboration(raw["L"], raw["H"])
    stamp = np.atleast_1d(np.loadtxt(run / "video_stamps.csv", delimiter=",", skiprows=1, dtype=np.int64))
    indexes = stamp // 100_000_000
    assert np.all(stamp % 100_000_000 == 0) and np.all(np.diff(indexes) > 0)
    assert indexes[0] <= 3 and stamp[-1] >= 316_400_000_000
    frames = [cv2.VideoCapture(str(run / f"{name}_flight.mp4")) for name in ("overview", *ROLES)]
    assert all(f.isOpened() for f in frames)
    writer = cv2.VideoWriter(str(evidence / "full_block.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 10., (1280, 720))
    assert writer.isOpened()
    # 各段时刻从实际接缝读取，画面外标注与 L/H 原始帧独立。
    with (native / "seams.csv").open() as stream:
        seams = list(csv.DictReader(stream))
    boundaries = [float(row["t_s"]) for row in seams]
    sections = ("South / W1 and W2", "Northbound / Z3 wait", "Eastbound / P1 and ramp",
                "East connector / climb and turn", "Westbound / ruins and long gap", "Southbound / slabs and stop")
    images, last_frame = None, None
    time_index = 0
    missing = 0
    try:
        for seq in range(indexes[0], indexes[-1]+1):
            clock = seq/10.
            if time_index < len(indexes) and seq == indexes[time_index]:
                output = [f.read() for f in frames]
                assert all(ok for ok, _ in output), seq
                images = [pixels for _, pixels in output]
                last_frame = clock
                time_index += 1
            else:
                missing += 1
            canvas = np.full((720,1280,3), (23,28,32), dtype=np.uint8)
            top, low, high = images
            canvas[72:648, 12:780] = cv2.resize(top, (768,576), interpolation=cv2.INTER_AREA)
            canvas[82:351, 790:1268] = cv2.resize(low, (478,269), interpolation=cv2.INTER_AREA)
            canvas[381:650, 790:1268] = cv2.resize(high, (478,269), interpolation=cv2.INTER_AREA)
            segment = int(np.searchsorted(boundaries, clock))
            frame_note = f"    HELD FRAME {last_frame:.1f} s" if last_frame != clock else ""
            text = (f"A12 v1    L5 / {clock:06.1f} s    {sections[segment]}{frame_note}", "L onboard", "H onboard")
            for item, origin in zip(text, ((20,43),(800,76),(800,376))):
                cv2.putText(canvas,item,origin,cv2.FONT_HERSHEY_SIMPLEX,.74,(230,235,240),2,cv2.LINE_AA)
            for slot, role in enumerate(ROLES):
                data = raw[role]
                ix = min(np.searchsorted(data["t"],clock),len(data)-1)
                x, y, z = (data[field][ix] for field in "xyz")
                speed = np.linalg.norm([data[field][ix] for field in ("vx","vy","vz")])
                cv2.putText(canvas,f"{role}  E {x:6.1f}  N {y:5.1f}  z {z:4.1f} m    v {speed:4.2f} m/s",
                            (20+slot*610,691),cv2.FONT_HERSHEY_SIMPLEX,.69,(211,227,236),1,cv2.LINE_AA)
                # 俯视画面为独立显示，圆环投影标出实际机位，不进入机载相机。
                distance=151-z
                px=396-(y-60)*384/(distance*np.tan(1.31/2))
                py=360-(x-80)*384/(distance*np.tan(1.31/2))
                color=(68,157,247) if role=="L" else (229,187,93)
                center=(round(px),round(py))
                cv2.circle(canvas,center,9,color,2,cv2.LINE_AA)
                cv2.putText(canvas,role,(center[0]+11,center[1]+4),cv2.FONT_HERSHEY_SIMPLEX,.57,color,2,cv2.LINE_AA)
            ix = min(np.searchsorted(raw["L"]["t"], clock), len(phase)-1)
            status = f"{phase[ix]}  |  Separation {separation[ix]:.1f} m  |  Advance {offsets[ix]:+.1f} m"
            cv2.putText(canvas, status, (20,670), cv2.FONT_HERSHEY_SIMPLEX, .62,
                        (211,227,236), 1, cv2.LINE_AA)
            writer.write(canvas)
    finally:
        writer.release()
        for frame in frames:
            frame.release()
    assert time_index == len(stamp)
    video = cv2.VideoCapture(str(evidence/"full_block.mp4"))
    count = round(video.get(cv2.CAP_PROP_FRAME_COUNT))
    fps = video.get(cv2.CAP_PROP_FPS)
    video.release()
    assert count == indexes[-1]-indexes[0]+1 and fps == 10.
    output_csv(evidence/"video_integrity.csv", [dict(first_s=indexes[0]/10., last_s=indexes[-1]/10.,
               input_frames=len(stamp), output_frames=count, explicitly_held_frames=missing, fps=fps,
               native_identical_samples_per_role=len(native_raw["L"]), run_id="full", epoch=0)])


def read_rgb(path):
    """从图像文件读取真实 Ogre2 RGB，用作图册联系表。"""
    pixels = cv2.imread(str(path))
    assert pixels is not None,path
    return cv2.cvtColor(pixels,cv2.COLOR_BGR2RGB)


def city_images(source, resets, evidence):
    """用实测整街俯视及四区同刻双视角制作图册。"""
    capture = source/"full"/"views"/"1.00"/"overview.png"
    cv2.imwrite(str(evidence/"overview.png"), cv2.imread(str(capture)))
    lookup = {"Z1":"02_z1", "Z2":"03_z2", "Z3":"04_z3", "Z4":"05_z4"}
    fig, axes = plt.subplots(4,2,figsize=(12,13.0))
    for index,(zone,folder) in enumerate(lookup.items()):
        view = resets/folder/"views"/"1.00"
        meta = json.loads((view/"capture.json").read_text())
        for j,role in enumerate(ROLES):
            ax=axes[index,j]
            ax.imshow(read_rgb(view/f"{role}_rgb.png"))
            ax.set_title(f"{zone} / {role} · t = {meta['stamp_ns']/1e9:.2f} s")
            ax.set_axis_off()
    fig.tight_layout()
    fig.savefig(evidence/"zones_dual_rgb.png",dpi=180)
    plt.close(fig)


def compare_pairing(resets, previous, evidence):
    """同位置同朝向比对 A11 单区和 A12 总装的 Sensor 原始帧与同源碰撞。"""
    mapping = {"02_z1":"z1", "03_z2":"z2_s1_s3", "04_z3":"z3_vehicle", "05_z4":"z4_east"}
    active_model = {"z1": {"W1_climb_over_wall","W2_high_sidestep_wall","W2_post_debris","z1_streetscape"},
                    "z2_s1_s3":{"slab_structures"}, "z3_vehicle":{"traffic_vehicle","BLDG_IE_S"},
                    "z4_east":{"z4_ruins_sequence"}}
    results, geometry, comparisons, ray_checks = [], [], [], []
    for folder,case in mapping.items():
        a=previous/"dual_camera"/case
        b=resets/folder
        views=[run/"views"/"1.00" for run in (a,b)]
        a_meta,b_meta=[json.loads((item/"capture.json").read_text()) for item in views]
        for role in ROLES:
            assert a_meta["stamp_ns"] == b_meta["stamp_ns"], (case,a_meta["stamp_ns"],b_meta["stamp_ns"])
            ap,bp = (np.asarray(meta[role]["position"]) for meta in (a_meta,b_meta))
            aq,bq = (np.asarray(meta[role]["quaternion"]) for meta in (a_meta,b_meta))
            shift=float(np.linalg.norm(ap-bp))
            attitude=float(min(np.linalg.norm(aq-bq),np.linalg.norm(aq+bq)))
            assert shift<1e-8 and attitude<1e-8, (case,role,shift,attitude)
            a_depth,b_depth=(np.load(item/f"{role}_depth.npy",allow_pickle=False) for item in views)
            old=np.isfinite(a_depth)
            new=np.isfinite(b_depth)
            both=old&new
            changed=both&(np.abs(np.where(both,a_depth,0)-np.where(both,b_depth,0))>.002)
            older=np.where(old,a_depth,np.inf)
            newer=np.where(new,b_depth,np.inf)
            nearer=int(np.count_nonzero(newer+0.002<older))
            farther=int(np.count_nonzero(older+0.002<newer))
            assert not farther, (case,role,farther)
            if nearer:
                # 从更近表面的内部均匀抽样，以独立射线查实邻区模型和深度。
                added = cv2.erode(np.uint8(newer+0.002 < older), np.ones((7,7),dtype=np.uint8))
                points = np.argwhere(added)
                scene = Scene(b/"witness_world.sdf")
                camera = Camera(role,b_meta[role])
                previous_models = {node.get("name") for node in ET.parse(a/"witness_world.sdf").findall("world/model")}
                for index in np.linspace(0,len(points)-1,min(len(points),25),dtype=int):
                    v,u = points[index]
                    expected,model = scene.first_hit(camera.center,camera.ray((u+.5,v+.5)),1.,camera.clip)
                    assert model not in previous_models and distance_agrees(expected,b_depth[v,u]), (
                        case,role,u,v,model,expected,b_depth[v,u])
                    ray_checks.append(dict(case=case,role=role,u_px=u,v_px=v,first_model=model,
                                           ray_depth_m=expected,renderer_depth_m=float(b_depth[v,u]),
                                           old_depth_m=float(a_depth[v,u])))
            results.append(dict(case=case,role=role,t_s=a_meta["stamp_ns"]/1e9,position_delta_m=shift,
                                quaternion_delta=attitude,pixel_count=a_depth.size,
                                added_nearer_surface_px=nearer,removed_nearer_surface_px=farther,
                                changed_finite_px=int(changed.sum()),valid_mask_changed_px=int((old^new).sum())))
            comparisons.append((case,role,[read_rgb(view/f"{role}_rgb.png") for view in views]))
        nodes=[ET.parse(run/"witness_world.sdf").findall("world/model") for run in (a,b)]
        map_a,map_b=[{m.get("name"):m for m in items} for items in nodes]
        for name in sorted(active_model[case]):
            parts=[{item.get("name"): ET.tostring(item) for item in layer[name].findall("link/collision")}
                   for layer in (map_a,map_b)]
            assert parts[0] == parts[1], (case,name)
            geometry.append(dict(case=case,model=name,collision_parts=len(parts[0]),exact_xml=True))
        inherited=set(map_a)-{"diagnostic_overview"}
        assert inherited <= set(map_b)
        # 新遮挡应来自装配进来的邻区实体，单区同名模型和碰撞件保持。
        for row in results[-2:]:
            row["added_models"]=sorted(set(map_b)-set(map_a))
    output_csv(evidence/"camera_comparison.csv",results)
    output_csv(evidence/"collision_comparison.csv",geometry)
    if ray_checks:
        output_csv(evidence/"occlusion_attribution.csv",ray_checks)
    fig,axes=plt.subplots(len(comparisons),2,figsize=(9,19))
    for i,(case,role,images) in enumerate(comparisons):
        for j,im in enumerate(images):
            ax=axes[i,j]
            ax.imshow(im)
            ax.set_title(f"{case} {role} / {'A11 isolated area' if j==0 else 'A12 integrated city'}",fontsize=9)
            ax.set_axis_off()
    fig.tight_layout()
    fig.savefig(evidence/"same_pose_views.png",dpi=165)
    plt.close(fig)


def trajectory_plots(root, evidence):
    """同一 DART 秒表生成俯视轨迹、离地剖面和 Z2 视觉/碰撞叠图。"""
    d = root/"l5_development"
    raw={role:trace(d,role) for role in ROLES}
    fig,(plan,profile)=plt.subplots(2,1,figsize=(12,11),gridspec_kw={"height_ratios":[1.45,1]})
    for building in SITE["buildings"]:
        x,y=float(building["x_min"]),float(building["y_min"])
        w=float(building["x_max"])-x
        h=float(building["y_max"])-y
        plan.add_patch(Rectangle((x,y),w,h,facecolor="#d7d8d6",edgecolor="#abafa9",lw=.65))
    for role in ROLES:
        rows=raw[role]
        plan.plot(rows["x"],rows["y"],lw=1.7,c=COLORS[role],label=role,alpha=.95)
        relative=rows["z"]-terrain_height(rows["x"],rows["y"])
        profile.plot(rows["t"],relative,c=COLORS[role],lw=1.4,label=f"{role} AGL")
    t=raw["L"]["t"]
    surface_height=terrain_height(raw["L"]["x"],raw["L"]["y"])
    profile.plot(t,surface_height,c="#80795d",lw=1.2,label="Road elevation")
    plan.set(xlim=(0,160),ylim=(0,120),xlabel="Easting (m)",ylabel="Northing (m)",aspect="equal",
             title="L5 actual dual-aircraft trajectories")
    profile.set(xlabel="Gazebo time (s)",ylabel="Elevation / height (m)",title="L5 terrain and height above road")
    with (root/"seams.csv").open() as stream:
        seams=list(csv.DictReader(stream))
    for row in seams:
        x,y,t = [float(row[k]) for k in ("anchor_x","anchor_y","t_s")]
        plan.annotate(row["seam"],(x,y),xytext=(5,7),textcoords="offset points")
        profile.axvline(t,ls=":",c="#7d8488",lw=.9)
    for axis in (plan,profile):
        axis.legend(loc="upper right")
        axis.grid(alpha=.22)
    fig.tight_layout()
    fig.savefig(evidence/"trajectory_profile.png",dpi=160)
    plt.close(fig)

    scene=ET.parse(d/"witness_world.sdf")
    slab=scene.find("world/model[@name='slab_structures']")
    fig,ax=plt.subplots(figsize=(12,4.7))
    for tag,color,dash,width in (("visual","#65798e","solid",1.25),("collision","#e68c53","dashed",.55)):
        lines=[]
        for node in slab.findall(f"link/{tag}"):
            if tag=="visual" and "mark" in node.get("name",""):
                continue
            p,r=pose(node)
            tri=surface(node.find("geometry"))
            if tri.size:
                coords=(r.apply(tri.reshape(-1,3))+p).reshape(tri.shape)[:,:,[1,2]]
                lines.extend(np.concatenate((coords,coords[:,:1]),axis=1))
        ax.add_collection(LineCollection(lines, colors=color, linestyles=dash, linewidths=width, alpha=.65,
                                         label=tag.capitalize()))
    low=raw["L"]
    mask=(np.abs(low["x"]-24)<.4)&(low["t"]>265)
    ax.plot(low["y"][mask],low["z"][mask],lw=2.,c="#24586c",label="L actual southbound")
    ax.set(xlim=(30,94),ylim=(0,11),xlabel="Northing (m)",ylabel="Height (m)",title="Z2 A12 slab visuals and DART collision edges")
    ax.grid(alpha=.25)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(evidence/"collision_overlay.png",dpi=160)
    plt.close(fig)


def lines_of_sight(native, evidence):
    """在固定观测窗口检验 H 真实姿态与近、远两条视线。"""
    run=native/"l5_development"
    raw=trace(run,"H")
    obstacles=boxes(run/"witness_world.sdf")
    schedule=yaml.safe_load((ROOT/"world/events/integrated.yaml").read_text())["Z4"]
    fig,ax=plt.subplots(figsize=(10,6.6))
    for building in SITE["buildings"]:
        x,y=float(building["x_min"]),float(building["y_min"])
        ax.add_patch(Rectangle((x,y),float(building["x_max"])-x,float(building["y_max"])-y,
                               facecolor="#d9dada",edgecolor="#b5bdbf",lw=.6))
    ax.plot(raw["x"],raw["y"],color=COLORS["H"],lw=1,alpha=.6,label="H actual")
    found=[]
    for item,window in schedule["observation_windows_full_s"].items():
        target=schedule["demand_points_enu_m"][item]
        candidates=np.flatnonzero((raw["t"] >= window[0]) & (raw["t"] <= window[1]))
        mid=candidates[len(candidates)//2]
        verdict=sight_h(raw,target,mid,obstacles)
        assert verdict=="visible", (item,raw["t"][mid],verdict)
        eye=columns(raw,"xyz")[mid]
        other=next(name for name in schedule["demand_points_enu_m"] if name!=item)
        hidden=sight_h(raw,schedule["demand_points_enu_m"][other],mid,obstacles)
        found.append(dict(target=item,t_s=raw["t"][mid],eye_x_m=eye[0],eye_y_m=eye[1],eye_z_m=eye[2],
                          requested=verdict,other=hidden))
        ax.plot((eye[0],target[0]),(eye[1],target[1]),"o--",lw=1.25,label=f"{item} at {raw['t'][mid]:.1f} s")
    ax.legend()
    ax.set(xlim=(73,145),ylim=(48,110),aspect="equal",xlabel="Easting (m)",ylabel="Northing (m)",
           title="Z4 line of sight from actual H positions")
    fig.tight_layout()
    fig.savefig(evidence/"sightlines.png",dpi=160)
    plt.close(fig)
    output_csv(evidence/"sightlines.csv",found)


def collaboration(low, high):
    """用 L 实测航向投影相对位移，标记伴随、前探、回防与同步收尾。"""
    assert np.array_equal(low["t"], high["t"])
    xy = columns(high,"xy") - columns(low,"xy")
    distances = np.linalg.norm(xy, axis=1)
    heading = np.column_stack((np.cos(low["yaw"]), np.sin(low["yaw"])))
    advance = np.sum(xy * heading, axis=1)
    change = advance - np.interp(low["t"]-1., low["t"], advance)
    phase = np.full(len(low), "Accompany", dtype="U20")
    phase[advance >= 5.] = "Scout"
    phase[(advance > 2.) & (change < -.6)] = "Return and re-check"
    phase[high["source"] == "leader_recall"] = "Return to L"
    phase[low["t"] > low["t"][-1] - 8.] = "Finish together"
    return distances, advance, phase


def cooperation_csv(native, evidence):
    """为整街的每一物理步提供实测水平距离、沿航向相对偏移和阶段。"""
    run = native / "l5_development"
    low, high = (trace(run, role) for role in ROLES)
    distances, offsets, phase = collaboration(low, high)
    assert distances.max()<=35 and distances.mean()<=18
    output_csv(evidence/"coop_distance.csv", [dict(sim_time_s=t, distance_xy_m=d, advance_m=a, phase=p)
               for t,d,a,p in zip(low["t"],distances,offsets,phase)])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run",type=Path,required=True)
    parser.add_argument("--a11",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--no-video",action="store_true")
    args=parser.parse_args()
    folder=args.output
    folder.mkdir(parents=True,exist_ok=True)
    verify_release()
    trajectory_plots(args.run/"native",folder)
    lines_of_sight(args.run/"native",folder)
    cooperation_csv(args.run/"native",folder)
    city_images(args.run/"video",args.run/"resets",folder)
    compare_pairing(args.run/"resets",args.a11,folder)
    if not args.no_video:
        full_replay(args.run/"video",args.run/"native",folder)


if __name__=="__main__":
    main()
