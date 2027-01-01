#!/usr/bin/env python3
"""从原始 DART 姿态连续扫掠包络，与真实接触和半步长结果互证。"""
import argparse
import csv
import gzip
import json
from pathlib import Path
import subprocess
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from a08_verify_flight import environment
from a09_verify_optics import pose, surface
from a10_fixture import KINDS, SITES, T, build
from a10_geometry import selected_visual, shapes, vehicle

COLUMNS=("t","x","y","z","qx","qy","qz","qw","vx","vy","vz","contacts","depth_m")


def samples(path):
    out=np.genfromtxt(path,delimiter=",",names=True,usecols=tuple(range(len(COLUMNS))))
    assert len(out)>60 and np.isfinite(out.view(np.float64)).all(),path
    return out


def values(data,names):
    return np.column_stack([data[name] for name in names])


def sample_pose(data,time_grid):
    """按物理步的位置线性段与四元数短弧重放，中间不使用引擎接触判定。"""
    positions=np.column_stack([np.interp(time_grid,data["t"],data[name]) for name in ("x","y","z")])
    rotations=Slerp(data["t"], Rotation.from_quat(values(data,("qx","qy","qz","qw"))))(time_grid)
    return positions,rotations


def body_support(parts,rotations,axis):
    """批量计算所有时间点的真实机体碰撞支撑值，视角外也纳入四个桨盘。"""
    directions=rotations.inv().apply(np.repeat(np.reshape(axis,(1,3)),len(rotations),axis=0))
    candidates=[]
    for geometry,center,frame in parts:
        d=frame.inv().apply(directions)
        if geometry.tag=="box":
            extra=np.abs(d)@np.fromstring(geometry.findtext("size"),sep=" ")/2
        elif geometry.tag=="ellipsoid":
            radii=np.fromstring(geometry.findtext("radii"),sep=" ")
            extra=np.linalg.norm(d*radii,axis=1)
        elif geometry.tag=="cylinder":
            extra=float(geometry.findtext("radius"))*np.linalg.norm(d[:,:2],axis=1)
            extra+=float(geometry.findtext("length"))/2*np.abs(d[:,2])
        else:
            raise ValueError(geometry.tag)
        candidates.append(directions@center+extra)
    return np.max(candidates,axis=0)


def first_time(time_grid,predicate):
    matches=np.flatnonzero(predicate)
    return float(time_grid[matches[0]]) if matches.size else None


def examine(case,folder,parts):
    data=samples(folder/f"{case['probe']}.csv")
    axis=np.asarray(case["normal"])
    dt=case["dt_s"]
    expected_dt=np.diff(data["t"])
    assert np.max(abs(expected_dt-dt))<1e-8
    t=np.linspace(data["t"][0],data["t"][-1],round((data["t"][-1]-data["t"][0])/.0005)+1)
    position,rotation=sample_pose(data,t)
    body=body_support(parts,rotation,-axis)
    probe_plane=position@axis-body
    if case["site"]=="two_aircraft":
        actor=samples(folder/f"{case['actor']}.csv")
        p,r=sample_pose(actor,t)
        target_plane=p@axis+body_support(parts,r,axis)
        target_back=p@axis-body_support(parts,r,-axis)
    else:
        target_plane=np.asarray(case["anchor"])@axis+case["actor_speed"]*np.minimum(T,t)
        target_back=target_plane-case["target_thickness_m"]
    probe_back=position@axis+body_support(parts,rotation,axis)
    traversed=bool(np.any(probe_back < target_back-1e-5))
    gap=probe_plane-target_plane
    # 物体表面 d 与外部安全包络各自保留，警告使用两者更保守的外撑差。
    horizon=t<=T+1e-8
    margin=case["safety_m"]
    safety_gap=gap-max(0,case["outer_extra_m"])
    preview=(position-np.asarray(case["start"]))@axis
    actual_first=first_time(data["t"],data["contacts"]>0)
    margin_first=first_time(t,safety_gap<margin)
    geometric_cross=case["initial_gap_m"]/(case["probe_speed"]+case["actor_speed"])
    expected=case["kind"]
    minimum=float(np.min(gap[horizon]))
    full_min=float(np.min(gap))
    outer=float(np.min(safety_gap))
    if actual_first is not None:
        observed="touch"
    else:
        observed="safe" if outer>=margin else "close"
    event_gap=float(np.interp(actual_first,t,gap)) if actual_first is not None else None
    if expected=="touch":
        # 投影包络负值不是引擎穿透深度。以首次真实接触和完整越过远侧面分别验收。
        window=2.6*dt
        relative_speed=case["probe_speed"]+case["actor_speed"]
        valid=(actual_first is not None and abs(actual_first-geometric_cross)<=window+1e-7 and
               geometric_cross<T and abs(event_gap)<=relative_speed*window+.01 and not traversed)
    else:
        valid=(actual_first is None and full_min>0 and
               abs(minimum-case["expected_end_gap_m"])<=.016 and
               np.linalg.norm(position[-1]-position[np.abs(t-T).argmin()])>.25)
    if actual_first is not None:
        contact_index=int(np.searchsorted(data["t"],actual_first))
        pairs=list(csv.DictReader((folder/f"{case['probe']}.csv").open()))
        first=pairs[contact_index]
        assert case["actor"] in first["other_collision"] or case["actor"] in first["body_collision"],first
        other=first["other_collision"]
        own=first["body_collision"]
    else:
        other=own=""
    result=dict(dt_s=dt,site=case["site"],expected=expected,observed=observed,
                static_or_relative_speed_m_s=case["probe_speed"]+case["actor_speed"],
                surface_min_m=full_min,surface_min_at_window_m=minimum,outer_clearance_min_m=outer,
                required_m=margin,margin_first_s=margin_first,
                free_sweep_crossing_s=geometric_cross if expected=="touch" else None,
                solver_contact_s=actual_first,surface_gap_at_contact_m=event_gap,
                crossed_far_side=traversed,solver_contact_steps=int(np.count_nonzero(data["contacts"])),
                solver_depth_report_m=float(data["depth_m"].max()),
                max_physical_step_m=float(np.linalg.norm(np.diff(values(data,("x","y","z")),axis=0),axis=1).max()),
                first_body=own,first_other=other,status="PASS" if valid and expected==observed else "FAIL")
    return result,(t,gap,safety_gap,preview,position)


def sweep(output,dt,build_path):
    directory=output/("dt_010" if dt==.01 else "dt_005")
    path=build(directory,"all",dt,fast=True)
    start=time.monotonic()
    with (directory/"gazebo.log").open("w") as log:
        subprocess.run(["ign","sdf","-k",str(path)],env=environment(build_path),check=True,stdout=log,
                       stderr=subprocess.STDOUT,timeout=20)
        subprocess.run(["ign","gazebo","-s","-r","--iterations",str(round(1.04/dt)),"-v","2",
                        str(path)],env=environment(build_path),check=True,stdout=log,
                       stderr=subprocess.STDOUT,timeout=75)
    seconds=time.monotonic()-start
    (directory/"wall_time_s.txt").write_text(f"{seconds:.6f}\n")
    matrix=json.loads((directory/"cases.json").read_text())
    parts=list(shapes(vehicle().find("model")))
    return [(case,*examine(case,directory,parts)) for case in matrix]


def evidence_plots(output,results):
    """同源网格与碰撞边叠画，另给出 d、外包络和接触时刻。"""
    from matplotlib.collections import LineCollection, PolyCollection
    target=output/"mesh_overlay"
    target.mkdir()
    for site,(_,_,visual_id,normal,_,_) in SITES.items():
        entries=[(case,row,data) for case,row,data in results if case["site"]==site]
        fig,(left,right)=plt.subplots(1,2,figsize=(11,4.6))
        index=int(np.argmax(np.abs(normal)))
        tangent=1 if index!=1 else 0
        case=entries[-1][0]
        coordinates=[tangent,index]
        if visual_id:
            visual=selected_visual(case["zone"],case["source_entity"],visual_id)
            _,orientation=pose(visual)
            mesh=surface(visual.find("geometry"))
            local_tip=np.asarray(case["source_anchor_in_model"])-pose(visual)[0]
            relative=orientation.apply(mesh.reshape(-1,3)).reshape(-1,3,3)-local_tip
            triangles=relative[:,:,coordinates]
            left.add_collection(PolyCollection(triangles,facecolors="#dbeaf0",edgecolors="#92aabb",lw=.6))
            lines=triangles[:,[0,1,2,0],:]
            left.add_collection(LineCollection(lines,colors="#165f70",linewidths=.43,linestyles="dashed",alpha=.7))
        else:
            a=np.linspace(0,2*np.pi,150)
            left.plot(.37*np.cos(a),.37*np.sin(a),"--",color="#165f70",label="A08 outer envelope")
        palette={"safe":"#277456","close":"#a25d04","touch":"#bd393d"}
        for case,row,(t,gap,safety,_,position) in entries:
            color=palette[case["kind"]]
            coords=position-np.asarray(case["anchor"])
            left.plot(coords[:,tangent],coords[:,index],color=color,lw=1.7,label=case["kind"])
            right.plot(t,gap,color=color,label=f'{case["kind"]} surface')
            right.plot(t,safety,":",color=color,alpha=.65)
            if row["solver_contact_s"] is not None:
                right.axvline(row["solver_contact_s"],color=color,ls="--",lw=.9)
        right.axhline(entries[0][1]["required_m"],ls=":",color="#5f6569",label="required outer clearance")
        right.axhline(0.,color="#5f6569",lw=.8)
        right.set(xlabel="Simulation time (s)",ylabel="Signed normal gap (m)",title="Solid: surface / dotted: outer hull")
        right.legend(fontsize=8)
        left.scatter([0],[0],marker="x",color="#172d38",zorder=4)
        left.set(xlabel=f"Tangent {'xyz'[tangent]} (m)",ylabel=f"Normal axis {'xyz'[index]} (m)",
                 title="Visual faces with collision edges overlaid")
        left.set_aspect("equal",adjustable="datalim")
        left.autoscale_view()
        left.legend(fontsize=8)
        fig.suptitle(site.replace("_"," ").title())
        fig.tight_layout()
        fig.savefig(target/f"{site}.png",dpi=150)
        plt.close(fig)


def output_csv(path,rows):
    with path.open("w") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--build",type=Path,default=Path.home()/".cache/subject2/a08-flight")
    parser.add_argument("--gui",action="store_true",help="核查一键窗口和三退出路径")
    args=parser.parse_args()
    output=args.output.resolve()
    output.mkdir()
    if args.gui:
        # 同一套 X11 取证和进程组核验，缩短等待至夹具完整扫掠之后。
        from a08_verify_interfaces import gui_run
        import a08_verify_interfaces as interfaces
        from a10_fixture import ROOT, WORLD
        interfaces.LAUNCH=ROOT/"scripts/a10_launch_all.sh"
        interfaces.WORLD=WORLD
        interfaces.CONTROL=f"/world/{WORLD}/control"
        paths=[gui_run(output/name,name,args.build,target_s=1.2) for name in ("int","q","duration")]
        output_csv(output/"gui_checks.csv",paths)
        return
    coarse=sweep(output,.01,args.build)
    fine=sweep(output,.005,args.build)
    rows=[row for _,row,_ in coarse+fine]
    output_csv(output/"sweep.csv",rows)
    contact=[r for r in rows if r["solver_contact_s"] is not None]
    output_csv(output/"contact.log",contact)
    delta=[]
    for (_,a,_),(_,b,_) in zip(coarse,fine):
        same=(a["observed"]==b["observed"] and a["expected"]==b["expected"])
        ta,tb=(r["solver_contact_s"] for r in (a,b))
        drift=abs(ta-tb) if ta is not None and tb is not None else None
        delta.append(dict(site=a["site"],case=a["expected"],same_class=same,
                          coarse_s=ta,fine_s=tb,contact_shift_s=drift,
                          status="PASS" if same and (drift is None or drift<=.022) else "FAIL"))
    output_csv(output/"half_step.csv",delta)
    # 保留半毫秒采样的连续验算输入与结果，便于复算侧缝、桨尖和车轮首次越界。
    with gzip.open(output/"dense_sweep.csv.gz","wt",encoding="utf-8",newline="") as stream:
        writer=csv.writer(stream,lineterminator="\n")
        writer.writerow(("dt_s","site","case","t_s","surface_gap_m","outer_gap_m","x_m","y_m","z_m"))
        for case,row,(times,gaps,outer,_,positions) in coarse+fine:
            writer.writerows((case["dt_s"],case["site"],case["kind"],f"{t:.6f}",f"{d:.8f}",
                              f"{c:.8f}",*(f"{axis:.8f}" for axis in p))
                             for t,d,c,p in zip(times,gaps,outer,positions))
    evidence_plots(output,coarse)
    fails=[row for row in rows+delta if row["status"]!="PASS"]
    print(f"{len(rows)} 条试验，{len(contact)} 次实体接触，{len(delta)} 对半步长回归。")
    for fail in fails:
        print(fail)
    assert not fails


if __name__=="__main__":
    main()
