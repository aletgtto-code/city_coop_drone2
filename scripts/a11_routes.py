#!/usr/bin/env python3
"""离线见证航迹。五次时标令每段起止速度和加速度连续为零。"""
import csv
import math
from pathlib import Path

import numpy as np
import yaml
from scipy.ndimage import gaussian_filter1d

from a08_generate_airframe import ROOT

CASES = yaml.safe_load((ROOT/"eval/private/feasibility/cases.yaml").read_text())
DT=.05
# 观测目标使用 ENU 坐标；每类地标在 L 接近后才激活。
OBSERVATION_POINTS = {
    "z1": ((52.5,24,1.35),(66.2,22,1.35)),
    "z2": ((24,47,3),(24,61,2.25),(24,72,3.55)),
    "z3": ((80,59,1.2),(91,60,1.2)),
    "z4": ((104,60,1),(108,96,1.5),(48.5,96,4.2),(63.5,96,5.3),(101,96,3.6)),
}

WALL=[(38,24,2,0),(41.8,24,2,0),(42.5,24,5.22,0),(51,24,5.22,0),
      (54,26.5,3.7,10),(66.4,26.5,3.7,0),(71,26.5,3.7,0),(75,24,2,0),(80,24,2,0)]
EAST=[(39,96,2,0),(41.3,96,2,0),(42.5,96,6.02,0),(67.0,96,6.02,0),
      (75,96,2,0),(91.5,96,2,0),(93.2,96,4.38,0),(103.6,96,4.38,0),
      (110,96,2,0),(110,96,2,0,53),(123,96,2,0)]
WEST=[(130,96,2,180),(106,96,2,180),(104.3,96,4.38,180),(97.5,96,4.38,180),
      (93,96,2,180),(75,96,2,180),(68,96,6.02,180),(43,96,6.02,180),(39,96,2,180),
      (24,96,2,180)]
SLAB_SOUTH=[(24,84,2,-90),(24,79,1.72,-90),(24,39.8,1.72,-90),(24,32,2,-90)]


def terrain_height(x,y):
    """复用 A02 冻结的 C2 坡面解析式，接驳和坡上 z 是相对路面高度。"""
    u=np.clip((x-112.)/18.,0,1)
    v=np.clip((y-36.)/48.,0,1)
    east=1.6*.5*(1.-np.cos(2*np.pi*v))
    in_link=(x>=130)&(x<=142)
    in_branch=(x>=112)&(x<=130)&(y>=55)&(y<=65)
    return east*np.where(in_link,1.,np.where(in_branch,u**3*(10-15*u+6*u*u),0.))


def full_low():
    """完整 L5 只设置一个起点、一个全局钟和连续航路。"""
    forward=[(80,41.5,2,90),(80,45.5,2,90),(80,45.5,2,90,15),
             (80,59.0,2,90),(81,60,2,0),(112,60,2,0),(136,60,2,90),
             (136,96,2,180)]
    return [(14,24,2,0),*WALL,*forward,*WEST,*SLAB_SOUTH]


LOW={
    "wall": [(26,24,2,0),*WALL],
    "slab_north": [(24,36,2,90),(24,40,1.72,90),(24,79,1.72,90),(24,83,2,90)],
    "slab_refuse": [(24,53.2,1.72,90),(24,56.1,1.72,90),(24,56.1,1.72,90,5)],
    "crossing_north": [(80,38,2,90),(80,45.5,2,90),(80,45.5,2,90,14),(80,79,2,90)],
    "crossing_turn": [(80,38,2,90),(80,45.5,2,90),(80,45.5,2,90,15),(80,59,2,90),
                      (81,60,2,0),(95,60,2,0)],
    "crossing_empty": [(80,38,2,90),(80,79,2,90)],
    "ruins_east": EAST,
    "ruins_west": [WEST[0],(110,96,2,180),(110,96,2,180,53),*WEST[1:]],
    "full_block": full_low(),
}


def situate(points,role,graph=None):
    """时间分配同时限制速度、加速度和偏航；停等显式占用全局时钟。"""
    result=[]
    t=0.
    for index,curr in enumerate(points):
        if index==0:
            initial=np.asarray(curr[:4],dtype=float)
            initial[3]=math.radians(initial[3])
            result.append((0.,*initial[:3],0.,0.,0.,initial[3]))
            if graph is not None:
                graph.append(dict(node=0,t=0.,xyz=initial[:3].tolist(),yaw=initial[3],incoming="spawn"))
            continue
        prev=np.asarray(points[index-1][:4],dtype=float)
        end=np.asarray(curr[:4],dtype=float)
        d=end[:3]-prev[:3]
        path_dist=np.linalg.norm(d[:2])
        height=(abs(d[2])+.23*path_dist) if role=="L" and np.any(np.asarray((prev[0],end[0]))>=112) else abs(d[2])
        dyaw=math.remainder(math.radians(end[3]-prev[3]),math.tau)
        xy=2.62 if role=="L" else 3.85
        z=1.03 if role=="L" else 1.39
        needed=max(1.875*path_dist/xy,1.875*height/z,1.875*abs(dyaw)/.61,
                   math.sqrt(5.78*path_dist/1.25),math.sqrt(5.78*height/.89),.60)
        if len(curr)==5:
            needed=max(needed,curr[4])
        n=math.ceil(needed/DT)
        seconds=n*DT
        u=np.arange(1,n+1)*DT/seconds
        smooth=u**3*(10+u*(-15+6*u))
        slope=30*u**2*(1-u)**2/seconds
        points_xyz=prev[:3]+smooth[:,None]*d[None,:]
        velocity=slope[:,None]*d[None,:]
        yaw=math.radians(prev[3])+smooth*dyaw
        if role=="L":
            # z0 随走廊水平位置变化，坡上保持原定义的相对 2 m。
            x,y=points_xyz[:,:2].T
            points_xyz[:,2]+=terrain_height(x,y)
            eps=.0001
            velocity[:,2]+=(terrain_height(x+eps*velocity[:,0],y+eps*velocity[:,1])-
                            terrain_height(x-eps*velocity[:,0],y-eps*velocity[:,1]))/(2*eps)
        for step,(p,v,h) in enumerate(zip(points_xyz,velocity,yaw),start=1):
            result.append((round(t+step*DT,6),*p,*v,h))
        t=round(t+seconds,6)
        if graph is not None:
            label="wait" if np.linalg.norm(d)<1e-9 and abs(dyaw)<1e-9 else (
                   "turn" if np.linalg.norm(d)<1e-9 else "traverse")
            graph.append(dict(node=index,parent=index-1,t=t,xyz=points_xyz[-1].tolist(),
                              yaw=float(yaw[-1]),incoming=label))
    return np.asarray(result)


def companion_reference(low, family, graph=None):
    """使用 L 的同一时间轴和沿线进度规划 H，短时前探后自动收回。"""
    t = low[:,0]
    xy = low[:,1:3]
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    speed = np.linalg.norm(low[:,4:6], axis=1)
    landmarks = np.array(sum(OBSERVATION_POINTS.values(), ()) if family == "all" else OBSERVATION_POINTS.get(family, ()))
    anticipation = np.zeros_like(t)
    if landmarks.size:
        # 只在当前 L 已接近的目标上短时提高前探距离；停车与临近终点撤回。
        distances = np.linalg.norm(xy[:,None,:] - landmarks[None,:,:2], axis=2)
        active = np.exp(-((distances.min(axis=1) - 12.) / 6.)**2)
        anticipation = (3. + 9. * active) * np.clip(speed / .7, 0, 1)
    lead = gaussian_filter1d(anticipation, 2.0/DT)
    lead *= np.clip(t/8.,0,1) * np.clip((t[-1]-t)/11.,0,1)
    coordinates = np.column_stack([np.interp(np.minimum(arc+lead,arc[-1]),arc,xy[:,i]) for i in (0,1)])
    coordinates = gaussian_filter1d(coordinates, .60/DT, axis=0, mode="nearest")
    initial = np.clip(t/8.,0,1)
    final = np.clip((t[-1]-t)/8.,0,1)
    taper = initial**3*(10+initial*(-15+6*initial)) * final**3*(10+final*(-15+6*final))
    coordinates = xy + (coordinates-xy) * taper[:,None]
    height = 16. + .4 * taper
    xyz = np.column_stack((coordinates,height))
    velocity = np.gradient(xyz, DT, axis=0)
    heading = np.unwrap(low[:,-1])
    if landmarks.size:
        # 保持光轴围绕阶段目标偏航；目标远离视场时恢复巡线切向。
        delta = landmarks[None,:,:2] - coordinates[:,None,:]
        meters = np.linalg.norm(delta, axis=2)
        score = abs(meters-13.)
        target = np.argmin(score,axis=1)
        dx,dy = delta[np.arange(len(t)),target].T
        offset = np.arctan2(np.sin(np.arctan2(dy,dx)-heading), np.cos(np.arctan2(dy,dx)-heading))
        weight = np.exp(-((meters[np.arange(len(t)),target]-13.)/7.)**2)
        heading += gaussian_filter1d(offset*weight, 2.4/DT) * taper
    if graph is not None:
        times = sorted({0, *range(0,len(t),100),len(t)-1})
        graph.extend(dict(node=i,t=float(t[k]),xyz=xyz[k].tolist(),yaw=float(heading[k]),
                          incoming="coupled_progress") for i,k in enumerate(times))
    return np.column_stack((t,xyz,velocity,heading))


def ridge_observations(low, high, eastbound, nodes):
    """在 L 的北路安全停留窗内完成一次 P1/P2 顺序换位，随后回到 L 上方。"""
    times = low[:,0]
    held = np.flatnonzero((abs(low[:,1]-110)<1e-10) & (abs(low[:,2]-96)<1e-10))
    start = float(times[held[0]])
    stop = float(times[held[-1]])
    facing = 0 if eastbound else 180
    targets = [(104,69.4,16.4,-90),(108,109,16.4,-90)]
    if not eastbound:
        targets.reverse()
    start_pose=(110,96,16.4,facing)
    # 三段五次曲线使用现有受限时标，观测段给实际相机留出稳定窗。
    route=situate([start_pose,targets[0],(*targets[0],2.0),
                   targets[1],(*targets[1],2.0),start_pose],"H")
    if route[-1,0] > stop-start:
        raise ValueError(("观测窗不足",route[-1,0],stop-start))
    inside=(times>=start)&(times<=stop)
    indices=np.flatnonzero(inside)
    for col in range(1,8):
        values=np.unwrap(route[:,col]) if col==7 else route[:,col]
        high[inside,col]=np.interp(times[inside]-start,route[:,0],values)
    # 首末 3 s 平滑接回伴随参考，确保重新入列时速度连续。
    for edge, direction in ((indices[0],-1),(indices[-1],1)):
        for k in range(1,min(round(3./DT),edge if direction<0 else len(high)-edge)):
            j=edge+direction*k
            u=(k*DT)/3.
            blend=u**3*(10+u*(-15+6*u))
            begin=high[edge,1:4]
            high[j,1:4]=begin*(1-blend)+high[j,1:4]*blend
    high[:,4:7]=np.gradient(high[:,1:4],DT,axis=0)
    if nodes is not None:
        nodes.extend(dict(node=f"observe_{i+1}",t=start+float(route[np.argmin(
            np.linalg.norm(route[:,1:4]-target[:3],axis=1)),0]),xyz=list(target[:3]),
                          yaw=math.radians(target[3]),incoming="blind_corner_observation")
                     for i,target in enumerate(targets))
    return high


def references(case, graph=None):
    spec=CASES[case]
    nodes=graph if graph is not None else {"L":None,"H":None}
    low=situate(LOW[spec["l"]],"L",nodes["L"])
    high=companion_reference(low,"all" if case=="l5_development" else case[:2],nodes["H"])
    if case in {"z4_east","z4_west"}:
        high=ridge_observations(low, high, case=="z4_east", nodes["H"])
    return {"L":low,"H":high}


def record(path,rows):
    with Path(path).open("w") as out:
        writer=csv.writer(out,lineterminator="\n")
        writer.writerow(("t","x","y","z","vx","vy","vz","yaw"))
        writer.writerows((f"{v:.8f}" for v in row) for row in rows)
