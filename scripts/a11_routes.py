#!/usr/bin/env python3
"""离线见证航迹。五次时标令每段起止速度和加速度连续为零。"""
import csv
import math
from pathlib import Path

import numpy as np
import yaml

from a08_generate_airframe import ROOT

CASES = yaml.safe_load((ROOT/"eval/private/feasibility/cases.yaml").read_text())
DT=.05
HIGH={
    "south": [(18,24,18,0),(38,24,18,0),(53,27,18,0),(76,24,18,0)],
    "west_north": [(24,36,18,90),(24,57,18,90),(24,83,18,90)],
    "west_wait": [(24,44,18,90),(24,53,18,90)],
    "junction": [(80,32,18,90),(80,45,18,75),(80,54,18,30),(88,60,18,0)],
    "near_to_far": [(86,60,18,0),(86,60,18,0,2),(136,60,18,0),
                    (136,65,18,90),(136,96,18,90),(125,96,18,180),(125,96,18,180,2)],
    "far_to_near": [(125,96,18,180),(125,96,18,180,2),(136,96,18,0),
                    (136,60,18,-90),(86,60,18,180),(86,60,18,0),(86,60,18,0,2)],
    "full_block": [(14,24,20,0),(80,24,20,0),(80,60,20,90),(87,60,18,0),(87,60,18,0,2),
                   (136,60,20,0),(136,96,20,90),(125,96,18,180),(125,96,18,180,2),
                   (24,96,20,180),(24,32,20,-90)],
}
WALL=[(38,24,2,0),(41.8,24,2,0),(42.5,24,5.22,0),(51,24,5.22,0),
      (54,26.5,3.7,10),(66.4,26.5,3.7,0),(71,26.5,3.7,0),(75,24,2,0),(80,24,2,0)]
EAST=[(39,96,2,0),(41.3,96,2,0),(42.5,96,6.02,0),(67.0,96,6.02,0),
      (75,96,2,0),(91.5,96,2,0),(93.2,96,4.38,0),(103.6,96,4.38,0),
      (110,96,2,0),(123,96,2,0)]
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
    "ruins_west": WEST,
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


def references(case, graph=None):
    spec=CASES[case]
    nodes=graph if graph is not None else {"L":None,"H":None}
    return {"L":situate(LOW[spec["l"]],"L",nodes["L"]),
            "H":situate(HIGH[spec["h"]],"H",nodes["H"])}


def record(path,rows):
    with Path(path).open("w") as out:
        writer=csv.writer(out,lineterminator="\n")
        writer.writerow(("t","x","y","z","vx","vy","vz","yaw"))
        writer.writerows((f"{v:.8f}" for v in row) for row in rows)
