#!/usr/bin/env python3
"""从真实 RGB-D 和 TF 独立复算针孔标定、有限视锥与首个场景表面命中。"""
import argparse
import csv
from functools import lru_cache
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from a09_world import ACTORS, CAMERAS, SAMPLES, START, relative_camera

TARGETS = {
    "z1": {"W1_behind": (52.5,24,1.35)},
    "z2": {"S1_underside_band": (23.2,48,3.02),"S1_deck_face": "slab_structures"},
    "z3": {"branch_vehicle": "traffic_vehicle"},
    "z4": {"P1_risk": (104,60,1), "P2_risk": (108,96,1.5)},
    "z4_far": {"P1_risk": (104,60,1), "P2_risk": (108,96,1.5)},
}


def rotation(rpy):
    return Rotation.from_euler("xyz", rpy)


def pose(node):
    values = [float(v) for v in node.findtext("pose","0 0 0 0 0 0").split()]
    return np.asarray(values[:3]), rotation(values[3:])


@lru_cache(maxsize=None)
def read_obj(path):
    """独立读取 OBJ 顶点与三角面，保留 SDF 网格缩放与局部变换。"""
    vertices, faces = [], []
    for line in path.read_text().splitlines():
        words = line.split()
        if not words:
            continue
        if words[0]=="v":
            vertices.append(list(map(float,words[1:4])))
        elif words[0]=="f":
            indices = [int(w.partition("/")[0]) for w in words[1:]]
            ids = [i-1 if i>0 else len(vertices)+i for i in indices]
            faces.extend((ids[0],i,j) for i,j in zip(ids[1:],ids[2:]))
    return np.asarray(vertices)[np.asarray(faces)]


def cube(size):
    points = np.asarray([(x,y,z) for x in (-.5,.5) for y in (-.5,.5) for z in (-.5,.5)])*size
    faces = ((0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3))
    return points[np.asarray([tri for a,b,c,d in faces for tri in ((a,b,c),(a,c,d))])]


def surface(geo):
    shape = geo[0]
    if shape.tag=="mesh":
        raw = shape.findtext("uri")
        if not raw.startswith("file://"):
            raise ValueError(f"相交验收的网格缺少解析路径 {raw}")
        scale = np.fromstring(shape.findtext("scale","1 1 1"),sep=" ")
        return read_obj(Path(raw.removeprefix("file://")))*scale
    if shape.tag=="box":
        return cube(np.fromstring(shape.findtext("size"),sep=" "))
    if shape.tag=="plane":
        w,h = np.fromstring(shape.findtext("size"),sep=" ")/2
        return np.asarray([[(-w,-h,0),(w,-h,0),(w,h,0)],[(-w,-h,0),(w,h,0),(-w,h,0)]])
    if shape.tag=="cylinder":
        radius=float(shape.findtext("radius"))
        z=float(shape.findtext("length"))/2
        ring=np.array([(radius*np.cos(a),radius*np.sin(a)) for a in np.arange(64)*np.pi/32])
        top=np.c_[ring,np.full(64,z)]
        bottom=np.c_[ring,np.full(64,-z)]
        faces=[]
        for i in range(64):
            j=(i+1)%64
            faces.extend(((top[i],bottom[i],bottom[j]),(top[i],bottom[j],top[j]),
                          (top[i],top[j],(0,0,z)),(bottom[i],bottom[j],(0,0,-z))))
        return np.array(faces)
    if shape.tag=="sphere":
        radius=float(shape.findtext("radius"))
        points=np.array([(radius*np.sin(theta)*np.cos(phi),radius*np.sin(theta)*np.sin(phi),
                          radius*np.cos(theta)) for theta in np.linspace(0,np.pi,33)
                         for phi in np.arange(64)*np.pi/32])
        faces=[]
        for ring in range(32):
            for i in range(64):
                a=ring*64+i
                b=ring*64+(i+1)%64
                faces.extend(((a,b,b+64),(a,b+64,a+64)))
        return points[np.array(faces)]
    raise ValueError(f"未知可见表面几何 {shape.tag}，需定义独立求交器")


class Scene:
    def __init__(self,path):
        """按实体名称保留可见几何，和 Gazebo 图像/深度不共享渲染管线。"""
        self.parts={}
        for model in ET.parse(path).findall("world/model"):
            group = model.get("name")
            t,r = pose(model)
            triangles=[]
            for link in model.findall("link"):
                p,q=pose(link)
                for visual in link.findall("visual"):
                    initial,orient=pose(visual)
                    shape=surface(visual.find("geometry"))
                    flat=shape.reshape(-1,3)
                    triangles.append(r.apply(q.apply(orient.apply(flat)+initial)+p).reshape(-1,3,3))
            if triangles:
                self.parts[group]=(t,np.concatenate(triangles))

    def first_hit(self,origin,direction,seconds,clip):
        """Möller–Trumbore 求交。方向的光轴分量为 1，t 等于光轴深度。"""
        hits=[]
        for group,(t,triangles) in self.parts.items():
            if group in ACTORS:
                x,y,z,heading=ACTORS[group](seconds)
                triangles=rotation((0,0,heading)).apply(triangles.reshape(-1,3)).reshape(-1,3,3)
                t=(x,y,z)
            a,b,c = triangles[:,0],triangles[:,1],triangles[:,2]
            e1,e2=b-a,c-a
            p=np.cross(direction,e2)
            det=np.einsum("ij,ij->i",e1,p)
            inv=np.divide(1,det,out=np.zeros_like(det),where=np.abs(det)>1e-10)
            q=np.cross(origin-t-a,e1)
            u=np.einsum("ij,ij->i",origin-t-a,p)*inv
            v=(q@direction)*inv
            d=np.einsum("ij,ij->i",e2,q)*inv
            result=d[(inv!=0)&(u>=0)&(v>=0)&(u+v<=1)&(d>=clip[0])&(d<=clip[1])]
            if result.size:
                hits.append((float(min(result)),group))
        return min(hits,default=(float("inf"),"sky"))


class Camera:
    def __init__(self,role,meta):
        mount,pitch=relative_camera(role)
        body=Rotation.from_quat(meta["quaternion"])
        self.center=np.asarray(meta["position"])+body.apply(mount)
        self.rotate=body*rotation((0,pitch,0))
        fx,_,cx,_,fy,cy,*_=meta["K"]
        self.focal=np.array([fx,fy])
        self.principal=np.array([cx,cy])
        self.width,self.height=CAMERAS["resolution_px"]
        self.clip=CAMERAS["clip_m"]

    def project(self,point):
        """用引擎发布的理想针孔参数返回像素坐标、光轴深度和视锥命中。"""
        x,y,z=self.rotate.inv().apply(np.asarray(point)-self.center)
        if x <= 0:
            return [None,None],x,False
        pixel=self.principal-self.focal*np.array([y,z])/x
        valid=(self.clip[0]<=x<=self.clip[1] and
               0<=pixel[0]<self.width and 0<=pixel[1]<self.height)
        return pixel,x,valid

    def ray(self,pixel):
        y,z=(self.principal-pixel)/self.focal
        return self.rotate.apply((1,y,z))


def calibration(root):
    """从棋盘真值计算投影，再从 Ogre2 RGB 实测角点与深度。"""
    path=root/"calibration/views/1.00"
    meta=json.loads((path/"capture.json").read_text())
    rows,cols=CAMERAS["calibration"]["squares_rows_cols"]
    cell=CAMERAS["calibration"]["cell_m"]
    distance=CAMERAS["calibration"]["optical_distance_m"]
    logs=[]
    for role,initial in zip(("L","H"),START["calibration"]):
        rgb=cv2.imread(str(path/f"{role}_rgb.png"))
        gray=cv2.cvtColor(rgb,cv2.COLOR_BGR2GRAY)
        found,corners=cv2.findChessboardCornersSB(gray,(cols-1,rows-1),cv2.CALIB_CB_EXHAUSTIVE)
        assert found,role
        mount,pitch=relative_camera(role)
        r=rotation((0,pitch,0))
        optical_origin=np.asarray(initial[:3])+mount
        points=[optical_origin+r.apply((distance-.01,(u-cols/2)*cell,(v-rows/2)*cell))
                for v in range(1,rows) for u in range(1,cols)]
        cam=Camera(role,meta[role])
        expected=np.asarray([cam.project(point)[0] for point in points])
        actual=corners.reshape(-1,2)
        errors=np.linalg.norm(expected[:,None]-actual[None,:],axis=2)
        x,y=linear_sum_assignment(errors)
        worst=float(errors[x,y].max())
        depths=np.load(path/f"{role}_depth.npy")
        depth=float(depths[int(cam.principal[1]),int(cam.principal[0])])
        assert worst<=CAMERAS["calibration"]["max_reprojection_px"],(role,worst)
        assert abs(depth-(distance-.01)) <= .025,(role,depth)
        painted=rgb.copy()
        cv2.drawChessboardCorners(painted,(cols-1,rows-1),corners,found)
        cv2.imwrite(str(path/f"{role}_calibration_corners.png"),painted)
        logs.append(dict(role=role,corners=len(actual),fx_px=cam.focal[0],fy_px=cam.focal[1],
                         cx_px=cam.principal[0],cy_px=cam.principal[1],max_error_px=worst,
                         rms_px=float(np.sqrt(np.mean(errors[x,y]**2))),depth_m=depth,
                         board_m=distance-.01))
    return logs


def raw_distance(image,px):
    u,v=map(int,np.rint(px))
    return float(image[np.clip(v,0,image.shape[0]-1),np.clip(u,0,image.shape[1]-1)])


def distance_agrees(a,b):
    # 容差包容像素中心约定、三角片边沿与 GPU 深度量化。
    return (not np.isfinite(a) and not np.isfinite(b)) or (
        np.isfinite(a) and np.isfinite(b) and abs(a-b)<=max(.22,.025*a))


def point_status(first,target):
    if not np.isfinite(first):
        return "clear"
    return "occluded" if first < target-.30 else "clear"


def inspect_view(scene,path,zone):
    """逐中心/边缘和世界探针核验，在独立证据图上标明遮挡，不改原始机载图。"""
    meta=json.loads((path/"capture.json").read_text())
    seconds=meta["stamp_ns"]*1e-9
    layers=[]
    measurements=[]
    for role in ("L","H"):
        state=meta[role]
        assert all(state[key]==meta["stamp_ns"] for key in ("rgb_stamp_ns","depth_stamp_ns","pose_stamp_ns"))
        cam=Camera(role,state)
        image=np.load(path/f"{role}_depth.npy")
        rgb=cv2.imread(str(path/f"{role}_rgb.png"))
        valid=np.isfinite(image)&(image>=cam.clip[0])&(image<=cam.clip[1])
        mask=np.where(valid,255,0).astype(np.uint8)
        cv2.imwrite(str(path/f"{role}_valid_depth.png"),mask)
        h,w=image.shape
        rays={"center":(int(w*.5),int(h*.5)),"left":(int(w*.14),int(h*.5)),
              "right":(int(w*.86),int(h*.5)),"upper":(int(w*.5),int(h*.15)),
              "lower":(int(w*.5),int(h*.85))}
        for name,px in rays.items():
            view=cam.ray(px)
            expected,hit=scene.first_hit(cam.center,view,seconds,cam.clip)
            measured=raw_distance(image,px)
            ok=distance_agrees(expected,measured)
            measurements.append(dict(zone=zone,nominal=path.name,stamp_ns=meta["stamp_ns"],role=role,
                                     probe=name,u=px[0],v=px[1],cpu_hit=hit,cpu_depth_m=expected,
                                     ogre_depth_m=measured,target_depth_m="",expected="first_surface",
                                     observed="first_surface" if ok else "diverged",status="PASS" if ok else "FAIL"))
        for name,xyz in TARGETS[zone].items():
            actor=xyz if isinstance(xyz,str) and xyz in ACTORS else None
            if actor:
                x,y,z,_=ACTORS[actor](seconds)
                xyz=x,y,z+1.20
            elif xyz == "slab_structures":
                hit_height,under=scene.first_hit(np.array((24.,47.,2.)),np.array((0.,0.,1.)),seconds,cam.clip)
                assert under == "slab_structures"
                xyz=24.,47.,2.+hit_height-.02
            px,depth,inside=cam.project(xyz)
            if inside:
                direction=cam.ray(px)
                expected,hit=scene.first_hit(cam.center,direction,seconds,cam.clip)
                measured=raw_distance(image,px)
                expected_label,actual_label=point_status(expected,depth),point_status(measured,depth)
                if actor and hit==actor:
                    # 探针落在车体内部时，车壳的首命中就是看见目标。
                    expected_label="target_visible"
                    actual_label="target_visible" if distance_agrees(expected,measured) else "unconfirmed"

                u,v=map(int,np.rint(px))
                color=(50,165,110) if actual_label in ("clear","target_visible") else (35,80,225)
                cv2.circle(rgb,(u,v),8,color,2)
                cv2.putText(rgb,name,(max(5,min(u+10,w-185)),max(23,v-7)),
                            cv2.FONT_HERSHEY_SIMPLEX,.53,color,2,cv2.LINE_AA)
            else:
                expected_label=actual_label="outside"
                measured=expected=""
                hit=""
            measurements.append(dict(zone=zone,nominal=path.name,stamp_ns=meta["stamp_ns"],role=role,
                                     probe=name,u=px[0],v=px[1],cpu_hit=hit,cpu_depth_m=expected,
                                     ogre_depth_m=measured,target_depth_m=depth,expected=expected_label,
                                     observed=actual_label,status="PASS" if expected_label==actual_label else "FAIL"))
        layers.append(rgb)
    cv2.imwrite(str(path/"visibility_probes.png"),np.hstack(layers))
    diagram, ax=plt.subplots(figsize=(8,4))
    for role,color in (("L","#27a7c7"),("H","#d07828")):
        ray=[row for row in measurements if row["role"]==role and row["probe"] in ("center","left","right","upper","lower")]
        xx=np.arange(len(ray))+(-.08 if role=="L" else .08)
        ax.scatter(xx,[r["ogre_depth_m"] for r in ray],color=color,label=f"{role} Ogre2",s=28)
        ax.scatter(xx,[r["cpu_depth_m"] for r in ray],color=color,marker="x",label=f"{role} mesh ray",s=48)
    ax.set_xticks(range(5),("Center","Left","Right","Upper","Lower"))
    ax.set_ylabel("First surface axial depth (m)")
    ax.grid(alpha=.24)
    ax.legend(fontsize=8)
    diagram.tight_layout()
    diagram.savefig(path/"ray_profile.png",dpi=110)
    plt.close(diagram)
    return measurements


def write_csv(path,rows):
    with path.open("w") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def compare_modes(gui,headless):
    """按相同核验窗、机号和探针比较两种运行模式。原始时戳分别保留。"""
    keys=("zone","nominal","role","probe")
    def records(directory):
        with (directory/"occlusion.csv").open() as stream:
            return {tuple(row[field] for field in keys):row for row in csv.DictReader(stream)}
    graphics=records(gui)
    egl=records(headless)
    assert graphics.keys()==egl.keys()
    results=[]
    for key,left in graphics.items():
        right=egl[key]
        same_frame=left["stamp_ns"]==right["stamp_ns"]
        same_label=left["observed"]==right["observed"]
        same_surface=left["cpu_hit"]==right["cpu_hit"]
        pair_pass=(left["status"]==right["status"]=="PASS" and same_label and same_surface)
        delta=""
        if left["ogre_depth_m"] and right["ogre_depth_m"]:
            a,b=(float(r["ogre_depth_m"]) for r in (left,right))
            if np.isfinite(a) and np.isfinite(b):
                delta=abs(a-b)
                if same_frame:
                    pair_pass=pair_pass and distance_agrees(a,b)
            elif same_frame:
                pair_pass=pair_pass and not np.isfinite(a) and not np.isfinite(b)
        results.append(dict(zip(keys,key),gui_ns=left["stamp_ns"],egl_ns=right["stamp_ns"],
                            same_stamp=same_frame,gui_status=left["observed"],egl_status=right["observed"],
                            gui_first=left["cpu_hit"],egl_first=right["cpu_hit"],delta_m=delta,
                            status="PASS" if pair_pass else "FAIL"))
    write_csv(gui.parent/"gui_egl_comparison.csv",results)
    fails=[row for row in results if row["status"]!="PASS"]
    print(f"GUI / EGL 同窗首命中与语义一致 {len(results)-len(fails)}/{len(results)}。")
    assert not fails,fails


def compare_depth_frames(first, second):
    """对严格同刻的完整深度图进行逐像素回归，同时验证 H 高度和 RGB 缺材质。"""
    rows = []
    for zone, times in SAMPLES.items():
        for nominal in times:
            left, right = (root / zone / "views" / f"{nominal:.2f}" for root in (first, second))
            a, b = [json.loads((folder / "capture.json").read_text()) for folder in (left, right)]
            assert a["stamp_ns"] == b["stamp_ns"], (zone, nominal, a["stamp_ns"], b["stamp_ns"])
            assert 14 <= a["H"]["position"][2] <= 18 and 14 <= b["H"]["position"][2] <= 18
            for role in ("L", "H"):
                x, y = [np.load(folder / f"{role}_depth.npy") for folder in (left, right)]
                assert x.shape == y.shape == (540, 960)
                valid = np.isfinite(x)
                assert np.array_equal(valid, np.isfinite(y))
                delta = float(np.max(np.abs(x[valid] - y[valid]), initial=0))
                for folder, meta in ((left, a), (right, b)):
                    assert all(meta[role][key] == meta["stamp_ns"]
                               for key in ("rgb_stamp_ns", "depth_stamp_ns", "pose_stamp_ns"))
                    rgb = cv2.imread(str(folder / f"{role}_rgb.png"))
                    assert rgb.shape == (540, 960, 3)
                    blue, green, red = cv2.split(rgb)
                    assert not np.any((blue > 200) & (green < 40) & (red > 200))
                assert delta == 0, (zone, nominal, role, delta)
                rows.append(dict(zone=zone, nominal_s=nominal, role=role, stamp_ns=a["stamp_ns"],
                                 h_z_m=a["H"]["position"][2], max_delta_m=delta, pixels=x.size))
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    parser.add_argument("--diagnose",action="store_true")
    parser.add_argument("--compare",type=Path,help="与另一根目录已复核的 EGL 数据比较")
    args=parser.parse_args()
    log=[]
    write_csv(args.root/"intrinsic_calibration.csv",calibration(args.root))
    for zone in TARGETS:
        loc=args.root/zone
        scene=Scene(loc/"camera_world.sdf")
        for nominal in SAMPLES[zone]:
            log.extend(inspect_view(scene,loc/"views"/f"{nominal:.2f}",zone))
    write_csv(args.root/"occlusion.csv",log)
    labels={(r["zone"],r["role"],r["probe"],r["observed"]) for r in log}
    for expected in (("z1","L","W1_behind","occluded"),("z1","H","W1_behind","clear"),
                     ("z2","L","S1_deck_face","clear"),("z2","H","S1_deck_face","occluded"),
                     ("z3","L","branch_vehicle","occluded"),("z3","L","branch_vehicle","target_visible"),
                     ("z4","H","P1_risk","clear"),("z4_far","H","P2_risk","clear")):
        assert expected in labels,expected
    # 统一外廓在近裁剪前。城市命中与本机外壳遮挡分开记录。
    cases=[]
    for role in ("L","H"):
        mount,pitch=relative_camera(role)
        furthest=float(np.dot(np.asarray((.261,0,-.091))-mount,
                              rotation((0,pitch,0)).apply((1.,0.,0.))))
        assert furthest < CAMERAS["clip_m"][0]
        cases.append(dict(role=role,body_max_axial_m=furthest,near_clip_m=CAMERAS["clip_m"][0],
                          classification="own_frame_before_near_clip"))
    write_csv(args.root/"self_occlusion.csv",cases)
    mismatches=[row for row in log if row["status"]!="PASS"]
    print(f"独立 ray / depth 核验 {len(log)-len(mismatches)}/{len(log)}。")
    for row in mismatches:
        print(row)
    if not args.diagnose:
        assert not mismatches
    if args.compare is not None:
        compare_modes(args.root,args.compare)
        write_csv(args.root.parent/"depth_pixel_regression.csv", compare_depth_frames(args.root, args.compare))


if __name__=="__main__":
    main()
