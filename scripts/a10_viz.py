#!/usr/bin/env python3
"""显示隔离夹具的实际运动轨迹与独立接触状态，保留仿真时钟。"""
import csv
import json
from pathlib import Path
import signal
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Point,Pose,Quaternion,TransformStamped,Vector3
from rclpy.clock import Clock,ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy,QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import ColorRGBA,Header
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker,MarkerArray

from a10_fixture import COLOR

LABELS={"safe":"Safe clearance","close":"Margin violation","touch":"Physical contact"}


class Viz(Node):
    def __init__(self,folder):
        super().__init__("a10_fixture_viz")
        self.folder=folder
        self.cases=json.loads((folder/"cases.json").read_text())
        self.publisher=self.create_publisher(MarkerArray,"/a10/sweep",QoSProfile(
            depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.frames=StaticTransformBroadcaster(self)
        origin=TransformStamped(header=Header(frame_id="world"),child_frame_id="a10_fixture")
        origin.transform.rotation.w=1.
        self.frames.sendTransform(origin)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.18,self.draw,clock=self.steady)

    def marker(self,case,index,kind,rgb):
        return Marker(header=Header(frame_id="world",stamp=self.get_clock().now().to_msg()),
                      ns=case["case"],id=index,type=kind,action=Marker.ADD,
                      pose=Pose(orientation=Quaternion(w=1.)),
                      color=ColorRGBA(r=rgb[0],g=rgb[1],b=rgb[2],a=1.))

    def draw(self):
        """从原生求解器日志读实际落点，只通过引擎接触标志显示红色接触判定。"""
        markers=[]
        for case in self.cases:
            path=self.folder/f"{case['probe']}.csv"
            track=[]
            if path.exists():
                with path.open() as stream:
                    track=[r for r in csv.DictReader(stream) if r["contacts"] is not None]
            contact=any(int(row["contacts"]) for row in track)
            nominal=case["kind"]
            t=float(track[-1]["t"]) if track else 0.
            evaluated=t>=case["nominal_stop_s"]
            point=np.asarray(case["start"] if not track else [float(track[-1][k]) for k in "xyz"])
            normal=np.asarray(case["normal"])
            travel=(point-np.asarray(case["start"]))@normal
            approach=case["actor_speed"]*min(t,case["nominal_stop_s"])
            physical=case["initial_gap_m"]+travel-approach
            margin=physical-max(0.,case["outer_extra_m"])
            active="touch" if contact else ("close" if margin<case["safety_m"] else "safe")
            color=COLOR[active] if evaluated or contact else (.67,.73,.79)
            ray=self.marker(case,0,Marker.LINE_STRIP,color)
            ray.scale.x=.04
            ray.points=[Point(x=float(r["x"]),y=float(r["y"]),z=float(r["z"])) for r in track]
            if len(ray.points)<2:
                ray.action=Marker.DELETE
            markers.append(ray)
            dot=self.marker(case,1,Marker.SPHERE,color)
            dot.scale=Vector3(x=.42,y=.42,z=.42)
            dot.pose.position=Point(x=point[0],y=point[1],z=point[2])
            markers.append(dot)
            text=self.marker(case,2,Marker.TEXT_VIEW_FACING,color)
            anchor=np.asarray(case["anchor"])
            text.pose.position=Point(x=anchor[0],y=anchor[1],z=anchor[2]+1.6)
            text.scale.z=.55
            text.text=(LABELS[active] if contact else f"{LABELS[active]}  d={physical:.2f} m") if evaluated or contact else nominal.upper()+" TEST"
            markers.append(text)
            boundary=self.marker(case,3,Marker.LINE_LIST,(.35,.73,.89))
            boundary.scale.x=.025
            tangent=np.cross(normal,(0,0,1)) if abs(normal[2])<.5 else np.asarray((1,0,0))
            vertical=np.cross(normal,tangent)
            corners=[anchor+sign_u*tangent+sign_v*vertical for sign_u,sign_v in
                     ((-1,-1),(1,-1),(1,1),(-1,1))]
            boundary.points=[Point(x=p[0],y=p[1],z=p[2]) for i in range(4)
                             for p in (corners[i],corners[(i+1)%4])]
            markers.append(boundary)
        self.publisher.publish(MarkerArray(markers=markers))


def main():
    folder=Path(sys.argv[1])
    rclpy.init(args=[sys.argv[0],*sys.argv[2:]],signal_handler_options=SignalHandlerOptions.NO)
    def stop(_sig,_frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop)
    node=Viz(folder)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    main()
