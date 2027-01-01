#!/usr/bin/env python3
"""从 Gazebo 里程计生成 RViz 双机模型、投影窗、TF、速度和包络。"""
import math
import xml.etree.ElementTree as ET
from pathlib import PurePosixPath
from collections import deque

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose, Quaternion, TransformStamped, Vector3
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import ColorRGBA
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from a08_generate_airframe import MODEL, PALETTE, PHYSICS, SETTINGS
from a08_world import INIT, ROLES

COLORS = {"L": (0.10, 0.78, 0.97), "H": (0.98, 0.61, 0.22)}


def orientation(roll, pitch, yaw):
    """SDF 欧拉角转 ROS x/y/z/w 四元数。"""
    cr, cp, cy = (math.cos(angle/2) for angle in (roll, pitch, yaw))
    sr, sp, sy = (math.sin(angle/2) for angle in (roll, pitch, yaw))
    return Quaternion(x=sr*cp*cy-cr*sp*sy, y=cr*sp*cy+sr*cp*sy,
                      z=cr*cp*sy-sr*sp*cy, w=cr*cp*cy+sr*sp*sy)


class DualViz(Node):
    def __init__(self):
        super().__init__("a08_dual_visualization")
        self.states = {}
        self.paths = {role: deque(maxlen=1200) for role in ROLES}
        self.stamps = {}
        self.transforms = TransformBroadcaster(self)
        self.mounts = StaticTransformBroadcaster(self)
        local = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.markers = self.create_publisher(MarkerArray, "/a08/markers", local)
        self.projections = {view: self.create_publisher(Image, f"/a08/viz/{view}", local)
                            for view in ("top", "side")}
        self.frames = {}
        for role in ROLES:
            p = INIT[role]
            self.frames[role] = Pose(position=Point(x=p["x"], y=p["y"], z=p["z"]),
                                     orientation=orientation(0, 0, p["yaw_rad"]))
            self.create_subscription(Odometry, f"/{role}/odom",
                                     lambda message, role=role: self.receive(role, message), 10)
        self.model = ET.parse(MODEL / "model.sdf").find("model")
        self.airframes = {role: self.airframe(role) for role in ROLES}
        self.clock_wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.15, self.draw, clock=self.clock_wall)
        self.mounts.sendTransform([
            TransformStamped(header=self.header(f"{role}/body"), child_frame_id=f"{role}/camera_mount",
                             transform=self.mount_transform())
            for role in ROLES])

    def mount_transform(self):
        from geometry_msgs.msg import Transform
        return Transform(translation=Vector3(x=PHYSICS["camera_mount_flu"][0],
                                             y=PHYSICS["camera_mount_flu"][1],
                                             z=PHYSICS["camera_mount_flu"][2]),
                         rotation=Quaternion(w=1.0))

    def header(self, frame="world"):
        from std_msgs.msg import Header
        return Header(stamp=self.get_clock().now().to_msg(), frame_id=frame)

    def receive(self, role, message):
        """里程计为唯一动态数据源；时钟回卷时清理上一回合的轨迹历史。"""
        stamp = message.header.stamp
        time = stamp.sec + stamp.nanosec*1e-9
        if time < self.stamps.get(role, 0):
            self.paths[role].clear()
        self.stamps[role] = time
        self.states[role] = message
        self.frames[role] = message.pose.pose
        if not self.paths[role] or time > self.paths[role][-1][0]:
            self.paths[role].append((time, message.pose.pose.position))

    def marker(self, frame, group, index, kind, color, alpha=1.0):
        return Marker(header=self.header(frame), ns=group, id=index, type=kind,
                      action=Marker.ADD, color=ColorRGBA(r=color[0], g=color[1], b=color[2], a=alpha),
                      pose=Pose(orientation=Quaternion(w=1.0)))

    def airframe(self, role):
        """RViz 复用 Gazebo 的 SDF 尺寸和原始几何；TF 提供动态机体位姿。"""
        kinds = {"mesh": Marker.MESH_RESOURCE, "box": Marker.CUBE, "sphere": Marker.SPHERE,
                 "ellipsoid": Marker.SPHERE, "cylinder": Marker.CYLINDER}
        out = []
        for link in self.model.findall("link"):
            offset = link.findtext("pose", "0 0 0 0 0 0")
            offset = [float(number) for number in offset.split()][:3]
            for element in link.findall("visual"):
                geo = element.find("geometry")[0]
                rgb = [float(c) for c in element.findtext("material/diffuse").split()][:3]
                item = self.marker(f"{role}/body", f"{role} Airframe", len(out), kinds[geo.tag], rgb)
                x, y, z, roll, pitch, yaw = (float(n) for n in element.findtext("pose").split())
                item.pose.position = Point(x=x+offset[0], y=y+offset[1], z=z+offset[2])
                item.pose.orientation = orientation(roll, pitch, yaw)
                if geo.tag == "mesh":
                    item.mesh_resource = (MODEL / "meshes" / PurePosixPath(geo.findtext("uri")).name).as_uri()
                    scale = (1., 1., 1.)
                elif geo.tag == "cylinder":
                    diameter = 2*float(geo.findtext("radius"))
                    scale = (diameter, diameter, float(geo.findtext("length")))
                elif geo.tag == "ellipsoid":
                    scale = tuple(2*float(x) for x in geo.findtext("radii").split())
                else:
                    scale = (2*float(geo.findtext("radius")),)*3
                item.scale = Vector3(x=scale[0], y=scale[1], z=scale[2])
                item.header.stamp.sec = 0
                item.header.stamp.nanosec = 0
                item.frame_locked = True
                out.append(item)
        return out

    def projections_image(self, view):
        """正交投影是里程计诊断画面，物理相机始终保持 A08 未上电。"""
        image = np.full((240, 420, 3), (29, 26, 22), dtype=np.uint8)
        axis = "y" if view == "top" else "z"
        low, high = (9, 39) if view == "top" else (0, 28)

        def transform(x, coordinate):
            return (int(32+(x+12)*7), int(205-(coordinate-low)*165/(high-low)))

        cv2.putText(image, "TOP / ENU (m)" if view == "top" else "SIDE / altitude (m)", (16, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (220, 228, 234), 1, cv2.LINE_AA)
        for x in range(-10, 44, 5):
            bottom, top = transform(x, low), transform(x, high)
            cv2.line(image, bottom, top, (61, 55, 50))
            cv2.putText(image, str(x), (bottom[0]-5, 222), cv2.FONT_HERSHEY_SIMPLEX, .34, (164, 165, 160))
        for scale in range(low, high+1, 5):
            start, end = transform(-12, scale), transform(42, scale)
            cv2.line(image, start, end, (61, 55, 50))
        for role in ROLES:
            color = tuple(int(c*255) for c in reversed(COLORS[role]))
            trace = [transform(p.x, getattr(p, axis)) for _, p in self.paths[role]]
            if len(trace) > 1:
                cv2.polylines(image, [np.asarray(trace, dtype=np.int32)], False, color, 1, cv2.LINE_AA)
            p = self.frames[role].position
            x, y = transform(p.x, getattr(p, axis))
            cv2.circle(image, (x, y), 7, color, -1, cv2.LINE_AA)
            cv2.putText(image, role, (x+(10 if role == "L" else -21), y-5),
                        cv2.FONT_HERSHEY_SIMPLEX, .6, color, 1, cv2.LINE_AA)
        self.projections[view].publish(Image(header=self.header(), height=240, width=420,
                                            encoding="bgr8", step=420*3, data=image.tobytes()))

    def draw(self):
        """暂停时绘制计划初态。推进后用仿真时钟和最新实测状态刷新。"""
        transforms, markers = [], []
        for role in ROLES:
            pose = self.frames[role]
            transform = TransformStamped(header=self.header(), child_frame_id=f"{role}/body")
            transform.transform.translation = Vector3(x=pose.position.x, y=pose.position.y, z=pose.position.z)
            transform.transform.rotation = pose.orientation
            transforms.append(transform)
            markers.extend(self.airframes[role])
            color = COLORS[role]
            hull = self.marker("world", f"{role} envelope", 0, Marker.CYLINDER, color, .16)
            d = 2*SETTINGS["limits"]["hull_radius_m"]
            hull.scale = Vector3(x=d, y=d, z=2*SETTINGS["limits"]["hull_half_height_m"])
            hull.pose.position = pose.position
            path = self.marker("world", f"{role} track", 0, Marker.LINE_STRIP, color)
            path.scale.x = .045
            path.points = [point for _, point in self.paths[role]]
            status = self.marker("world", f"{role} speed", 0, Marker.TEXT_VIEW_FACING, color)
            status.scale.z = .53
            status.pose.position = Point(x=pose.position.x, y=pose.position.y, z=pose.position.z+.65)
            speed = self.states[role].twist.twist.linear if role in self.states else Vector3()
            status.text = f"{role} {'Low survey' if role == 'L' else 'High observation'}  {math.hypot(speed.x, speed.y, speed.z):.2f} m/s"
            markers.extend((hull, path, status))
        self.transforms.sendTransform(transforms)
        self.markers.publish(MarkerArray(markers=markers))
        for view in self.projections:
            self.projections_image(view)


def main():
    rclpy.init()
    node = DualViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
