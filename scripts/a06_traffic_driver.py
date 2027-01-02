#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a06_traffic_driver.py
所属步骤：A06（场景三，相对完整道路上的移动人员和车辆）
功能说明：
  作为 ROS 2 + Ignition Gazebo 实时驱动节点，在用户输入 y 解除仿真暂停后，
  严格跟随 /clock 仿真时钟以 10 Hz 连续平滑调用 /world/subject2_a06_traffic/set_pose
  驱动 traffic_vehicle、ped_cross 与 ped_pause 沿 a06_generate_traffic.py 定义的
  连续轨迹运动（无定时瞬移跳点、脚点接地、车轮贴路），同时发布轨迹 MarkerArray 至 RViz2。
================================================================================
"""

import math
import subprocess
import sys
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Time as RosTime
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, str(Path(__file__).resolve().parent))
import a06_generate_traffic as gen


WORLD_NAME = "subject2_a06_traffic"
POSE_SERVICE = f"/world/{WORLD_NAME}/set_pose"


def yaw_to_quat(yaw: float):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class A06TrafficDriver(Node):
    def __init__(self) -> None:
        super().__init__("subject2_a06_traffic_driver")
        self._sim_t = 0.0
        self._last_cmd_t = -1.0
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        self._sub = self.create_subscription(Clock, "/clock", self._on_clock, qos)
        self._pub = self.create_publisher(MarkerArray, "/subject2/a06_traffic_markers", 10)
        self._timer = self.create_timer(0.12, self._tick)

    def _on_clock(self, msg: Clock) -> None:
        self._sim_t = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

    def _set_pose(self, name: str, x: float, y: float, z: float, yaw: float) -> None:
        qx, qy, qz, qw = yaw_to_quat(yaw)
        req = f'name: "{name}", position: {{x: {x:.3f}, y: {y:.3f}, z: {z:.3f}}}, orientation: {{x: {qx:.4f}, y: {qy:.4f}, z: {qz:.4f}, w: {qw:.4f}}}'
        subprocess.run(
            ["ign", "service", "-s", POSE_SERVICE, "--reqtype", "ignition.msgs.Pose", "--reptype", "ignition.msgs.Boolean", "--timeout", "300", "--req", req],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
        )

    def _tick(self) -> None:
        t = min(self._sim_t, 20.0)
        arr = MarkerArray()
        zt = RosTime(sec=0, nanosec=0)
        hud = Marker(); hud.header.frame_id = "world"; hud.header.stamp = zt
        hud.ns = "hud"; hud.id = 1; hud.type = Marker.TEXT_VIEW_FACING; hud.action = Marker.ADD
        hud.pose.position.x = 82.0; hud.pose.position.y = 58.0; hud.pose.position.z = 16.0
        hud.pose.orientation.w = 1.0; hud.scale.z = 2.0
        if self._sim_t <= 0.01:
            hud.text = "A06 Traffic Zone [PAUSED] | Waiting for terminal 'y'"
            hud.color.r, hud.color.g, hud.color.b, hud.color.a = 1.0, 0.82, 0.15, 1.0
        else:
            hud.text = f"A06 Traffic Zone [RUNNING] t={t:.2f}s | {'PRE-FORK EMPTY' if t < 6.0 else ('SAFE WINDOW' if t >= 15.2 else 'ACTIVE MERGE/CROSS')}"
            hud.color.r, hud.color.g, hud.color.b, hud.color.a = 0.2, 0.95, 0.45, 1.0
        arr.markers.append(hud)

        # 绘制动态位置标注球
        for idx, (mname, fn, rgb) in enumerate([
            ("ped_cross", gen.eval_ped_cross, (0.15, 0.9, 0.2)),
            ("ped_pause", gen.eval_ped_pause_turn, (1.0, 0.72, 0.1)),
            ("traffic_vehicle", gen.eval_veh_merge_out, (0.95, 0.2, 0.18)),
        ], start=2):
            x, y, z, yaw = fn(t)
            if self._sim_t > 0.01 and abs(t - self._last_cmd_t) >= 0.08:
                self._set_pose(mname, x, y, z, yaw)
            m = Marker(); m.header.frame_id = "world"; m.header.stamp = zt
            m.ns = "actors"; m.id = idx; m.type = Marker.SPHERE; m.action = Marker.ADD
            m.pose.position = Point(x=x, y=y, z=z + 1.2); m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 1.8 if mname == "traffic_vehicle" else 1.0
            m.color.r, m.color.g, m.color.b, m.color.a = rgb[0], rgb[1], rgb[2], 0.9
            arr.markers.append(m)

        if self._sim_t > 0.01 and abs(t - self._last_cmd_t) >= 0.08:
            self._last_cmd_t = t
        self._pub.publish(arr)


def main() -> None:
    rclpy.init(); node = A06TrafficDriver()
    try: rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    except Exception:
        if rclpy.ok(): raise
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == "__main__":
    main()
