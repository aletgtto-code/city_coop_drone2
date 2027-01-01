#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a02_viz_node.py
所属步骤：A02（确定街区总图、道路高程与路线族）
功能说明：
  本节点在 ROS 2 Humble 中读取 world/zones.yaml、routes/anchors.yaml 与
  world/base/road_surface.npz，向预配置全窗口 RViz2 实时发布三组 3D 可视化话题：
  1. /subject2/a02_site_markers：14 栋建筑体块（高亮核心遮挡楼 BLDG_IE_N）与道路网轮廓；
  2. /subject2/a02_route_markers：四类灾损区、等待区、恢复段、L1–L5 路线（精确抬升至
     z0(x,y)+2.0 m 基准高度并随东坡道连续起伏）、双机初位 L(z=2m)/H(z=20m) 及 P1/P2 冲突点；
  3. /subject2/a02_hud_markers：监听 /clock 实时显示 [PAUSED - 等待终端输入 y] 或 [RUNNING]。
坐标系与时间语义：
  - 世界坐标系：world（ENU：东 X、北 Y、天 Z，单位：m）；
  - 时间语义：全部静态 TF 与 Marker 统一使用零时间戳 RosTime(sec=0, nanosec=0)，
    兼容 RViz2 开启 use_sim_time:=true 且仿真处于暂停态（/clock 停滞）时的稳定渲染。
================================================================================
"""

import math
import time
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np
import rclpy
import yaml
from builtin_interfaces.msg import Time as RosTime
from geometry_msgs.msg import Point, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


# ==================== 第一部分：工程路径与颜色映射常量 ====================
PROJECT_ROOT = Path(__file__).resolve().parent.parent
ZONES_YAML = PROJECT_ROOT / "world" / "zones.yaml"
ANCHORS_YAML = PROJECT_ROOT / "routes" / "anchors.yaml"
ROAD_NPZ = PROJECT_ROOT / "world" / "base" / "road_surface.npz"

ROUTE_COLORS: Dict[str, Tuple[float, float, float]] = {
    "L1": (0.00, 0.90, 1.00),
    "L2": (1.00, 0.92, 0.23),
    "L3": (1.00, 0.60, 0.00),
    "L4": (0.91, 0.12, 0.39),
    "L5": (0.10, 0.98, 0.45),
}

ZONE_COLORS: Dict[str, Tuple[float, float, float]] = {
    "Z1_WALL": (0.85, 0.33, 0.31),
    "Z2_SLAB": (0.94, 0.68, 0.31),
    "Z3_TRAFFIC": (0.36, 0.75, 0.87),
    "Z4_SEQUENCE": (0.61, 0.35, 0.71),
}


# ==================== 第二部分：灾前高程网格双线性插值工具 ====================
class RoadElevationLookup:
    """从 world/base/road_surface.npz 加载 0.5 m 高程网格并提供任意点双线性插值。"""

    def __init__(self, npz_path: Path) -> None:
        data = np.load(npz_path)
        self._x = data["x_vec"].astype(np.float64)
        self._y = data["y_vec"].astype(np.float64)
        self._z0 = data["z0_m"].astype(np.float64)
        self._dx = float(self._x[1] - self._x[0])
        self._dy = float(self._y[1] - self._y[0])

    def query(self, x: float, y: float) -> float:
        """返回给定 (x, y) 处的灾前路面高程 z0（m）。"""
        fx = np.clip((x - self._x[0]) / self._dx, 0.0, len(self._x) - 1.0001)
        fy = np.clip((y - self._y[0]) / self._dy, 0.0, len(self._y) - 1.0001)
        ix, iy = int(fx), int(fy)
        tx, ty = fx - ix, fy - iy
        z00 = self._z0[iy, ix]
        z10 = self._z0[iy, ix + 1]
        z01 = self._z0[iy + 1, ix]
        z11 = self._z0[iy + 1, ix + 1]
        return float((1 - tx) * (1 - ty) * z00 + tx * (1 - ty) * z10 + (1 - tx) * ty * z01 + tx * ty * z11)


# ==================== 第三部分：A02 RViz2 可视化节点 ====================
class A02SiteVizNode(Node):
    """发布 160x120 m 街区、道路高程路线族与实时仿真暂停/推进状态的 ROS 2 节点。"""

    def __init__(self) -> None:
        super().__init__("subject2_a02_site_viz")

        self._zones: Dict[str, Any] = yaml.safe_load(ZONES_YAML.read_text(encoding="utf-8"))
        self._anchors: Dict[str, Any] = yaml.safe_load(ANCHORS_YAML.read_text(encoding="utf-8"))
        self._elev = RoadElevationLookup(ROAD_NPZ)

        self._sim_time_sec: float = 0.0
        self._last_advance_wall: float = 0.0

        clock_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._clock_sub = self.create_subscription(Clock, "/clock", self._on_clock, clock_qos)

        self._site_pub = self.create_publisher(MarkerArray, "/subject2/a02_site_markers", 10)
        self._route_pub = self.create_publisher(MarkerArray, "/subject2/a02_route_markers", 10)
        self._hud_pub = self.create_publisher(MarkerArray, "/subject2/a02_hud_markers", 10)

        # 发布双机初始位置静态 TF（world -> start_low_L / start_high_H）
        self._tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_tfs()

        # 预构建静态街区与路线 Marker，墙钟定时重发确保晚启动的 RViz2 立即收到全量图形
        self._site_markers = self._build_site_markers()
        self._route_markers = self._build_route_and_zone_markers()

        self._static_timer = self.create_timer(1.0, self._publish_static_markers)
        self._hud_timer = self.create_timer(0.25, self._publish_hud)
        self.get_logger().info("A02 街区总图与路线族可视化节点已启动。")

    def _publish_static_tfs(self) -> None:
        """发布起点缓冲处双机初始位置静态 TF（零时间戳兼容 use_sim_time 暂停态）。"""
        zero_t = RosTime(sec=0, nanosec=0)
        init_poses = self._zones["dual_uav_initial_poses"]
        tfs: List[TransformStamped] = []
        for child, key in [("start_low_L", "low_uav_L"), ("start_high_H", "high_uav_H")]:
            p = init_poses[key]
            tf = TransformStamped()
            tf.header.stamp = zero_t
            tf.header.frame_id = "world"
            tf.child_frame_id = child
            tf.transform.translation.x = float(p["x"])
            tf.transform.translation.y = float(p["y"])
            tf.transform.translation.z = float(p["z"])
            tf.transform.rotation.w = 1.0
            tfs.append(tf)
        self._tf_broadcaster.sendTransform(tfs)

    # ==================== 第四部分：建筑、道路与路线 Marker 构造 ====================
    def _build_site_markers(self) -> MarkerArray:
        """构造 14 栋城市建筑体块（高亮核心遮挡楼 BLDG_IE_N）与道路基底 MarkerArray。"""
        arr = MarkerArray()
        zero_t = RosTime(sec=0, nanosec=0)
        mid = 1

        # 道路基底条带
        for rid, r in self._zones["roads"].items():
            m = Marker()
            m.header.frame_id = "world"
            m.header.stamp = zero_t
            m.ns = "roads"
            m.id = mid
            mid += 1
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = 0.5 * (r["x_min"] + r["x_max"])
            m.pose.position.y = 0.5 * (r["y_min"] + r["y_max"])
            m.pose.position.z = 0.02
            m.pose.orientation.w = 1.0
            m.scale.x = float(r["x_max"] - r["x_min"])
            m.scale.y = float(r["y_max"] - r["y_min"])
            m.scale.z = 0.04
            m.color.r, m.color.g, m.color.b, m.color.a = 0.24, 0.26, 0.29, 0.90
            arr.markers.append(m)

        # 14 栋城市建筑
        for b in self._zones["buildings"]:
            m = Marker()
            m.header.frame_id = "world"
            m.header.stamp = zero_t
            m.ns = "buildings"
            m.id = mid
            mid += 1
            m.type = Marker.CUBE
            m.action = Marker.ADD
            cx = 0.5 * (b["x_min"] + b["x_max"])
            cy = 0.5 * (b["y_min"] + b["y_max"])
            h = float(b["height"])
            m.pose.position.x = cx
            m.pose.position.y = cy
            m.pose.position.z = 0.5 * h
            m.pose.orientation.w = 1.0
            m.scale.x = float(b["x_max"] - b["x_min"])
            m.scale.y = float(b["y_max"] - b["y_min"])
            m.scale.z = h
            if b["id"] == "BLDG_IE_N":
                m.color.r, m.color.g, m.color.b, m.color.a = 0.72, 0.28, 0.28, 0.78
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.62, 0.65, 0.69, 0.55
            arr.markers.append(m)

        return arr

    def _build_route_and_zone_markers(self) -> MarkerArray:
        """构造四类灾损区、等待区、恢复段、L1–L5 3D 基准路线与 P1/P2 冲突点 MarkerArray。"""
        arr = MarkerArray()
        zero_t = RosTime(sec=0, nanosec=0)
        mid = 1

        # 四类灾损区地面框
        for dz in self._zones["disaster_zones"]:
            bd = dz["bounds"]
            rr, gg, bb = ZONE_COLORS[dz["id"]]
            m = Marker()
            m.header.frame_id = "world"
            m.header.stamp = zero_t
            m.ns = "disaster_zones"
            m.id = mid
            mid += 1
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = 0.5 * (bd["x_min"] + bd["x_max"])
            m.pose.position.y = 0.5 * (bd["y_min"] + bd["y_max"])
            m.pose.position.z = 0.12
            m.pose.orientation.w = 1.0
            m.scale.x = float(bd["x_max"] - bd["x_min"])
            m.scale.y = float(bd["y_max"] - bd["y_min"])
            m.scale.z = 0.12
            m.color.r, m.color.g, m.color.b, m.color.a = rr, gg, bb, 0.48
            arr.markers.append(m)

        # 安全恢复段（绿色）
        for rec in self._zones["recovery_segments"]:
            bd = rec["bounds"]
            m = Marker()
            m.header.frame_id = "world"
            m.header.stamp = zero_t
            m.ns = "recovery_segments"
            m.id = mid
            mid += 1
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = 0.5 * (bd["x_min"] + bd["x_max"])
            m.pose.position.y = 0.5 * (bd["y_min"] + bd["y_max"])
            m.pose.position.z = 0.10
            m.pose.orientation.w = 1.0
            m.scale.x = float(bd["x_max"] - bd["x_min"])
            m.scale.y = float(bd["y_max"] - bd["y_min"])
            m.scale.z = 0.10
            m.color.r, m.color.g, m.color.b, m.color.a = 0.18, 0.80, 0.44, 0.45
            arr.markers.append(m)

        # L1–L5 开发路线（按 1 m 采样并叠加 z0(x,y) + 2.0 m 基准高度，清晰呈现东坡道三维曲线）
        for idx, route in enumerate(self._anchors["dev_routes"]):
            m = Marker()
            m.header.frame_id = "world"
            m.header.stamp = zero_t
            m.ns = "dev_routes"
            m.id = mid
            mid += 1
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = 0.45
            rr, gg, bb = ROUTE_COLORS[route["family"]]
            m.color.r, m.color.g, m.color.b, m.color.a = rr, gg, bb, 0.95

            pts = route["waypoints_xy"]
            z_bias = (idx - 2) * 0.12  # 轻微视觉分层避免重叠线段遮挡
            for seg in range(len(pts) - 1):
                x0, y0 = pts[seg]
                x1, y1 = pts[seg + 1]
                steps = max(2, int(math.ceil(math.hypot(x1 - x0, y1 - y0))))
                for k in range(steps + 1):
                    t = k / steps
                    px = x0 + t * (x1 - x0)
                    py = y0 + t * (y1 - y0)
                    pz = self._elev.query(px, py) + 2.0 + z_bias
                    m.points.append(Point(x=float(px), y=float(py), z=float(pz)))
            arr.markers.append(m)

        # 观测冲突风险点 P1 / P2（红色警示球）
        cp = self._zones["occlusion_conflict_pair"]
        for key in ("risk_point_1", "risk_point_2"):
            rp = cp[key]
            m = Marker()
            m.header.frame_id = "world"
            m.header.stamp = zero_t
            m.ns = "conflict_pair"
            m.id = mid
            mid += 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(rp["x"])
            m.pose.position.y = float(rp["y"])
            m.pose.position.z = float(rp["z"])
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 2.4
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.12, 0.25, 0.95
            arr.markers.append(m)

        return arr

    # ==================== 第五部分：时钟回调与定时发布 ====================
    def _on_clock(self, msg: Clock) -> None:
        """监听桥接仿真时钟更新当前仿真时间与运行状态。"""
        cur = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        if cur > self._sim_time_sec + 1e-6:
            self._last_advance_wall = time.monotonic()
        self._sim_time_sec = cur

    def _publish_static_markers(self) -> None:
        """周期性重发街区与路线 MarkerArray，确保 RViz2 随时连接可见。"""
        self._site_pub.publish(self._site_markers)
        self._route_pub.publish(self._route_markers)

    def _publish_hud(self) -> None:
        """在街区中心上方发布实时仿真暂停/运行状态 HUD 文本标牌。"""
        is_running = self._last_advance_wall > 0.0 and (time.monotonic() - self._last_advance_wall) < 0.6
        arr = MarkerArray()
        m = Marker()
        m.header.frame_id = "world"
        m.header.stamp = RosTime(sec=0, nanosec=0)
        m.ns = "a02_hud"
        m.id = 1
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x = 80.0
        m.pose.position.y = 60.0
        m.pose.position.z = 36.0
        m.pose.orientation.w = 1.0
        m.scale.z = 3.2
        if is_running:
            m.text = f"Subject2 A02 Site Layout (160x120m) [RUNNING]\nSim Time: {self._sim_time_sec:.3f} s | 4 Zones | L1-L5 + L6 Unseen"
            m.color.r, m.color.g, m.color.b, m.color.a = 0.20, 0.95, 0.45, 1.0
        else:
            m.text = f"Subject2 A02 Site Layout (160x120m) [PAUSED]\nSim Time: {self._sim_time_sec:.3f} s | Waiting for terminal 'y'"
            m.color.r, m.color.g, m.color.b, m.color.a = 1.00, 0.82, 0.15, 1.0
        arr.markers.append(m)
        self._hud_pub.publish(arr)


def main() -> None:
    """节点主入口，支持 Ctrl+C 与外部关闭信号安全退出。"""
    rclpy.init()
    node = A02SiteVizNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # 外部 SIGTERM 触发上下文关闭时静默退出，避免无害堆栈干扰日志
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
