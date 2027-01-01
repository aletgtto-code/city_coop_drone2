#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a01_clock_viz_node.py
所属步骤：A01（冻结任务边界、工程入口与技术假设）
功能说明：
  本节点作为 A01 空引擎可视化辅助节点运行在 ROS 2 Humble 中，职责包括：
  1. 订阅由 ros_gz_bridge 从 Ignition Gazebo Fortress 桥接来的 /clock 仿真时钟话题；
  2. 发布静态坐标变换（world -> ref_altitude_2m，Z=+2.0 m），在 RViz2 中直观呈现 2.0 m 近地基准高度面；
  3. 周期性向 /subject2/a01_status_markers 发布 3D 状态标注（MarkerArray）：
     - 在用户尚未输入 y 解除仿真暂停时，显示当前仿真时间为 0.000 s [PAUSED - Waiting for terminal 'y']；
     - 在用户输入 y 启动仿真后，实时刷新仿真时钟与推进状态 [RUNNING]，直观验证时钟推进与重置。
坐标系与时间语义：
  - 坐标系：世界固定坐标系 world（ENU：东 X、北 Y、天 Z，单位：米）；
  - 时间语义：主刷新定时器基于系统墙钟（Wall Timer，5 Hz），且静态 TF 与 Marker 使用零时间戳
    Time(sec=0, nanosec=0)，保证当 RViz2 启用 use_sim_time:=true 且仿真处于暂停态（/clock 停滞）时，
    RViz2 仍能稳定显示 3D 状态标牌、2 m 基准面与 Time 面板的暂停仿真时钟。
================================================================================
"""

import time
import rclpy
from builtin_interfaces.msg import Time as RosTime
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


# ==================== 第一部分：状态可视化节点类定义 ====================
class A01ClockVizNode(Node):
    """监控 Gazebo 仿真时钟并向 RViz2 发布基准标记与状态 HUD 的 ROS 2 节点。"""

    def __init__(self) -> None:
        """初始化订阅器、发布器、静态 TF 广播器与内部时钟状态缓存。"""
        super().__init__("subject2_a01_clock_viz")

        # 记录最新收到的仿真时间（秒）以及上一次变化时的系统时间戳，用于判断是否正在推进
        self._sim_time_sec: float = 0.0
        self._prev_sim_time_sec: float = 0.0
        self._last_advance_wall: float = 0.0
        self._clock_msg_count: int = 0

        # 订阅 /clock 话题（兼容 Gazebo 桥接常见的 Best-Effort 与 Reliable QoS）
        clock_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._clock_sub = self.create_subscription(
            Clock,
            "/clock",
            self._on_clock_msg,
            clock_qos,
        )

        # 发布 MarkerArray 到 RViz2，展示实时仿真时钟状态与 2m 基准高度参考框
        self._marker_pub = self.create_publisher(
            MarkerArray,
            "/subject2/a01_status_markers",
            10,
        )

        # 发布静态 TF：world -> ref_altitude_2m，直观标定计划中固定的 2.0 m 近地高度基准
        self._static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_reference_tf()

        # 使用墙钟定时器（0.2 s / 5 Hz），保证仿真暂停期间 RViz2 也能稳定刷新状态文字
        self._wall_timer = self.create_timer(0.2, self._publish_status_markers)
        self.get_logger().info(
            "A01 可视化状态节点已启动：正在监听 /clock 并向 /subject2/a01_status_markers 发布状态。"
        )

    # ==================== 第二部分：静态基准坐标系发布 ====================
    def _publish_static_reference_tf(self) -> None:
        """发布 world 到 ref_altitude_2m（Z=+2.0 m）的静态 TF（零时间戳兼容 use_sim_time 暂停态）。"""
        tf_msg = TransformStamped()
        tf_msg.header.stamp = RosTime(sec=0, nanosec=0)
        tf_msg.header.frame_id = "world"
        tf_msg.child_frame_id = "ref_altitude_2m"
        tf_msg.transform.translation.x = 0.0
        tf_msg.transform.translation.y = 0.0
        tf_msg.transform.translation.z = 2.0
        tf_msg.transform.rotation.w = 1.0
        self._static_tf_broadcaster.sendTransform(tf_msg)

    # ==================== 第三部分：/clock 仿真时钟回调 ====================
    def _on_clock_msg(self, msg: Clock) -> None:
        """接收桥接仿真时钟并检测时钟是否处于推进或重置状态。"""
        current_sim = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        self._clock_msg_count += 1

        # 如果仿真时间相比上一帧发生前进，则刷新推进墙钟时间戳
        if current_sim > self._sim_time_sec + 1e-6:
            self._last_advance_wall = time.monotonic()

        self._prev_sim_time_sec = self._sim_time_sec
        self._sim_time_sec = current_sim

    # ==================== 第四部分：RViz2 3D 状态标牌发布 ====================
    def _publish_status_markers(self) -> None:
        """组装并发布包含仿真状态文字和 2m 基准高度参考圆盘的 MarkerArray。"""
        now_wall = time.monotonic()
        is_running = (
            self._last_advance_wall > 0.0
            and (now_wall - self._last_advance_wall) < 0.6
        )
        # 零时间戳保证在 RViz2 开启 use_sim_time:=true 且仿真暂停时仍可即时渲染
        zero_stamp = RosTime(sec=0, nanosec=0)

        marker_array = MarkerArray()

        # Marker 1：悬浮在原点上方 (0, 0, 3.2 m) 的状态文本标牌
        text_marker = Marker()
        text_marker.header.frame_id = "world"
        text_marker.header.stamp = zero_stamp
        text_marker.ns = "a01_hud"
        text_marker.id = 1
        text_marker.type = Marker.TEXT_VIEW_FACING
        text_marker.action = Marker.ADD
        text_marker.pose.position.x = 0.0
        text_marker.pose.position.y = 0.0
        text_marker.pose.position.z = 3.2
        text_marker.pose.orientation.w = 1.0
        text_marker.scale.z = 0.45

        if is_running:
            text_marker.text = (
                f"Subject2 A01 Empty Engine [RUNNING]\n"
                f"Sim Time: {self._sim_time_sec:.3f} s  |  Step: 0.01 s  |  ENU"
            )
            text_marker.color.r = 0.20
            text_marker.color.g = 0.95
            text_marker.color.b = 0.40
            text_marker.color.a = 1.0
        else:
            text_marker.text = (
                f"Subject2 A01 Empty Engine [PAUSED]\n"
                f"Sim Time: {self._sim_time_sec:.3f} s  |  Waiting for terminal 'y'"
            )
            text_marker.color.r = 1.00
            text_marker.color.g = 0.80
            text_marker.color.b = 0.15
            text_marker.color.a = 1.0
        marker_array.markers.append(text_marker)

        # Marker 2：Z=2.0 m 处半透明参考圆盘，标示课题固定的 2 m 近地参考基准面
        ref_disc = Marker()
        ref_disc.header.frame_id = "world"
        ref_disc.header.stamp = zero_stamp
        ref_disc.ns = "a01_ref_plane"
        ref_disc.id = 2
        ref_disc.type = Marker.CYLINDER
        ref_disc.action = Marker.ADD
        ref_disc.pose.position.x = 0.0
        ref_disc.pose.position.y = 0.0
        ref_disc.pose.position.z = 2.0
        ref_disc.pose.orientation.w = 1.0
        ref_disc.scale.x = 4.0
        ref_disc.scale.y = 4.0
        ref_disc.scale.z = 0.02
        ref_disc.color.r = 0.20
        ref_disc.color.g = 0.65
        ref_disc.color.b = 1.00
        ref_disc.color.a = 0.28
        marker_array.markers.append(ref_disc)

        self._marker_pub.publish(marker_array)


# ==================== 第五部分：节点主入口与异常安全退出 ====================
def main() -> None:
    """初始化 rclpy 运行时，进入回调循环并在 Ctrl+C 或外部关闭信号时优雅释放资源。"""
    rclpy.init()
    node = A01ClockVizNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
