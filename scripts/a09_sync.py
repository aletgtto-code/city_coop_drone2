#!/usr/bin/env python3
"""为两台机载 RGB-D 配对同物理步 TF，并保留未经加工的原图和浮点深度。"""
import csv
import json
import math
import signal
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from a08_viz import orientation
from a09_world import CAMERAS, ROLES, SAMPLES, relative_camera


def timestamp(msg):
    """所有同步键保留为整数纳秒，拒绝浮点取整关联。"""
    stamp = msg.header.stamp
    return stamp.sec*1_000_000_000+stamp.nanosec


def image_array(msg, dtype, channels):
    """消息行步长可能有填充，裁掉填充字节后保留深度的 Inf/NaN。"""
    unit = np.dtype(dtype).itemsize
    byte_order = ">" if msg.is_bigendian else "<"
    rows = np.frombuffer(msg.data, dtype=np.dtype(dtype).newbyteorder(byte_order)).reshape(
        msg.height, msg.step//unit)
    return rows[:, :msg.width*channels].reshape(msg.height, msg.width, *(() if channels == 1 else (channels,)))


class Sync(Node):
    def __init__(self, zone, folder, evidence):
        super().__init__("a09_camera_sync")
        # A11/A12 使用裁判清单登记的采证时刻，沿用 A09 每帧严格同刻的逻辑。
        mission=folder/"mission.json"
        self.video_clock = None
        if mission.is_file():
            metadata = json.loads(mission.read_text())
            timestamps = metadata["camera_samples_s"]
            if evidence and metadata.get("overview_video"):
                self.video_clock = (folder/"video_stamps.csv").open("w")
                self.video_clock.write("stamp_ns\n")
        else:
            timestamps=SAMPLES[zone]
        self.samples={round(seconds*1e9) for seconds in timestamps}
        self.period = int(1e9/CAMERAS["update_hz"])
        self.last_odom_stamp = 0
        self.maximum_wait_ns = 500_000_000
        self.folder = folder
        self.evidence = evidence
        self.pending = {}
        self.writers = {}
        self.latest = {}
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.stream_publishers = {}
        self.depth_previews = {}
        self.frames_log = (folder/"sync_frames.csv").open("w")
        self.report = csv.writer(self.frames_log)
        self.report.writerow(("stamp_ns","status","camera_transport_arrival_span_ms","channels"))
        transforms = []
        subscription_qos = QoSProfile(depth=24,reliability=ReliabilityPolicy.RELIABLE)
        for role in ROLES:
            # TF 链 world→body→camera_link (FLU)→camera_optical_frame (RDF)。
            translation, pitch = relative_camera(role)
            mount = TransformStamped(child_frame_id=f"{role}/camera_link")
            mount.header.frame_id = f"{role}/body"
            v = mount.transform.translation
            v.x,v.y,v.z = map(float,translation)
            mount.transform.rotation = orientation(0.,pitch,0.)
            optical = TransformStamped(child_frame_id=f"{role}/camera_optical_frame")
            optical.header.frame_id = mount.child_frame_id
            optical.transform.rotation = orientation(-math.pi/2,0.,-math.pi/2)
            transforms.extend((mount,optical))
            self.depth_previews[role] = self.create_publisher(
                Image,f"/a09/{role}/depth_preview",qos_profile_sensor_data)
            for kind, message, topic in (
                ("rgb",Image,"camera/image"),("depth",Image,"camera/depth_image"),
                ("info",CameraInfo,"camera/camera_info"),("odom",Odometry,"odom")):
                self.create_subscription(message,f"/{role}/{topic}",
                    lambda msg,key=(role,kind): self.receive(key,msg),subscription_qos)
                if kind != "odom":
                    self.stream_publishers[role,kind] = self.create_publisher(message,f"/a09/{role}/{kind}",qos_profile_sensor_data)
        self.create_subscription(Image,"/a09/overview",lambda msg:self.receive(("", "overview"),msg),subscription_qos)
        self.static_tf.sendTransform(transforms)
        self.required = {(role,kind) for role in ROLES for kind in ("rgb","depth","odom")}
        self.create_timer(.05,self.flush,clock=self.wall_clock)

    def close(self):
        """终止时记录仍缺失通道的采集时刻。"""
        for stamp, batch in sorted(self.pending.items()):
            if any(key[1] == "rgb" for key in batch):
                self.report.writerow((stamp,"incomplete","",len(batch)))
        for writer in self.writers.values():
            writer.release()
        if self.video_clock:
            self.video_clock.close()
        self.frames_log.close()

    def receive(self,key,msg):
        stamp = timestamp(msg)
        if key[1]=="info":
            self.latest[key] = msg
            return
        if key==("L","odom"):
            if stamp + 1_000_000_000 < self.last_odom_stamp:
                self.pending.clear()
            self.last_odom_stamp = stamp
        if stamp==0 or stamp%self.period:
            return
        batch = self.pending.setdefault(stamp,{})
        batch[key] = (msg,time.monotonic_ns())
        self.flush()

    def flush(self):
        # 不同 DDS 主题回调可跨帧乱序。给最早一批留出有界等待再审缺帧。
        now = time.monotonic_ns()
        for stamp,batch in sorted(self.pending.items()):
            overview = ("","overview")
            has_info = all((role,"info") in self.latest for role in ROLES)
            complete = self.required.issubset(batch) and has_info
            elapsed = now-min(received for _,received in batch.values())
            if elapsed < self.maximum_wait_ns and (not complete or overview not in batch):
                break
            if complete:
                self.publish(stamp,batch)
            else:
                missing = ",".join("/".join(key) for key in sorted(self.required-batch.keys()))
                self.report.writerow((stamp,"incomplete",missing,len(batch)))
            del self.pending[stamp]

    def publish(self,stamp,batch):
        transforms = []
        for role in ROLES:
            odom = batch[role,"odom"][0]
            pose = odom.pose.pose
            tf = TransformStamped(child_frame_id=f"{role}/body")
            tf.header.stamp = odom.header.stamp
            tf.header.frame_id = "world"
            v = tf.transform.translation
            v.x,v.y,v.z = pose.position.x,pose.position.y,pose.position.z
            tf.transform.rotation = pose.orientation
            transforms.append(tf)
            optical = f"{role}/camera_optical_frame"
            for kind in ("rgb","depth","info"):
                msg = self.latest[role,kind] if kind=="info" else batch[role,kind][0]
                msg.header.stamp = odom.header.stamp
                msg.header.frame_id = optical
                self.stream_publishers[role,kind].publish(msg)
            if self.depth_previews[role].get_subscription_count():
                self.publish_depth_preview(role,batch[role,"depth"][0])
        self.tf.sendTransform(transforms)
        arrivals = [received for key,(_,received) in batch.items() if key[1] in ("rgb","depth")]
        delay = (max(arrivals)-min(arrivals))*1e-6
        self.report.writerow((stamp,"paired",f"{delay:.3f}",len(batch)))
        self.frames_log.flush()
        if self.evidence:
            # 全街录屏以同一组真实 L/H 与远景帧输出三路原视频和逐帧时标。
            if self.video_clock and ("","overview") not in batch:
                return
            for role in ROLES:
                self.video_frame(role,batch[role,"rgb"][0])
            if self.video_clock:
                self.video_frame("overview",batch["","overview"][0])
                self.video_clock.write(f"{stamp}\n")
            nominal = min(self.samples, default=math.inf)
            if nominal <= stamp <= nominal+600_000_000 and ("","overview") in batch:
                self.samples.remove(nominal)
                self.write_evidence(stamp,batch,nominal)

    def video_frame(self,name,rgb):
        """保留原 RGB 采样分辨率，编码器按传感器频率写帧。"""
        if name not in self.writers:
            path = self.folder/f"{name}_flight.mp4"
            self.writers[name] = cv2.VideoWriter(str(path),cv2.VideoWriter_fourcc(*"mp4v"),
                                                 CAMERAS["update_hz"],(rgb.width,rgb.height))
        pixels = image_array(rgb,np.uint8,3)
        self.writers[name].write(cv2.cvtColor(pixels,cv2.COLOR_RGB2BGR) if rgb.encoding=="rgb8" else pixels)

    def publish_depth_preview(self,role,depth):
        """RViz 显示专用图。无返回涂深灰，0.15–40 m 固定色标；原深度保持浮点。"""
        meters=image_array(depth,np.float32,1)
        valid=np.isfinite(meters)&(meters>=CAMERAS["clip_m"][0])
        normalized=np.where(valid,np.clip(meters/40.,0.,1.),0.)
        colors=cv2.applyColorMap(np.uint8(normalized*255),cv2.COLORMAP_TURBO)
        colors[~valid]=(24,24,24)
        ramp=np.tile(np.arange(256,dtype=np.uint8),(10,1))
        colors[depth.height-33:depth.height-23,20:276]=cv2.applyColorMap(ramp,cv2.COLORMAP_TURBO)
        cv2.rectangle(colors,(20,depth.height-22),(276,depth.height-3),(18,18,18),-1)
        cv2.putText(colors,"0              20                40 m",(22,depth.height-7),
                    cv2.FONT_HERSHEY_SIMPLEX,.40,(234,234,234),1,cv2.LINE_AA)
        shown=Image(header=depth.header,height=depth.height,width=depth.width,encoding="bgr8",
                    step=depth.width*3,data=colors.tobytes())
        self.depth_previews[role].publish(shown)

    def write_evidence(self,stamp,batch,nominal):
        path = self.folder/"views"/f"{nominal/1e9:.2f}"
        path.mkdir(parents=True,exist_ok=True)
        meta = {"stamp_ns":stamp,"nominal_ns":nominal}
        for role in ROLES:
            pose = batch[role,"odom"][0].pose.pose
            rgb = batch[role,"rgb"][0]
            depth = batch[role,"depth"][0]
            info = self.latest[role,"info"]
            assert depth.encoding == "32FC1"
            assert rgb.encoding in {"rgb8","bgr8"}
            assert [rgb.width,rgb.height] == CAMERAS["resolution_px"]
            raw = image_array(rgb,np.uint8,3)
            cv2.imwrite(str(path/f"{role}_rgb.png"), cv2.cvtColor(raw,cv2.COLOR_RGB2BGR)
                        if rgb.encoding=="rgb8" else raw)
            np.save(path/f"{role}_depth.npy",image_array(depth,np.float32,1))
            meta[role] = {"position":[pose.position.x,pose.position.y,pose.position.z],
                          "quaternion":[pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w],
                          "rgb_stamp_ns":timestamp(rgb),"depth_stamp_ns":timestamp(depth),
                          "pose_stamp_ns":timestamp(batch[role,"odom"][0]),"K":list(info.k),"D":list(info.d),
                          "rgb_encoding":rgb.encoding,"depth_encoding":depth.encoding}
        overview = batch["","overview"][0]
        top = image_array(overview,np.uint8,3)
        cv2.imwrite(str(path/"overview.png"),cv2.cvtColor(top,cv2.COLOR_RGB2BGR) if overview.encoding=="rgb8" else top)
        (path/"capture.json").write_text(json.dumps(meta,indent=2)+"\n")


def main():
    zone, folder, evidence = sys.argv[1:4]
    rclpy.init(args=[sys.argv[0],*sys.argv[4:]],signal_handler_options=SignalHandlerOptions.NO)

    def terminate(_signum,_frame):
        # 中断等待并进入 finally，先完整写入视频和原始采集日志。
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM,terminate)
    node=Sync(zone,Path(folder),evidence=="1")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=="__main__":
    main()
