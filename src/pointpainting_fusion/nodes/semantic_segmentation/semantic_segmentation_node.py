#!/usr/bin/env python3
"""
语义分割相机节点 - 在CARLA中生成语义分割相机并实时发布。

发布话题:
  /perception/semantic_segmentation/image  — CityScapes调色板彩色图
  /perception/semantic_segmentation/raw    — 原始标签灰度图 (mono8, CARLA tag 0-23)
  /perception/semantic_segmentation/camera_info — 相机内参

发布TF:
  base_link → semantic_camera/camera_optical_link (静态)

参数:
  host: CARLA主机 (默认 127.0.0.1)
  port: CARLA端口 (默认 2000)
  fps: 发布帧率 (默认 10.0)
  width: 图像宽度 (默认 1920)
  height: 图像高度 (默认 1080)
  fov: 视场角 (默认 90.0)
"""

import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge
import tf2_ros
import numpy as np

try:
    import carla
except ImportError:
    carla = None

# CARLA语义标签 → 车辆/行人相关类别
# 12=pedestrian, 13=rider, 14=car, 15=truck, 16=bus, 18=motorcycle, 19=bicycle
CARLA_TRAFFIC_TAGS = {12: 7, 13: 7, 14: 1, 15: 2, 16: 3, 18: 5, 19: 6}
# 映射到Autoware: 1=car,2=truck,3=bus,5=motorcycle,6=bicycle,7=pedestrian


class SemanticSegmentationNode(Node):
    def __init__(self):
        super().__init__("semantic_segmentation_node")

        if carla is None:
            self.get_logger().error("carla Python API 未安装，请执行: pip3 install carla==0.9.16")
            raise ImportError("carla not installed")

        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 2000)
        self.declare_parameter("fps", 10.0)
        self.declare_parameter("width", 1920)
        self.declare_parameter("height", 1080)
        self.declare_parameter("fov", 90.0)

        host = self.get_parameter("host").value
        port = self.get_parameter("port").value
        fps = self.get_parameter("fps").value
        width = self.get_parameter("width").value
        height = self.get_parameter("height").value
        fov = self.get_parameter("fov").value

        self.width = width
        self.height = height
        self.frame_count = 0
        self.bridge = CvBridge()

        # ---- 发布者 ----
        self.pub_color = self.create_publisher(Image, "/perception/semantic_segmentation/image", 10)
        self.pub_raw = self.create_publisher(Image, "/perception/semantic_segmentation/raw", 10)
        self.pub_camera_info = self.create_publisher(CameraInfo, "/perception/semantic_segmentation/camera_info", 10)

        # ---- 发布静态TF (base_link → semantic_camera/camera_optical_link) ----
        self.tf_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self._publish_static_tf()

        # ---- 发布CameraInfo ----
        self._publish_camera_info(width, height, fov)

        # ---- CARLA连接和相机生成 ----
        self.get_logger().info(f"连接CARLA {host}:{port}...")
        client = carla.Client(host, port)
        client.set_timeout(20.0)
        world = client.get_world()

        # 临时退出同步模式以查找E2E ego车辆
        settings = world.get_settings()
        was_sync = settings.synchronous_mode
        if was_sync:
            settings.synchronous_mode = False
            world.apply_settings(settings)
            self.get_logger().info("已临时退出同步模式以查找ego车辆...")
            time.sleep(0.5)

        self.get_logger().info("等待ego车辆生成...")
        ego_vehicle = None
        for _ in range(120):
            for actor in world.get_actors():
                if "vehicle" in actor.type_id and actor.attributes.get("role_name") == "hero":
                    ego_vehicle = actor
                    break
            if not ego_vehicle:
                for actor in world.get_actors():
                    if "vehicle" in actor.type_id:
                        ego_vehicle = actor
                        break
            if ego_vehicle:
                break
            time.sleep(0.5)

        if not ego_vehicle:
            actors = list(world.get_actors())
            self.get_logger().error(f"未找到车辆。CARLA中共有 {len(actors)} 个actor")
            for a in actors[:20]:
                self.get_logger().error(f"  {a.type_id}")
            raise RuntimeError("No ego vehicle found")

        self.get_logger().info(f"ego车辆: {ego_vehicle.type_id}")

        bp_lib = world.get_blueprint_library()
        seg_bp = bp_lib.find("sensor.camera.semantic_segmentation")
        seg_bp.set_attribute("image_size_x", str(width))
        seg_bp.set_attribute("image_size_y", str(height))
        seg_bp.set_attribute("fov", str(fov))
        seg_bp.set_attribute("sensor_tick", str(1.0 / fps))

        transform = carla.Transform(carla.Location(x=1.5, y=0.0, z=2.4))
        self.camera = world.spawn_actor(seg_bp, transform, attach_to=ego_vehicle)
        self.camera.listen(self._on_image)
        self.get_logger().info(f"语义分割相机已启动 @ {fps}FPS")

        # 恢复E2E同步模式
        if was_sync:
            settings.synchronous_mode = True
            world.apply_settings(settings)
            self.get_logger().info("已恢复CARLA同步模式")

    def _publish_static_tf(self):
        """发布 base_link → semantic_camera/camera_optical_link 静态TF"""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "base_link"
        t.child_frame_id = "semantic_camera/camera_optical_link"
        # 语义相机位于车辆前挡风玻璃: x=1.5, y=0, z=2.4
        t.transform.translation.x = 1.5
        t.transform.translation.y = 0.0
        t.transform.translation.z = 2.4
        # ROS body (x前,y左,z上) → camera optical (z前,x右,y下)
        # roll=-pi/2, pitch=0, yaw=-pi/2
        cy = math.cos(-math.pi / 4)
        sy = math.sin(-math.pi / 4)
        cr = math.cos(-math.pi / 4)
        sr = math.sin(-math.pi / 4)
        t.transform.rotation.x = sr * cy  # ~ -0.5
        t.transform.rotation.y = sr * sy  # ~  0.5
        t.transform.rotation.z = sr * sy  # ~  0.5
        t.transform.rotation.w = cr * cy  # ~  0.5
        # 简化为已知的四元数值:
        t.transform.rotation.x = -0.5
        t.transform.rotation.y = 0.5
        t.transform.rotation.z = 0.5
        t.transform.rotation.w = 0.5
        self.tf_broadcaster.sendTransform(t)
        self.get_logger().info("静态TF已发布: base_link → semantic_camera/camera_optical_link")

    def _publish_camera_info(self, width, height, fov_deg):
        """发布语义相机内参"""
        ci = CameraInfo()
        ci.header.frame_id = "semantic_camera/camera_optical_link"
        ci.height = height
        ci.width = width
        ci.distortion_model = "plumb_bob"
        fx = width / (2.0 * math.tan(math.radians(fov_deg) / 2.0))
        fy = fx
        cx = width / 2.0
        cy = height / 2.0
        ci.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        ci.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        ci.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        self.camera_info = ci
        # 创建定时器持续发布camera_info (latched)
        self.create_timer(1.0, lambda: self.pub_camera_info.publish(ci))

        def publish_once():
            ci.header.stamp = self.get_clock().now().to_msg()
            self.pub_camera_info.publish(ci)
        publish_once()
        self.get_logger().info(f"CameraInfo已发布: {width}x{height}, fx={fx:.1f}")

    def _on_image(self, image):
        self.frame_count += 1
        image.convert(carla.ColorConverter.CityScapesPalette)
        raw = np.frombuffer(image.raw_data, dtype=np.uint8)
        raw = raw.reshape((self.height, self.width, 4))
        bgr = raw[:, :, :3]

        # 使用 CARLA 仿真时间戳 (image.timestamp 为仿真秒数，float)
        carla_ts = image.timestamp
        stamp_sec = int(carla_ts)
        stamp_nanosec = int((carla_ts - stamp_sec) * 1e9)
        now = rclpy.time.Time(seconds=stamp_sec, nanoseconds=stamp_nanosec).to_msg()

        msg_color = self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        msg_color.header.stamp = now
        msg_color.header.frame_id = "semantic_camera/camera_optical_link"
        self.pub_color.publish(msg_color)

        raw_label = raw[:, :, 2].copy()
        msg_raw = self.bridge.cv2_to_imgmsg(raw_label, encoding="mono8")
        msg_raw.header.stamp = now
        msg_raw.header.frame_id = "semantic_camera/camera_optical_link"
        self.pub_raw.publish(msg_raw)

        if self.frame_count % 30 == 0:
            self.get_logger().info(f"已发布 {self.frame_count} 帧")

    def close(self):
        if hasattr(self, "camera"):
            self.camera.destroy()
            self.get_logger().info("语义分割相机已销毁")


def main():
    rclpy.init()
    node = SemanticSegmentationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
