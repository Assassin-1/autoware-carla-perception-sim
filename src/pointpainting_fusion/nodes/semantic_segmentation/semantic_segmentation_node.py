#!/usr/bin/env python3
"""
语义分割+RGB相机节点 - 在CARLA中生成6路语义+6路RGB相机并实时发布。

发布话题（6路）:
  语义: /perception/semantic_segmentation/{DIR}/image (彩色) + /raw (标签)
  RGB:  /sensing/camera/CAM_{DIR}/image_raw (bgr8) + camera_info
  前向兼容: /perception/semantic_segmentation/image + /raw (FRONT同步)

发布TF:
  base_link → semantic_camera_{DIR}/camera_optical_link (6路静态TF)

相机位置: 与CARLA原生RGB相机完全一致 (基于sensor_kit_calibration.yaml)
参数:
  host: CARLA主机 (默认 127.0.0.1)
  port: CARLA端口 (默认 2000)
  fps: 发布帧率 (默认 10.0)
"""

import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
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

# 坐标变换: x_carla = x_base - wheelbase/2 (=1.425m)
WHEELBASE_HALF = 1.425

# 6相机外参 (base_link坐标, 来源: sensor_kit_calibration.yaml)
CAMERA_CONFIGS = {
    "FRONT":       {"x": 2.225, "y":  0.000, "z": 1.600, "yaw":    0.0, "fov": 70.0},
    "FRONT_LEFT":  {"x": 1.695, "y": -0.550, "z": 1.600, "yaw":  -55.0, "fov": 70.0},
    "FRONT_RIGHT": {"x": 1.695, "y":  0.550, "z": 1.600, "yaw":   55.0, "fov": 70.0},
    "BACK":        {"x":-0.575, "y":  0.000, "z": 1.600, "yaw":  180.0, "fov":110.0},
    "BACK_LEFT":   {"x": 1.105, "y": -0.550, "z": 1.600, "yaw": -110.0, "fov": 70.0},
    "BACK_RIGHT":  {"x": 1.105, "y":  0.550, "z": 1.600, "yaw":  110.0, "fov": 70.0},
}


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

        # ---- 发布者（6路语义 + 6路RGB + 3路雷达 + 1路LiDAR）----
        self.pub_color = {}    # 语义方向 → publisher
        self.pub_raw = {}      # 语义标签方向 → publisher
        self.pub_rgb = {}      # RGB方向 → publisher
        self.pub_rgb_info = {} # RGB camera_info → publisher
        self.pub_radar = {}    # 雷达名称 → publisher
        for direction in CAMERA_CONFIGS:
            self.pub_color[direction] = self.create_publisher(
                Image, f"/perception/semantic_segmentation/{direction}/image", 10)
            self.pub_raw[direction] = self.create_publisher(
                Image, f"/perception/semantic_segmentation/{direction}/raw", 10)
            self.pub_rgb[direction] = self.create_publisher(
                Image, f"/sensing/camera/CAM_{direction}/image_raw", 10)
            self.pub_rgb_info[direction] = self.create_publisher(
                CameraInfo, f"/sensing/camera/CAM_{direction}/camera_info", 10)
        # 3路毫米波雷达
        radar_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE, depth=1)
        for rname in ("front", "front_left", "front_right"):
            self.pub_radar[rname] = self.create_publisher(
                PointCloud2, f"/sensing/radar/{rname}/raw", radar_qos)
        # 前向兼容: FRONT 同步到无方向前缀的话题
        self.pub_color_flat = self.create_publisher(Image, "/perception/semantic_segmentation/image", 10)
        self.pub_raw_flat = self.create_publisher(Image, "/perception/semantic_segmentation/raw", 10)
        self.pub_camera_info = self.create_publisher(CameraInfo, "/perception/semantic_segmentation/camera_info", 10)

        # ---- 发布6路静态TF ----
        self.tf_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        for direction in CAMERA_CONFIGS:
            self._publish_static_tf(direction)

        # ---- 发布FRONT CameraInfo ----
        self._publish_camera_info(width, height, CAMERA_CONFIGS["FRONT"]["fov"])

        # ---- CARLA连接和相机生成 ----
        self.get_logger().info(f"连接CARLA {host}:{port}...")
        client = carla.Client(host, port)
        client.set_timeout(10.0)

        # ★ 先退出同步模式再 get_world（避免 E2E 同步模式导致超时）★
        was_sync = False
        try:
            world = client.get_world()
            settings = world.get_settings()
            was_sync = settings.synchronous_mode
            if was_sync:
                settings.synchronous_mode = False
                world.apply_settings(settings)
                self.get_logger().info("已临时退出同步模式")
                time.sleep(0.5)
        except RuntimeError:
            self.get_logger().warn("CARLA连接超时，重试中...")
            time.sleep(5)
            world = client.get_world()

        self.get_logger().info("等待ego车辆生成...")
        self.ego_vehicle = None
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
            # 回退：自动生成一辆测试车，避免因 CARLA 无 ego 车辆而崩溃
            self.get_logger().warn("未找到 ego 车辆，自动生成测试车辆...")
            import random
            bp_lib_fallback = world.get_blueprint_library()
            spawn_pts = world.get_map().get_spawn_points()
            if not spawn_pts:
                raise RuntimeError("无可用出生点且未找到 ego 车辆")
            bp = bp_lib_fallback.find("vehicle.tesla.model3")
            bp.set_attribute("role_name", "hero")
            random.shuffle(spawn_pts)
            for sp in spawn_pts:
                try:
                    ego_vehicle = world.spawn_actor(bp, sp)
                    break
                except RuntimeError:
                    continue
            if not ego_vehicle:
                actors = list(world.get_actors())
                self.get_logger().error(f"未找到车辆且无法生成。CARLA中共有 {len(actors)} 个actor")
                raise RuntimeError("No ego vehicle found and spawn failed")
            self.get_logger().info(f"已生成测试车辆: {ego_vehicle.type_id}")
            self._own_vehicle = True
        else:
            self._own_vehicle = False

        self.ego_vehicle = ego_vehicle
        self.get_logger().info(f"ego车辆: {ego_vehicle.type_id}")

        bp_lib = world.get_blueprint_library()
        # 生成6路语义+RGB相机（同位置同FOV）
        self.cameras = []
        for direction, cfg in CAMERA_CONFIGS.items():
            x_car = cfg["x"] - WHEELBASE_HALF
            y_car = cfg["y"]
            z_car = cfg["z"]
            yaw_deg = cfg["yaw"]
            fov_dir = cfg["fov"]
            cam_tf = carla.Transform(
                carla.Location(x=x_car, y=y_car, z=z_car),
                carla.Rotation(pitch=0.0, yaw=yaw_deg, roll=0.0))

            # 语义分割相机
            seg_bp = bp_lib.find("sensor.camera.semantic_segmentation")
            seg_bp.set_attribute("image_size_x", str(width))
            seg_bp.set_attribute("image_size_y", str(height))
            seg_bp.set_attribute("fov", str(fov_dir))
            seg_bp.set_attribute("sensor_tick", str(1.0 / fps))
            seg_cam = world.spawn_actor(seg_bp, cam_tf, attach_to=ego_vehicle)
            def make_sem_cb(cam, d):
                def cb(img): self._on_sem_image(img, d)
                return cb
            seg_cam.listen(make_sem_cb(seg_cam, direction))
            self.cameras.append(seg_cam)

            # RGB相机（同位置、同FOV）
            rgb_bp = bp_lib.find("sensor.camera.rgb")
            rgb_bp.set_attribute("image_size_x", str(width))
            rgb_bp.set_attribute("image_size_y", str(height))
            rgb_bp.set_attribute("fov", str(fov_dir))
            rgb_bp.set_attribute("sensor_tick", str(1.0 / fps))
            rgb_cam = world.spawn_actor(rgb_bp, cam_tf, attach_to=ego_vehicle)
            def make_rgb_cb(cam, d):
                def cb(img): self._on_rgb_image(img, d)
                return cb
            rgb_cam.listen(make_rgb_cb(rgb_cam, direction))
            self.cameras.append(rgb_cam)

            self.get_logger().info(
                f"  {direction}: ({x_car:.2f},{y_car:.2f},{z_car:.2f}) yaw={yaw_deg}°")

        self.get_logger().info(f"6路语义+6路RGB相机已启动 @ {fps}FPS")

        # ── 生成3路毫米波雷达 ──
        radar_configs = {
            "front":       carla.Transform(carla.Location(x=3.5, y=0.0, z=0.5)),
            "front_left":  carla.Transform(carla.Location(x=2.5, y=-0.8, z=0.5),
                                           carla.Rotation(yaw=-20.0)),
            "front_right": carla.Transform(carla.Location(x=2.5, y=0.8, z=0.5),
                                           carla.Rotation(yaw=20.0)),
        }
        for rname, rtf in radar_configs.items():
            radar_bp = bp_lib.find("sensor.other.radar")
            radar_bp.set_attribute("horizontal_fov", "30.0")
            radar_bp.set_attribute("vertical_fov", "10.0")
            radar_bp.set_attribute("range", "100.0")
            radar_bp.set_attribute("points_per_second", "1500")
            radar_bp.set_attribute("sensor_tick", str(1.0 / fps))
            radar = world.spawn_actor(radar_bp, rtf, attach_to=ego_vehicle)
            def make_radar_cb(cam, name):
                def cb(data): self._on_radar(data, name)
                return cb
            radar.listen(make_radar_cb(radar, rname))
            self.cameras.append(radar)
            self.get_logger().info(f"  雷达 {rname}: 已启动")
        self.get_logger().info(f"3路毫米波雷达已启动")

        # ── 生成1路LiDAR ──
        lidar_bp = bp_lib.find("sensor.lidar.ray_cast")
        lidar_bp.set_attribute("range", "100.0")
        lidar_bp.set_attribute("rotation_frequency", "10.0")
        lidar_bp.set_attribute("channels", "64")
        lidar_bp.set_attribute("points_per_second", "2200000")
        lidar_bp.set_attribute("upper_fov", "10.0")
        lidar_bp.set_attribute("lower_fov", "-25.0")
        lidar_bp.set_attribute("sensor_tick", str(1.0 / fps))
        lidar_tf = carla.Transform(carla.Location(x=1.0, y=0.0, z=2.0))
        self.lidar = world.spawn_actor(lidar_bp, lidar_tf, attach_to=ego_vehicle)
        # RELIABLE QoS 用于大消息 (4MB+)，避免 BEST_EFFORT 在 CycloneDDS 下丢消息
        lidar_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE, depth=1)
        self.lidar_pub = self.create_publisher(PointCloud2, "/sensing/lidar/top/pointcloud_before_sync", lidar_qos)
        # 使用闭包注册回调（与相机/雷达一致的闭包模式，避免bound method引用问题）
        def lidar_closure(data):
            self._on_lidar(data)
        self.lidar.listen(lidar_closure)
        self.get_logger().info("LiDAR已启动")

        # 保持异步模式 — 无 E2E 时无需同步 tick，传感器按 sensor_tick 自由运行
        if was_sync:
            self.get_logger().info("保持CARLA异步模式（传感器自由运行，无需外部tick）")

    def _publish_static_tf(self, direction="FRONT"):
        """发布 base_link → semantic_camera_{DIR}/camera_optical_link 静态TF"""
        cfg = CAMERA_CONFIGS.get(direction, CAMERA_CONFIGS["FRONT"])
        x_car = cfg["x"] - WHEELBASE_HALF
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "base_link"
        t.child_frame_id = f"semantic_camera_{direction}/camera_optical_link"
        t.transform.translation.x = x_car
        t.transform.translation.y = cfg["y"]
        t.transform.translation.z = cfg["z"]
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

    def _on_lidar(self, data):
        """LiDAR回调（CARLA线程）：直接发布PointCloud2"""
        # 无条件stderr日志，确保回调被追踪
        import sys
        if not hasattr(self, '_lidar_cb_count'):
            self._lidar_cb_count = 0
            print(f"[LIDAR_CB] First callback: {len(data.raw_data)} bytes", file=sys.stderr, flush=True)
        self._lidar_cb_count += 1
        if self._lidar_cb_count <= 3:
            print(f"[LIDAR_CB] Frame {self._lidar_cb_count}: {len(data.raw_data)} bytes", file=sys.stderr, flush=True)

        points = np.frombuffer(data.raw_data, dtype=np.float32).reshape(-1, 4).copy()
        n = len(points)
        carla_ts = data.timestamp
        msg = PointCloud2()
        msg.header.stamp = rclpy.time.Time(
            seconds=int(carla_ts),
            nanoseconds=int((carla_ts - int(carla_ts)) * 1e9)).to_msg()
        msg.header.frame_id = "velodyne_top"
        msg.height = 1; msg.width = n
        msg.fields = [PointField(name=f, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                      for i, f in enumerate(["x", "y", "z", "intensity"])]
        msg.point_step = 16; msg.row_step = n * 16
        msg.is_dense = True; msg.is_bigendian = False
        msg.data = points.tobytes()
        self.lidar_pub.publish(msg)
        if self._lidar_cb_count % 50 == 0:
            self.get_logger().info(f"LiDAR直接发布 #{self._lidar_cb_count}: {n}点 {len(msg.data)}bytes")

    def _on_radar(self, data, name):
        """毫米波雷达回调（CARLA线程）：直接发布PointCloud2"""
        import struct
        points = np.frombuffer(data.raw_data, dtype=np.float32).reshape(-1, 4)
        n = len(points)
        buf = bytearray(n * 16)
        for i in range(n):
            vel, az, alt, depth = float(points[i, 0]), float(points[i, 1]), float(points[i, 2]), float(points[i, 3])
            x = depth * np.cos(alt) * np.cos(az)
            y = depth * np.cos(alt) * np.sin(az)
            z = depth * np.sin(alt)
            struct.pack_into("<ffff", buf, i * 16, x, y, z, vel)
        msg = PointCloud2()
        carla_ts = data.timestamp
        msg.header.stamp = rclpy.time.Time(
            seconds=int(carla_ts),
            nanoseconds=int((carla_ts - int(carla_ts)) * 1e9)).to_msg()
        msg.header.frame_id = "base_link"
        msg.height = 1; msg.width = n; msg.point_step = 16; msg.row_step = n * 16
        msg.is_dense = True; msg.is_bigendian = False
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="velocity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.data = bytes(buf)
        self.pub_radar[name].publish(msg)

    def _on_rgb_image(self, image, direction="FRONT"):
        """RGB相机回调——直接发布bgr8图像+camera_info"""
        raw = np.frombuffer(image.raw_data, dtype=np.uint8)
        raw = raw.reshape((self.height, self.width, 4))
        bgr = raw[:, :, :3]  # BGRA→BGR
        carla_ts = image.timestamp
        stamp_sec = int(carla_ts)
        stamp_nanosec = int((carla_ts - stamp_sec) * 1e9)
        now = rclpy.time.Time(seconds=stamp_sec, nanoseconds=stamp_nanosec).to_msg()
        frame_id = f"semantic_camera_{direction}/camera_optical_link"

        msg = self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        msg.header.stamp = now
        msg.header.frame_id = frame_id
        self.pub_rgb[direction].publish(msg)

        # 发布camera_info
        ci = CameraInfo()
        ci.header.stamp = now
        ci.header.frame_id = frame_id
        ci.height = self.height
        ci.width = self.width
        ci.distortion_model = "plumb_bob"
        fx = self.width / (2.0 * math.tan(math.radians(CAMERA_CONFIGS[direction]["fov"]) / 2.0))
        ci.k = [fx, 0.0, self.width/2.0, 0.0, fx, self.height/2.0, 0.0, 0.0, 1.0]
        ci.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        self.pub_rgb_info[direction].publish(ci)

    def _on_sem_image(self, image, direction="FRONT"):
        """语义分割相机回调"""
        self.frame_count += 1

        # ★ 先提取原始标签（RED通道），再转换调色板 ★
        # CARLA 语义分割 raw_data 为 BGRA 格式，R 通道 = 语义标签 (0-23)
        raw_bgra = np.frombuffer(image.raw_data, dtype=np.uint8)
        raw_bgra = raw_bgra.reshape((self.height, self.width, 4))
        raw_label = raw_bgra[:, :, 2].copy()  # R 通道 = CARLA tag

        # 转换为 CityScapes 调色板彩色图用于可视化
        image.convert(carla.ColorConverter.CityScapesPalette)
        raw_color = np.frombuffer(image.raw_data, dtype=np.uint8)
        raw_color = raw_color.reshape((self.height, self.width, 4))
        bgr = raw_color[:, :, :3]

        # 使用 CARLA 仿真时间戳 (image.timestamp 为仿真秒数，float)
        carla_ts = image.timestamp
        stamp_sec = int(carla_ts)
        stamp_nanosec = int((carla_ts - stamp_sec) * 1e9)
        now = rclpy.time.Time(seconds=stamp_sec, nanoseconds=stamp_nanosec).to_msg()

        frame_id = f"semantic_camera_{direction}/camera_optical_link"

        msg_color = self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        msg_color.header.stamp = now
        msg_color.header.frame_id = frame_id
        self.pub_color[direction].publish(msg_color)

        msg_raw = self.bridge.cv2_to_imgmsg(raw_label, encoding="mono8")
        msg_raw.header.stamp = now
        msg_raw.header.frame_id = frame_id
        self.pub_raw[direction].publish(msg_raw)

        # 前向兼容：FRONT 同步到无方向前缀的旧话题
        if direction == "FRONT":
            self.pub_color_flat.publish(msg_color)
            self.pub_raw_flat.publish(msg_raw)

        if self.frame_count % 30 == 0:
            self.get_logger().info(f"已发布 {self.frame_count} 帧 (6路)")

    def close(self):
        if hasattr(self, "cameras"):
            for cam in self.cameras:
                if cam.is_alive:
                    cam.destroy()
        if hasattr(self, "lidar") and self.lidar.is_alive:
            self.lidar.destroy()
            self.get_logger().info("LiDAR已销毁")
        if hasattr(self, "_own_vehicle") and self._own_vehicle:
            if hasattr(self, "ego_vehicle") and self.ego_vehicle.is_alive:
                self.ego_vehicle.destroy()
                self.get_logger().info("自建测试车辆已销毁")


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


if __name__ == "__main__":
    main()
