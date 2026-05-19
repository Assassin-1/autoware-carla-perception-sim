#!/usr/bin/env python3
"""
PointPainting核心融合节点 — 将LiDAR点云投影到语义分割图像上，为每个点附加语义标签。

订阅:
  /sensing/lidar/concatenated/pointcloud    (LiDAR点云)
  /perception/semantic_segmentation/raw      (语义标签图, mono8)
  /perception/semantic_segmentation/camera_info (相机内参)
  /perception/performance_mode/current       (性能模式)

发布:
  /perception/pointpainting/painted_pointcloud  (语义增强点云, 含semantic_tag字段)

TF变换:
  velodyne_top → semantic_camera/camera_optical_link

CARLA语义标签映射:
  12=pedestrian, 13=rider, 14=car, 15=truck, 16=bus, 18=motorcycle, 19=bicycle
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, Image, CameraInfo, PointField
from std_msgs.msg import String
from cv_bridge import CvBridge
import tf2_ros
import numpy as np
import struct


CARLA_TO_AUTOWARE_LABEL = {
    12: 7,   # pedestrian
    13: 7,   # rider → pedestrian
    14: 1,   # car
    15: 2,   # truck
    16: 3,   # bus
    18: 5,   # motorcycle
    19: 6,   # bicycle
}

POINT_STEP = 28  # x(4)+y(4)+z(4)+intensity(4)+semantic_tag(4)+semantic_class(4)+padding(4)


class PointPaintingFusionNode(Node):
    def __init__(self):
        super().__init__("point_painting_fusion_node")

        self.bridge = CvBridge()
        self.latest_semantic = None     # np.ndarray [H, W], uint8
        self.camera_matrix = None       # np.ndarray 3x3
        self.semantic_ready = False
        self.camera_ready = False
        self.mode = "balanced"

        # QoS
        sensor_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE,
            depth=1)
        reliable_qos = rclpy.qos.QoSProfile(depth=10)

        # 订阅
        self.create_subscription(PointCloud2, "/sensing/lidar/concatenated/pointcloud",
                                 self._on_pointcloud, sensor_qos)
        self.create_subscription(Image, "/perception/semantic_segmentation/raw",
                                 self._on_semantic, reliable_qos)
        self.create_subscription(CameraInfo, "/perception/semantic_segmentation/camera_info",
                                 self._on_camera_info, reliable_qos)
        self.create_subscription(String, "/perception/performance_mode/current",
                                 lambda m: setattr(self, "mode", m.data), reliable_qos)

        # 发布: painted pointcloud (自定义字段: x,y,z,intensity,semantic_tag,semantic_class)
        self.pub = self.create_publisher(PointCloud2, "/perception/pointpainting/painted_pointcloud", 10)

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.get_logger().info("PointPainting融合节点已就绪")

    def _on_semantic(self, msg: Image):
        try:
            self.latest_semantic = self.bridge.imgmsg_to_cv2(msg, "mono8")
            self.semantic_ready = True
        except Exception as e:
            self.get_logger().warn(f"语义图像解码失败: {e}")

    def _on_camera_info(self, msg: CameraInfo):
        self.camera_matrix = np.array(msg.k).reshape(3, 3)
        self.camera_ready = True

    def _on_pointcloud(self, msg: PointCloud2):
        if not self.semantic_ready or not self.camera_ready:
            return
        if self.latest_semantic is None or self.camera_matrix is None:
            return

        stamp = self.get_clock().now().to_msg()

        # Step 1: 解析LiDAR点 → numpy (x, y, z, intensity)
        # 手动解析PointCloud2，避免依赖sensor_msgs_py
        field_names = [f.name for f in msg.fields]
        has_x = 'x' in field_names
        has_intensity = 'intensity' in field_names
        if not has_x or msg.width == 0:
            return
        n_points = msg.width * (msg.height or 1)

        dtype_list = []
        if has_x:
            dtype_list.append(('x', '<f4', msg.fields[field_names.index('x')].offset))
        else:
            return
        # 回退: 按偏移读取
        data = np.frombuffer(msg.data, dtype=np.uint8).reshape(n_points, msg.point_step)
        points = np.zeros((n_points, 3), dtype=np.float32)
        intensity = np.zeros(n_points, dtype=np.float32)

        for i, f in enumerate(msg.fields):
            dt = np.dtype('<f4') if f.datatype == PointField.FLOAT32 else np.dtype('<u1')
            vals = np.frombuffer(np.array(data[:, f.offset:f.offset + 4 if dt == np.dtype('<f4') else 1], dtype=np.uint8).tobytes() if dt == np.dtype('<f4') else data[:, f.offset].copy(), dtype=dt)
            if f.name == 'x':
                points[:, 0] = vals.astype(np.float32).flatten()[:n_points]
            elif f.name == 'y':
                points[:, 1] = vals.astype(np.float32).flatten()[:n_points]
            elif f.name == 'z':
                points[:, 2] = vals.astype(np.float32).flatten()[:n_points]
            elif f.name == 'intensity':
                intensity = vals.astype(np.float32).flatten()[:n_points]

        # Step 2: TF变换 velodyne_top → semantic_camera/camera_optical_link
        try:
            tf_future = self.tf_buffer.wait_for_transform_async(
                "semantic_camera/camera_optical_link",
                msg.header.frame_id if msg.header.frame_id else "velodyne_top",
                rclpy.time.Time())
            rclpy.spin_until_future_complete(self, tf_future, timeout_sec=0.5)
            if tf_future.done():
                transform = tf_future.result()
            else:
                self._pass_through(msg, stamp, points, intensity)
                return
        except Exception as e:
            self._pass_through(msg, stamp, points, intensity)
            return

        # 将变换应用到所有点
        t = transform.transform.translation
        r = transform.transform.rotation
        tx, ty, tz = t.x, t.y, t.z  # noqa: F841
        qx, qy, qz, qw = r.x, r.y, r.z, r.w

        # 四元数 → 旋转矩阵
        R = np.array([
            [1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw),   2*(qx*qz+qy*qw)],
            [2*(qx*qy+qz*qw),   1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)],
            [2*(qx*qz-qy*qw),   2*(qy*qz+qx*qw),   1-2*(qx*qx+qy*qy)]
        ], dtype=np.float64)

        pts_h = points.copy()
        pts_cam = (R @ pts_h.T).T + np.array([t.x, t.y, t.z])

        # Step 3: 投影到图像平面
        # camera optical: z前, x右, y下
        z = pts_cam[:, 2]
        valid = z > 0.5  # 前方0.5m以上
        x_cam = pts_cam[:, 0]
        y_cam = pts_cam[:, 1]

        u = (self.camera_matrix[0, 0] * x_cam / z + self.camera_matrix[0, 2]).astype(np.int32)
        v = (self.camera_matrix[1, 1] * y_cam / z + self.camera_matrix[1, 2]).astype(np.int32)

        h, w = self.latest_semantic.shape
        in_frame = valid & (u >= 0) & (u < w) & (v >= 0) & (v < h)

        # Step 4: 采样语义标签
        semantic_tags = np.zeros(n_points, dtype=np.uint8)
        semantic_classes = np.zeros(n_points, dtype=np.uint8)

        idx_in = np.where(in_frame)[0]
        for i in idx_in:
            tag = int(self.latest_semantic[v[i], u[i]])
            semantic_tags[i] = tag
            semantic_classes[i] = CARLA_TO_AUTOWARE_LABEL.get(tag, 0)

        # Step 5: 构建输出PointCloud2
        n_tagged = int(in_frame.sum())
        if n_points > 0 and n_tagged > 0:
            self.get_logger().debug(
                f"融合完成: {n_tagged}/{n_points}点投影成功 ({100*n_tagged/n_points:.1f}%)")

        self._publish_painted(msg, stamp, points, intensity, semantic_tags, semantic_classes)

    def _publish_painted(self, orig_msg, stamp, points, intensity, semantic_tags, semantic_classes):
        """构建含语义字段的PointCloud2并发布"""
        n = len(points)
        buf = bytearray(n * POINT_STEP)
        for i in range(n):
            offset = i * POINT_STEP
            struct.pack_into('<ffffBBxx', buf, offset,
                             float(points[i, 0]), float(points[i, 1]), float(points[i, 2]),
                             float(intensity[i]),
                             int(semantic_tags[i]), int(semantic_classes[i]))

        out = PointCloud2()
        out.header.stamp = stamp
        out.header.frame_id = orig_msg.header.frame_id
        out.height = 1
        out.width = n
        out.point_step = POINT_STEP
        out.row_step = n * POINT_STEP
        out.is_dense = False
        out.is_bigendian = False

        out.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="semantic_tag", offset=16, datatype=PointField.UINT8, count=1),
            PointField(name="semantic_class", offset=17, datatype=PointField.UINT8, count=1),
        ]
        out.data = bytes(buf)
        self.pub.publish(out)

    def _pass_through(self, orig_msg, stamp, points, intensity):
        """TF不可用时透传原始点云（带零语义字段）"""
        semantic_tags = np.zeros(len(points), dtype=np.uint8)
        semantic_classes = np.zeros(len(points), dtype=np.uint8)
        self._publish_painted(orig_msg, stamp, points, intensity, semantic_tags, semantic_classes)


def main():
    rclpy.init()
    node = PointPaintingFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
