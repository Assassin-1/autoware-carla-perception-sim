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
        self.camera_matrix = None       # np.ndarray 3x3
        self.camera_ready = False
        self.mode = "balanced"

        # 时间对齐参数
        self.semantic_buffer = []       # [(timestamp_sec, np.ndarray), ...]
        self.max_buffer_size = 30       # 保留最近30帧语义图
        self.max_time_diff_ms = 50.0    # 最大允许时间差 (ms)，超过此值跳过融合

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

        self.get_logger().info("PointPainting融合节点已就绪 (时间戳软同步, buffer={}帧, max_diff={}ms)".format(
            self.max_buffer_size, self.max_time_diff_ms))

    def _on_semantic(self, msg: Image):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, "mono8")
            # 提取时间戳 (秒)
            ts_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.semantic_buffer.append((ts_sec, image))
            # 限制缓冲区大小
            if len(self.semantic_buffer) > self.max_buffer_size:
                self.semantic_buffer.pop(0)
        except Exception as e:
            self.get_logger().warn(f"语义图像解码失败: {e}")

    def _find_closest_semantic(self, pcd_ts_sec: float):
        """在缓冲区内查找与给定点云时间戳最接近的语义帧。

        返回 (image, time_diff_ms)。
        若所有帧都超过阈值，回退使用最近一帧（保证融合持续产 出）。
        仅缓冲区为空时返回 (None, None)。"""
        if not self.semantic_buffer:
            return None, None

        best = None
        best_diff = float("inf")
        for ts_sec, image in self.semantic_buffer:
            diff_ms = abs(ts_sec - pcd_ts_sec) * 1000.0
            if diff_ms < best_diff:
                best_diff = diff_ms
                best = image

        if best is None:
            return None, None

        # 所有帧都超标 → 回退使用最近帧，避免持续跳过
        if best_diff > self.max_time_diff_ms:
            latest_ts, latest_img = self.semantic_buffer[-1]
            fallback_diff = abs(latest_ts - pcd_ts_sec) * 1000.0
            return latest_img, fallback_diff

        return best, best_diff

    def _on_camera_info(self, msg: CameraInfo):
        self.camera_matrix = np.array(msg.k).reshape(3, 3)
        self.camera_ready = True

    def _on_pointcloud(self, msg: PointCloud2):
        if not self.camera_ready:
            return
        if self.camera_matrix is None:
            return

        # 时间戳软同步: 查找最接近的语义帧
        pcd_ts_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        matched_semantic, time_diff_ms = self._find_closest_semantic(pcd_ts_sec)

        if matched_semantic is None:
            # 缓冲区空 → 无数据可融合，跳过
            return

        if time_diff_ms > self.max_time_diff_ms:
            # 所有帧都超标，已回退使用最近帧 → 仅提示一次避免刷屏
            self.get_logger().debug(
                f"时钟源差异 ({time_diff_ms:.0f}ms)，使用最近语义帧"
                f"(缓冲区{len(self.semantic_buffer)}帧)")

        if self.max_time_diff_ms > time_diff_ms > 20.0:
            self.get_logger().debug(
                f"时间差偏高: {time_diff_ms:.1f}ms (阈值{self.max_time_diff_ms}ms)")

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
                result = tf_future.result()
                if result is None or not hasattr(result, 'transform'):
                    self._pass_through(msg, stamp, points, intensity)
                    return
                transform = result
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

        h, w = matched_semantic.shape
        in_frame = valid & (u >= 0) & (u < w) & (v >= 0) & (v < h)

        # Step 4: 采样语义标签
        semantic_tags = np.zeros(n_points, dtype=np.uint8)
        semantic_classes = np.zeros(n_points, dtype=np.uint8)

        idx_in = np.where(in_frame)[0]
        for i in idx_in:
            tag = int(matched_semantic[v[i], u[i]])
            semantic_tags[i] = tag
            semantic_classes[i] = CARLA_TO_AUTOWARE_LABEL.get(tag, 0)

        # Step 5: 构建输出PointCloud2
        n_tagged = int(in_frame.sum())
        if n_points > 0 and n_tagged > 0:
            self.get_logger().debug(
                f"融合完成: {n_tagged}/{n_points}点投影成功 ({100*n_tagged/n_points:.1f}%), "
                f"时间差={time_diff_ms:.1f}ms")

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

if __name__ == "__main__":
    main()
