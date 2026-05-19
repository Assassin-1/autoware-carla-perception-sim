#!/usr/bin/env python3
"""
语义一致性检查节点 — 利用painted点云验证检测结果，调整置信度。

订阅:
  /perception/object_recognition/detection/objects   (原始3D检测)
  /perception/pointpainting/painted_pointcloud        (语义增强点云)
  /perception/performance_mode/current                (性能模式)

发布:
  /perception/object_recognition/detection/painted_objects  (置信度调整后的检测)

原理:
  对每个检测框，统计框内LiDAR点的语义类别分布。
  若主导类别与检测类别一致 → 提升置信度
  若主导类别冲突 → 降低置信度
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from autoware_perception_msgs.msg import DetectedObjects, DetectedObject
from std_msgs.msg import String
import numpy as np


# Autoware标签 → CARLA语义标签
AUTOWARE_TO_CARLA = {1: [14, 15, 16], 2: [15], 3: [16], 5: [18], 6: [19], 7: [12, 13]}


class SemanticConsistencyCheckerNode(Node):
    def __init__(self):
        super().__init__("semantic_consistency_checker")

        self.latest_painted_cloud = None  # (points_xyz, semantic_tags, semantic_classes)
        self.latest_cloud_header = None

        # 默认参数
        self.boost = 0.05
        self.penalty = 0.15
        self.min_points = 3
        self.min_ratio = 0.3

        sensor_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE,
            depth=1)
        reliable_qos = rclpy.qos.QoSProfile(depth=10)

        self.create_subscription(DetectedObjects, "/perception/object_recognition/detection/objects",
                                 self._on_detection, reliable_qos)
        self.create_subscription(PointCloud2, "/perception/pointpainting/painted_pointcloud",
                                 self._on_cloud, sensor_qos)
        self.create_subscription(String, "/perception/performance_mode/current",
                                 self._on_mode, reliable_qos)

        self.pub = self.create_publisher(DetectedObjects,
                                          "/perception/object_recognition/detection/painted_objects", 10)
        self.get_logger().info("语义一致性检查节点已就绪")

    def _on_mode(self, msg: String):
        """根据模式调整参数"""
        if msg.data == "accuracy":
            self.boost = 0.03; self.penalty = 0.25; self.min_points = 5; self.min_ratio = 0.5
        elif msg.data == "speed":
            self.boost = 0.08; self.penalty = 0.10; self.min_points = 2; self.min_ratio = 0.2
        else:  # balanced
            self.boost = 0.05; self.penalty = 0.15; self.min_points = 3; self.min_ratio = 0.3
        self.get_logger().info(f"模式={msg.data} boost={self.boost} penalty={self.penalty}")

    def _on_cloud(self, msg: PointCloud2):
        """解析painted点云，提取xyz + semantic_class"""
        if msg.width == 0:
            return
        n = msg.width
        data = msg.data
        points = np.zeros((n, 3), dtype=np.float32)
        classes = np.zeros(n, dtype=np.uint8)
        tags = np.zeros(n, dtype=np.uint8)

        # 解析各字段
        for f in msg.fields:
            offset = f.offset
            if f.name == 'x':
                for i in range(n):
                    points[i, 0] = np.frombuffer(data[i*msg.point_step+offset:i*msg.point_step+offset+4], dtype='<f4')[0]
            elif f.name == 'y':
                for i in range(n):
                    points[i, 1] = np.frombuffer(data[i*msg.point_step+offset:i*msg.point_step+offset+4], dtype='<f4')[0]
            elif f.name == 'z':
                for i in range(n):
                    points[i, 2] = np.frombuffer(data[i*msg.point_step+offset:i*msg.point_step+offset+4], dtype='<f4')[0]
            elif f.name == 'semantic_tag':
                for i in range(n):
                    tags[i] = data[i*msg.point_step+offset]
            elif f.name == 'semantic_class':
                for i in range(n):
                    classes[i] = data[i*msg.point_step+offset]

        self.latest_painted_cloud = (points, tags, classes)
        self.latest_cloud_header = msg.header

    def _on_detection(self, msg: DetectedObjects):
        if self.latest_painted_cloud is None:
            self.pub.publish(msg)  # 透传
            return

        points, tags, classes = self.latest_painted_cloud
        out = DetectedObjects()
        out.header = msg.header

        for obj in msg.objects:
            adjusted = self._adjust_object(obj, points, tags, classes)
            out.objects.append(adjusted)

        self.pub.publish(out)

    def _adjust_object(self, obj, points, tags, classes):
        """对单个检测框做语义一致性检查"""
        # 提取检测类别
        det_label = 0
        if obj.classification:
            best = max(obj.classification, key=lambda c: c.probability)
            det_label = best.label

        # 提取3D框参数
        cx = obj.kinematics.pose_with_covariance.pose.position.x
        cy = obj.kinematics.pose_with_covariance.pose.position.y
        cz = obj.kinematics.pose_with_covariance.pose.position.z
        l = obj.shape.dimensions.x
        w = obj.shape.dimensions.y
        h = obj.shape.dimensions.z
        q = obj.kinematics.pose_with_covariance.pose.orientation
        yaw = np.arctan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

        # 粗略包围盒过滤（AABB，用半边长扩大边界）
        half_l, half_w, half_h = l/2, w/2, h/2
        dx = points[:, 0] - cx
        dy = points[:, 1] - cy
        dz = points[:, 2] - cz

        in_box = (np.abs(dx) < half_l + 0.3) & (np.abs(dy) < half_w + 0.3) & (np.abs(dz) < half_h + 0.3)
        in_box_indices = np.where(in_box)[0]

        if len(in_box_indices) < self.min_points:
            return obj  # 框内点太少，不做修改

        # 统计语义类别
        box_classes = classes[in_box_indices]
        box_tags = tags[in_box_indices]
        # 只统计有语义标签的点 (tag != 0)
        valid_mask = box_tags > 0
        if valid_mask.sum() < self.min_points:
            return obj

        valid_classes = box_classes[valid_mask]
        unique, counts = np.unique(valid_classes, return_counts=True)
        dominant_class = int(unique[np.argmax(counts)])
        dominant_ratio = float(counts.max()) / len(valid_classes)

        # 检查一致性
        expected_tags = AUTOWARE_TO_CARLA.get(det_label, [])
        is_consistent = (dominant_class == det_label) or (dominant_class in [
            c for t in expected_tags for c in [t]  # noqa - 检查dominant tag是否能映射到det_label
        ])

        # 复制对象并调整置信度
        import copy
        adjusted = copy.deepcopy(obj)

        if not adjusted.classification:
            return adjusted

        for cls in adjusted.classification:
            if is_consistent and dominant_ratio >= self.min_ratio:
                cls.probability = min(1.0, cls.probability + self.boost)
            elif not is_consistent and dominant_ratio >= self.min_ratio:
                cls.probability = max(0.0, cls.probability - self.penalty)

        return adjusted


def main():
    rclpy.init()
    node = SemanticConsistencyCheckerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
