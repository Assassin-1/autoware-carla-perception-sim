#!/usr/bin/env python3
"""
输出格式转换节点 — Autoware DetectedObjects ↔ PointPaintingOutput 双向转换。

订阅:
  /perception/object_recognition/tracking/objects        (Autoware 标准跟踪结果)

发布:
  /perception/object_recognition/output/autoware_objects   (Autoware 透传)
  /perception/object_recognition/output/pointpainting_objects (PointPainting 自定义格式)

PointPainting 自定义格式 (PointPaintingOutput):
  包含每目标的 position (x,y,z), dimensions (l,w,h), yaw, velocity,
  classification_label (string), confidence (float)。

用途：为下游分析/可视化提供 PointPainting 特定格式，
      同时保持 Autoware 标准格式的兼容性。
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from autoware_perception_msgs.msg import DetectedObjects, DetectedObject
from pointpainting_fusion.msg import PointPaintingOutput, PaintedPoint
from geometry_msgs.msg import PoseWithCovariance, TwistWithCovariance
from std_msgs.msg import Header


# ── Autoware 分类标签 → 字符串映射 ───────────────────────────
# 参考: autoware_perception_msgs/msg/ObjectClassification.msg
AUTOWARE_LABEL_TO_STRING = {
    0: 'unknown',
    1: 'car',
    2: 'truck',
    3: 'bus',
    4: 'trailer',
    5: 'motorcycle',
    6: 'bicycle',
    7: 'pedestrian',
    8: 'animal',
}


class OutputConverterNode(Node):
    """
    Autoware ↔ PointPainting 格式转换节点。

    数据流：
      tracking/objects (DetectedObjects)
        ├── _on_tracking_objects()
        │     ├── 透传 → /output/autoware_objects (DetectedObjects)
        │     └── 转换 → /output/pointpainting_objects (PointPaintingOutput)
    """

    def __init__(self):
        super().__init__('output_converter')

        # QoS: RELIABLE + TRANSIENT_LOCAL 保证数据不丢失
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=10
        )

        # ── 订阅：Autoware 跟踪结果 ──
        self.tracking_sub = self.create_subscription(
            DetectedObjects,
            '/perception/object_recognition/tracking/objects',
            self._on_tracking_objects,
            qos_profile
        )

        # ── 发布 ──
        # Autoware 标准格式 (透传, 供其他 Autoware 模块使用)
        self.autoware_pub = self.create_publisher(
            DetectedObjects,
            '/perception/object_recognition/output/autoware_objects',
            qos_profile
        )
        # PointPainting 自定义格式 (含 performance_mode 和 per-object fields)
        self.pp_pub = self.create_publisher(
            PointPaintingOutput,
            '/perception/object_recognition/output/pointpainting_objects',
            qos_profile
        )

        # 当前性能模式 (由 performance_mode_manager 更新)
        self.current_mode = 'balanced'

        self.get_logger().info('Output converter node initialized')

    def _on_tracking_objects(self, msg: DetectedObjects):
        """
        跟踪结果回调：双格式发布。

        1. 透传 Autoware 原始格式 (不修改)
        2. 转换为 PointPaintingOutput 格式，附加 performance_mode 元信息
        """
        # 透传 Autoware 格式 — 保证其他模块不受影响
        self.autoware_pub.publish(msg)

        # 转换为 PointPainting 格式并发布
        pp_output = self._convert_to_pointpainting_format(msg)
        self.pp_pub.publish(pp_output)

    def _convert_to_pointpainting_format(
            self, autoware_msg: DetectedObjects) -> PointPaintingOutput:
        """
        DetectedObjects → PointPaintingOutput 转换。

        对每个检测目标：
          - classification: 取最高置信度类别 → 字符串标签 + confidence
          - kinematics: position(x,y,z) + orientation → yaw
          - dimensions: length × width × height
          - velocity: vx, vy (不含vz)
        """
        pp_output = PointPaintingOutput()
        pp_output.header = autoware_msg.header
        pp_output.performance_mode = self.current_mode

        for idx, obj in enumerate(autoware_msg.objects):
            painted_point = PaintedPoint()

            # ── ID ──
            painted_point.id = idx

            # ── 分类 (取最高置信度的类别) ──
            if obj.classification:
                best_class = max(obj.classification,
                                 key=lambda c: c.probability)
                painted_point.classification_label = (
                    AUTOWARE_LABEL_TO_STRING.get(best_class.label, 'unknown'))
                painted_point.confidence = best_class.probability
            else:
                painted_point.classification_label = 'unknown'
                painted_point.confidence = 0.0

            # ── 位置 ──
            pose = obj.kinematics.pose_with_covariance.pose
            painted_point.x = pose.position.x
            painted_point.y = pose.position.y
            painted_point.z = pose.position.z

            # ── 尺寸 ──
            painted_point.length = obj.shape.dimensions.x
            painted_point.width = obj.shape.dimensions.y
            painted_point.height = obj.shape.dimensions.z

            # ── 朝向 (四元数 → yaw 角) ──
            q = pose.orientation
            painted_point.yaw = self._quaternion_to_yaw(q.x, q.y, q.z, q.w)

            # ── 速度 (仅平面速度) ──
            twist = obj.kinematics.twist_with_covariance.twist
            painted_point.velocity_x = twist.linear.x
            painted_point.velocity_y = twist.linear.y

            pp_output.objects.append(painted_point)

        return pp_output

    def _quaternion_to_yaw(self, x, y, z, w):
        """
        四元数 → yaw 角 (rad)。

        公式: yaw = atan2(2(wz + xy), 1 - 2(y² + z²))
        结果范围: [-π, π]
        """
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)
    node = OutputConverterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
