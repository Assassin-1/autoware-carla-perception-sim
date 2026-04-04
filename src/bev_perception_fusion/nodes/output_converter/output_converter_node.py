#!/usr/bin/env python3
"""
Output Converter Node - Converts between Autoware standard format and custom BEV format.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from autoware_perception_msgs.msg import DetectedObjects, DetectedObject
from bev_perception_fusion.msg import BevPerceptionOutput, BevObject
from geometry_msgs.msg import PoseWithCovariance, TwistWithCovariance
from std_msgs.msg import Header


class OutputConverterNode(Node):
    """Node for converting between Autoware and custom BEV formats."""

    def __init__(self):
        super().__init__('output_converter')

        # QoS profile
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=10
        )

        # Subscribers
        self.tracking_sub = self.create_subscription(
            DetectedObjects,
            '/perception/object_recognition/tracking/objects',
            self._on_tracking_objects,
            qos_profile
        )

        # Publishers
        self.autoware_pub = self.create_publisher(
            DetectedObjects,
            '/perception/object_recognition/output/autoware_objects',
            qos_profile
        )

        self.bev_pub = self.create_publisher(
            BevPerceptionOutput,
            '/perception/object_recognition/output/bev_objects',
            qos_profile
        )

        # Current performance mode (will be updated by performance_mode_manager)
        self.current_mode = 'balanced'

        self.get_logger().info('Output converter node initialized')

    def _on_tracking_objects(self, msg: DetectedObjects):
        """Callback for tracking objects - convert and publish in both formats."""
        # Publish Autoware format (passthrough)
        self.autoware_pub.publish(msg)

        # Convert to BEV format and publish
        bev_output = self._convert_to_bev_format(msg)
        self.bev_pub.publish(bev_output)

    def _convert_to_bev_format(self, autoware_msg: DetectedObjects) -> BevPerceptionOutput:
        """Convert Autoware DetectedObjects to BevPerceptionOutput."""
        bev_output = BevPerceptionOutput()
        bev_output.header = autoware_msg.header
        bev_output.performance_mode = self.current_mode

        for idx, obj in enumerate(autoware_msg.objects):
            bev_obj = BevObject()

            # ID
            bev_obj.id = idx

            # Classification
            if obj.classification:
                # Use the classification with highest confidence
                best_class = max(obj.classification, key=lambda c: c.probability)
                bev_obj.classification_label = self._classification_to_string(best_class.label)
                bev_obj.confidence = best_class.probability
            else:
                bev_obj.classification_label = 'unknown'
                bev_obj.confidence = 0.0

            # Position
            bev_obj.x = obj.kinematics.pose_with_covariance.pose.position.x
            bev_obj.y = obj.kinematics.pose_with_covariance.pose.position.y
            bev_obj.z = obj.kinematics.pose_with_covariance.pose.position.z

            # Dimensions
            bev_obj.length = obj.shape.dimensions.x
            bev_obj.width = obj.shape.dimensions.y
            bev_obj.height = obj.shape.dimensions.z

            # Orientation (extract yaw from quaternion)
            q = obj.kinematics.pose_with_covariance.pose.orientation
            bev_obj.yaw = self._quaternion_to_yaw(q.x, q.y, q.z, q.w)

            # Velocity
            bev_obj.velocity_x = obj.kinematics.twist_with_covariance.twist.linear.x
            bev_obj.velocity_y = obj.kinematics.twist_with_covariance.twist.linear.y

            bev_output.objects.append(bev_obj)

        return bev_output

    def _classification_to_string(self, label: int) -> str:
        """Convert Autoware classification label to string."""
        # See autoware_perception_msgs/msg/ObjectClassification.msg
        label_map = {
            0: 'unknown',
            1: 'car',
            2: 'truck',
            3: 'bus',
            4: 'trailer',
            5: 'motorcycle',
            6: 'bicycle',
            7: 'pedestrian',
            8: 'animal'
        }
        return label_map.get(label, 'unknown')

    def _quaternion_to_yaw(self, x: float, y: float, z: float, w: float) -> float:
        """Convert quaternion to yaw angle in radians."""
        import math
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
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
