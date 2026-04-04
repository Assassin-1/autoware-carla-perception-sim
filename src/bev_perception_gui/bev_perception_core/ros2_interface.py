"""
ROS 2 Interface - Shared ROS 2 communication layer for GUI.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from typing import Callable, Optional, Dict, Any

from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2, Image
from autoware_perception_msgs.msg import DetectedObjects
from bev_perception_fusion.msg import BevPerceptionOutput, BevObject


class BevPerceptionRosInterface:
    """
    ROS 2 communication interface for BEV perception GUI.
    Can be used by both PyQt app and RViz2 plugin.
    """

    def __init__(self, node_name: str = "bev_perception_gui"):
        self.node = Node(node_name)
        self._setup_subscribers()
        self._setup_publishers()

        # Callback storage
        self._callbacks: Dict[str, list] = {}

        # Latest data cache
        self._latest_data: Dict[str, Any] = {}

    def _setup_subscribers(self):
        """Setup ROS 2 subscribers."""
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=10
        )

        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )

        # BEV objects
        self.node.create_subscription(
            BevPerceptionOutput,
            '/perception/object_recognition/output/bev_objects',
            self._on_bev_objects,
            qos_reliable
        )

        # Autoware objects
        self.node.create_subscription(
            DetectedObjects,
            '/perception/object_recognition/output/autoware_objects',
            self._on_autoware_objects,
            qos_reliable
        )

        # LiDAR point cloud
        self.node.create_subscription(
            PointCloud2,
            '/sensing/lidar/top/pointcloud_before_sync',
            self._on_lidar,
            qos_sensor
        )

        # Camera images (will be added dynamically)
        self._camera_subs = {}

    def _setup_publishers(self):
        """Setup ROS 2 publishers."""
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=10
        )

        from bev_perception_gui.msg import GuiCommand
        self._gui_command_pub = self.node.create_publisher(
            GuiCommand,
            '/perception/gui/command',
            qos_reliable
        )

    def _on_bev_objects(self, msg: BevPerceptionOutput):
        """Callback for BEV objects."""
        self._latest_data['bev_objects'] = msg
        self._invoke_callbacks('bev_objects', msg)

    def _on_autoware_objects(self, msg: DetectedObjects):
        """Callback for Autoware objects."""
        self._latest_data['autoware_objects'] = msg
        self._invoke_callbacks('autoware_objects', msg)

    def _on_lidar(self, msg: PointCloud2):
        """Callback for LiDAR point cloud."""
        self._latest_data['lidar'] = msg
        self._invoke_callbacks('lidar', msg)

    def subscribe_camera(self, camera_name: str, topic: str):
        """Subscribe to a camera topic."""
        if camera_name in self._camera_subs:
            return

        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=5
        )

        def callback(msg: Image):
            self._latest_data[f'camera_{camera_name}'] = msg
            self._invoke_callbacks(f'camera_{camera_name}', msg)

        sub = self.node.create_subscription(Image, topic, callback, qos_sensor)
        self._camera_subs[camera_name] = sub

    def register_callback(self, event_type: str, callback: Callable):
        """Register a callback for an event."""
        if event_type not in self._callbacks:
            self._callbacks[event_type] = []
        self._callbacks[event_type].append(callback)

    def _invoke_callbacks(self, event_type: str, data: Any):
        """Invoke all registered callbacks for an event."""
        if event_type in self._callbacks:
            for callback in self._callbacks[event_type]:
                try:
                    callback(data)
                except Exception as e:
                    self.node.get_logger().error(f"Callback error: {e}")

    def get_latest(self, data_type: str) -> Optional[Any]:
        """Get latest cached data."""
        return self._latest_data.get(data_type)

    def set_performance_mode(self, mode: str) -> bool:
        """Set performance mode via parameter."""
        try:
            self.node.set_parameters([
                rclpy.parameter.Parameter('mode', rclpy.Parameter.Type.STRING, mode)
            ])
            return True
        except Exception as e:
            self.node.get_logger().error(f"Failed to set mode: {e}")
            return False

    def send_gui_command(self, command: str, data: str = ""):
        """Send a GUI command."""
        from bev_perception_gui.msg import GuiCommand
        msg = GuiCommand()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.command = command
        msg.data = data
        self._gui_command_pub.publish(msg)

    def spin(self):
        """Spin the ROS 2 node."""
        rclpy.spin(self.node)

    def shutdown(self):
        """Shutdown the interface."""
        self.node.destroy_node()

    def get_node(self) -> Node:
        """Get the underlying ROS 2 node."""
        return self.node
