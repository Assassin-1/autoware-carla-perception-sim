#!/usr/bin/env python3
"""
Performance Mode Manager - Manages dynamic switching between accuracy, balanced, and speed modes.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters
import yaml
import os
from pathlib import Path


class PerformanceModeManager(Node):
    """Node for managing performance modes."""

    def __init__(self):
        super().__init__('performance_mode_manager')

        # Declare parameters
        self.declare_parameter('mode', 'balanced')
        self.declare_parameter('config_dir', '')

        # Get config directory
        config_dir = self.get_parameter('config_dir').value
        if not config_dir:
            # Default to package share directory
            config_dir = '/home/ryan/autoware-carla-perception-sim/src/bev_perception_fusion/config/performance_mode'

        self.config_dir = Path(config_dir)

        # Load all mode configurations
        self.mode_configs = {}
        self._load_mode_configs()

        # Current mode
        self.current_mode = self.get_parameter('mode').value
        self.get_logger().info(f'Initial mode: {self.current_mode}')

        # Add parameter callback for dynamic mode changes
        self.add_on_set_parameters_callback(self._on_parameter_change)

        # QoS profile for latched topic
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1
        )

        # Publish current mode
        self.mode_pub = self.create_publisher(
            SetParametersResult,  # Using simple string via custom msg would be better
            '/perception/performance_mode/current',
            qos_profile
        )

        self.get_logger().info('Performance mode manager initialized')

    def _load_mode_configs(self):
        """Load all mode configuration files."""
        mode_files = ['accuracy_mode.yaml', 'balanced_mode.yaml', 'speed_mode.yaml']

        for mode_file in mode_files:
            mode_path = self.config_dir / mode_file
            if mode_path.exists():
                with open(mode_path, 'r') as f:
                    mode_name = mode_file.replace('_mode.yaml', '')
                    self.mode_configs[mode_name] = yaml.safe_load(f)
                    self.get_logger().info(f'Loaded config for mode: {mode_name}')

    def _on_parameter_change(self, params):
        """Handle parameter changes."""
        result = SetParametersResult(successful=True)

        for param in params:
            if param.name == 'mode':
                new_mode = param.value
                if new_mode in self.mode_configs:
                    self._apply_mode(new_mode)
                    result.successful = True
                    result.reason = f'Switched to {new_mode} mode'
                else:
                    result.successful = False
                    result.reason = f'Unknown mode: {new_mode}'

        return result

    def _apply_mode(self, mode: str):
        """Apply the specified mode configuration."""
        self.current_mode = mode
        config = self.mode_configs.get(mode, {})

        self.get_logger().info(f'Applying {mode} mode configuration')

        # In a real implementation, this would:
        # 1. Reconfigure object_merger parameters
        # 2. Reconfigure bevmode parameters
        # 3. Reconfigure tracker parameters
        # For now, we just log the config
        self.get_logger().debug(f'Mode config: {config}')


def main(args=None):
    rclpy.init(args=args)
    node = PerformanceModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
