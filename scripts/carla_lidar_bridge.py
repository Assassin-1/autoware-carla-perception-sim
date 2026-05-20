#!/usr/bin/env python3
"""Minimal CARLA→ROS2 bridge: spawn ego + LiDAR, publish pointcloud."""
import carla
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time as RosTime
import numpy as np
import struct
import sys

class CarlaToRosBridge(Node):
    def __init__(self):
        super().__init__('carla_lidar_bridge')
        # Connect to CARLA
        self.carla_client = carla.Client('localhost', 2000)
        self.carla_client.set_timeout(20.0)
        self.world = self.carla_client.get_world()
        self.get_logger().info(f'Connected to CARLA, map: {self.world.get_map().name}')

        # Load Town01 if needed
        if self.world.get_map().name != 'Carla/Maps/Town01':
            self.get_logger().info('Loading Town01...')
            self.carla_client.load_world('Town01')
            self.world = self.carla_client.get_world()
            self.get_logger().info('Town01 loaded')

        # Configure sync mode
        settings = self.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 0.05
        self.world.apply_settings(settings)
        self.get_logger().info('Sync mode: ON, dt=0.05')

        # Spawn ego vehicle
        bp_lib = self.world.get_blueprint_library()
        vehicle_bp = bp_lib.find('vehicle.toyota.prius')
        vehicle_bp.set_attribute('role_name', 'ego_vehicle')
        spawn_pts = self.world.get_map().get_spawn_points()
        spawn_pt = spawn_pts[0] if spawn_pts else carla.Transform()
        self.ego_vehicle = self.world.try_spawn_actor(vehicle_bp, spawn_pt)
        if not self.ego_vehicle:
            self.get_logger().fatal('Failed to spawn ego vehicle')
            sys.exit(1)
        self.get_logger().info(f'Ego vehicle spawned: {self.ego_vehicle.id}')

        # Spawn LiDAR
        lidar_bp = bp_lib.find('sensor.lidar.ray_cast')
        lidar_bp.set_attribute('range', '100.0')
        lidar_bp.set_attribute('rotation_frequency', '10.0')
        lidar_bp.set_attribute('channels', '32')
        lidar_bp.set_attribute('points_per_second', '600000')
        lidar_bp.set_attribute('upper_fov', '15.0')
        lidar_bp.set_attribute('lower_fov', '-25.0')
        lidar_transform = carla.Transform(carla.Location(z=2.0))
        self.lidar = self.world.spawn_actor(lidar_bp, lidar_transform, attach_to=self.ego_vehicle)
        self.get_logger().info(f'LiDAR spawned: {self.lidar.id}')

        # Publishers
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.lidar_pub = self.create_publisher(PointCloud2, '/sensing/lidar/top/pointcloud_before_sync', 10)
        self.lidar.listen(self._lidar_callback)

        # Tick timer
        self.tick_count = 0
        self.timer = self.create_timer(0.05, self._tick)

        self.get_logger().info('Bridge running — waiting for CARLA ticks...')

    def _tick(self):
        self.tick_count += 1
        # Publish clock
        clock_msg = Clock()
        t = self.tick_count * 0.05
        sec = int(t)
        nanosec = int((t - sec) * 1e9)
        clock_msg.clock = RosTime(sec=sec, nanosec=nanosec)
        self.clock_pub.publish(clock_msg)
        # Tick CARLA
        self.world.tick()

    def _lidar_callback(self, carla_pointcloud):
        """Convert CARLA LiDAR data to ROS PointCloud2."""
        # CARLA LiDAR data is a numpy array of (x, y, z, intensity) as float32
        data = np.frombuffer(carla_pointcloud.raw_data, dtype=np.float32)
        points = data.reshape(-1, 4)

        msg = PointCloud2()
        msg.header.stamp.sec = int(carla_pointcloud.timestamp)
        msg.header.stamp.nanosec = int((carla_pointcloud.timestamp - int(carla_pointcloud.timestamp)) * 1e9)
        msg.header.frame_id = 'velodyne_top'

        msg.height = 1
        msg.width = len(points)
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.point_step = 16
        msg.row_step = 16 * len(points)
        msg.is_bigendian = False
        msg.is_dense = True
        msg.data = points.tobytes()

        self.lidar_pub.publish(msg)

def main():
    rclpy.init()
    bridge = CarlaToRosBridge()
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    finally:
        # Cleanup
        bridge.lidar.destroy()
        bridge.ego_vehicle.destroy()
        bridge.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
