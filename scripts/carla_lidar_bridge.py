#!/usr/bin/env python3
"""
CARLA→ROS2 最小化桥接节点 — 轻量替代 carla_interface。

用途：当 E2E 的 autoware_carla_interface 不可用或内存紧张时，使用本脚本
      以最小开销生成 ego 车辆 + LiDAR 传感器，发布 /clock 和点云数据。

与 carla_interface 的区别：
  - carla_interface: 完整桥接，9传感器+车辆控制+同步管理，~400MB RAM
  - 本脚本: 仅 ego + LiDAR + clock，~50MB RAM，无车辆控制

数据流：
  CARLA Server (仿真时钟)
    ├── world.tick()  ← 本节点以 0.05s 间隔驱动同步模式
    ├── LiDAR sensor → _lidar_callback → /sensing/lidar/top/pointcloud_before_sync
    └── _tick() → /clock (仿真时间)

启动方式：
  source /opt/ros/humble/setup.bash
  python3 /workspace/scripts/carla_lidar_bridge.py

前置条件：
  - CARLA 运行在 localhost:2000，已加载 Town01 地图
  - E2E 感知管道已启动（CenterPoint 等订阅点云话题）
"""

import carla
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time as RosTime
import numpy as np
import sys


class CarlaToRosBridge(Node):
    """
    CARLA→ROS2 桥接节点。

    工作流程：
      1. 连接 CARLA，若地图非 Town01 则切换到 Town01
      2. 设置同步模式 (dt=0.05s, 20 FPS)
      3. 生成 ego 车辆 (vehicle.toyota.prius, role_name="ego_vehicle")
      4. 生成 32 线 LiDAR (10Hz, 100m范围)
      5. 启动定时器以 0.05s 间隔 tick CARLA 并发布 /clock
      6. 接收 LiDAR 数据并转为 ROS PointCloud2 发布
    """

    def __init__(self):
        super().__init__('carla_lidar_bridge')

        # ── CARLA 连接 ──
        # 连接超时 20s，确保 CARLA 已完全启动
        self.carla_client = carla.Client('localhost', 2000)
        self.carla_client.set_timeout(20.0)
        self.world = self.carla_client.get_world()
        self.get_logger().info(
            f'Connected to CARLA, map: {self.world.get_map().name}')

        # ── 地图检查 ──
        # 如果 CARLA 当前地图不是 Town01，切换之
        # 注意：load_world 会重置所有 actor，因此必须在本节点生成 ego 之前调用
        if self.world.get_map().name != 'Carla/Maps/Town01':
            self.get_logger().info('Loading Town01...')
            self.carla_client.load_world('Town01')
            self.world = self.carla_client.get_world()
            self.get_logger().info('Town01 loaded')

        # ── 同步模式配置 ──
        # CARLA 同步模式：仿真只在显式调用 world.tick() 时推进
        # fixed_delta_seconds=0.05 → 仿真以 20 FPS 运行
        settings = self.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 0.05
        self.world.apply_settings(settings)
        self.get_logger().info('Sync mode: ON, dt=0.05s (20 FPS)')

        # ── 生成 Ego 车辆 ──
        # 使用第一个可用出生点；若地图无出生点则用原点
        bp_lib = self.world.get_blueprint_library()
        vehicle_bp = bp_lib.find('vehicle.toyota.prius')
        # role_name 必须是 "ego_vehicle" — 供 eval_detection 和 spawn_traffic 识别
        vehicle_bp.set_attribute('role_name', 'ego_vehicle')
        spawn_pts = self.world.get_map().get_spawn_points()
        spawn_pt = spawn_pts[0] if spawn_pts else carla.Transform()
        self.ego_vehicle = self.world.try_spawn_actor(vehicle_bp, spawn_pt)
        if not self.ego_vehicle:
            self.get_logger().fatal('Failed to spawn ego vehicle')
            sys.exit(1)
        self.get_logger().info(
            f'Ego vehicle spawned: id={self.ego_vehicle.id} '
            f'at ({spawn_pt.location.x:.1f}, {spawn_pt.location.y:.1f})')

        # ── 生成 LiDAR 传感器 ──
        # 参数匹配 Autoware carla_sensor_kit 的 velodyne_top 配置
        lidar_bp = bp_lib.find('sensor.lidar.ray_cast')
        lidar_bp.set_attribute('range', '100.0')              # 100m 最大测距
        lidar_bp.set_attribute('rotation_frequency', '10.0')  # 10Hz 旋转频率
        lidar_bp.set_attribute('channels', '32')              # 32 线
        lidar_bp.set_attribute('points_per_second', '600000') # 每秒点数
        lidar_bp.set_attribute('upper_fov', '15.0')           # 上视场角 15°
        lidar_bp.set_attribute('lower_fov', '-25.0')          # 下视场角 -25°
        # 安装在车顶 (z=2.0m)
        lidar_transform = carla.Transform(carla.Location(z=2.0))
        self.lidar = self.world.spawn_actor(
            lidar_bp, lidar_transform, attach_to=self.ego_vehicle)
        self.get_logger().info(f'LiDAR spawned: id={self.lidar.id}')

        # ── ROS 发布者 ──
        # /clock: 仿真时钟，供 Autoware use_sim_time 使用
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        # pointcloud_before_sync: 原始 LiDAR 扫描，供 crop_box_filter 串联
        self.lidar_pub = self.create_publisher(
            PointCloud2, '/sensing/lidar/top/pointcloud_before_sync', 10)

        # ── LiDAR 回调 ──
        # CARLA 每个 LiDAR 扫描帧触发 _lidar_callback
        self.lidar.listen(self._lidar_callback)

        # ── Tick 定时器 ──
        # 以 fixed_delta_seconds=0.05s 间隔驱动同步模式
        self.tick_count = 0
        self.timer = self.create_timer(0.05, self._tick)

        self.get_logger().info('Bridge running — publishing /clock and LiDAR')

    def _tick(self):
        """
        定时器回调：推进 CARLA 仿真并发布 /clock。

        CARLA 同步模式下，必须显式调用 world.tick()。
        仿真时间戳由 tick_count × fixed_delta_seconds 计算。
        """
        self.tick_count += 1
        # 发布仿真时钟
        clock_msg = Clock()
        t = self.tick_count * 0.05  # 仿真时间 (秒)
        sec = int(t)
        nanosec = int((t - sec) * 1e9)
        clock_msg.clock = RosTime(sec=sec, nanosec=nanosec)
        self.clock_pub.publish(clock_msg)
        # 推进 CARLA 仿真一个步长
        self.world.tick()

    def _lidar_callback(self, carla_pointcloud):
        """
        CARLA LiDAR 数据回调：将 CARLA 点云转换为 ROS PointCloud2。

        CARLA LiDAR 输出格式: raw_data 为 float32 数组 [x,y,z,intensity]
        转换为 ROS sensor_msgs/PointCloud2 (fields: x,y,z,intensity)
        frame_id 设为 "velodyne_top" 匹配 Autoware 预处理管道。
        """
        # 解析 CARLA 原始点云数据 (N×4 float32)
        data = np.frombuffer(carla_pointcloud.raw_data, dtype=np.float32)
        points = data.reshape(-1, 4)  # [x, y, z, intensity]

        # 构建 ROS PointCloud2 消息
        msg = PointCloud2()
        # 使用 CARLA 仿真时间戳，而非 ROS 节点时间
        msg.header.stamp.sec = int(carla_pointcloud.timestamp)
        msg.header.stamp.nanosec = int(
            (carla_pointcloud.timestamp - int(carla_pointcloud.timestamp)) * 1e9)
        msg.header.frame_id = 'velodyne_top'  # 匹配 Autoware TF 树

        msg.height = 1           # 无序点云
        msg.width = len(points)  # 点数
        # 字段定义: 每点 16 字节 (4×float32)
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.point_step = 16        # 每点字节数
        msg.row_step = 16 * len(points)
        msg.is_bigendian = False
        msg.is_dense = True        # 无无效点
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
        # CARLA actor 清理：先销毁传感器再销毁车辆
        bridge.lidar.destroy()
        bridge.ego_vehicle.destroy()
        bridge.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
