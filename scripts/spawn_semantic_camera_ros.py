#!/usr/bin/env python3
"""
6方向语义分割相机 — 独立数据导出/可视化脚本。

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
⚠ 注意：本脚本仅供数据导出和可视化，不参与 PointPainting 融合管线！
融合管线使用 src/pointpainting_fusion/nodes/semantic_segmentation/
semantic_segmentation_node.py，它发布 /perception/semantic_segmentation/raw
(mono8标签图) 和 camera_info，供 point_painting_fusion_node 订阅。
本脚本仅发布彩色 CityScapes 图，不发布 raw 标签和 camera_info。
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

发布话题（6路，仅彩色图）:
  /perception/semantic_segmentation/FRONT/image       (bgr8, CityScapes)
  /perception/semantic_segmentation/FRONT_LEFT/image
  /perception/semantic_segmentation/FRONT_RIGHT/image
  /perception/semantic_segmentation/BACK/image
  /perception/semantic_segmentation/BACK_LEFT/image
  /perception/semantic_segmentation/BACK_RIGHT/image

相机位置：与 CARLA 原生 RGB 相机完全一致
  (基于 carla_sensor_kit_description/config/sensor_kit_calibration.yaml)
  坐标转换: x_carla = x_base_link - wheelbase/2 (= 1.425m)

用法:
  # 数据导出 (FRONT方向彩色图, 10FPS)
  python3 spawn_semantic_camera_ros.py --fps 10

  # 不存盘, 仅发布 ROS 话题
  python3 spawn_semantic_camera_ros.py --no-save

  # 高分辨率
  python3 spawn_semantic_camera_ros.py --width 1920 --height 1080
"""

import argparse
import math
import os
import sys
import time
from pathlib import Path

try:
    import carla
except ImportError:
    print("carla Python API 未安装: pip3 install carla==0.9.16")
    sys.exit(1)

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

# ── 坐标变换参数 ───────────────────────────────────────────────
# Autoware base_link 原点在车辆后轴中心，CARLA vehicle center 在车辆几何中心
# x_carla = x_base_link - wheelbase/2
# toyota.prius 轴距 = 2.85m → wheelbase/2 = 1.425m
WHEELBASE_HALF = 1.425

# ── 6相机外参配置 ───────────────────────────────────────────────
# base_link 坐标系: X前, Y右, Z上 (ROS body frame)
# CARLA 坐标系:    X前, Y右, Z上
# yaw: 0°=前方, 正方向=右转 (右手定则, Z轴向上)
# 数据来源: carla_sensor_kit_description/config/sensor_kit_calibration.yaml
CAMERA_CONFIGS = {
    "FRONT":       {"x": 2.225, "y":  0.000, "z": 1.600, "yaw":    0.0, "fov": 70.0},
    "FRONT_LEFT":  {"x": 1.695, "y": -0.550, "z": 1.600, "yaw":  -55.0, "fov": 70.0},
    "FRONT_RIGHT": {"x": 1.695, "y":  0.550, "z": 1.600, "yaw":   55.0, "fov": 70.0},
    "BACK":        {"x":-0.575, "y":  0.000, "z": 1.600, "yaw":  180.0, "fov":110.0},
    "BACK_LEFT":   {"x": 1.105, "y": -0.550, "z": 1.600, "yaw": -110.0, "fov": 70.0},
    "BACK_RIGHT":  {"x": 1.105, "y":  0.550, "z": 1.600, "yaw":  110.0, "fov": 70.0},
}


class SixDirectionSemanticPublisher(Node):
    """
    6路语义分割相机 ROS 发布节点。

    工作流程：
      1. 连接 CARLA，临时退出同步模式查找 ego 车辆
      2. 若找不到 ego 则自动生成测试车辆 (vehicle.tesla.model3)
      3. 恢复同步模式
      4. 按 CAMERA_CONFIGS 生成 6 路语义相机，挂载到 ego 车辆
      5. 每帧接收 CARLA 图像 → CityScapes 调色板 → ROS Image 消息发布
    """

    def __init__(self, host, port, fps, width, height, save):
        super().__init__("semantic_camera_publisher")
        self.bridge = CvBridge()
        self.width = width
        self.height = height
        self.frame_count = 0

        # 存盘目录 (默认 ~/semantic_output/)
        self.output_dir = Path.home() / "semantic_output" if save else None
        if self.output_dir:
            self.output_dir.mkdir(parents=True, exist_ok=True)

        # ── 6路独立发布者 ──
        # 每路相机独立话题，避免数据混淆
        self.pubs = {}
        for direction in CAMERA_CONFIGS:
            topic = f"/perception/semantic_segmentation/{direction}/image"
            self.pubs[direction] = self.create_publisher(Image, topic, 10)

        # ── CARLA 连接 ──
        self.get_logger().info(f"连接CARLA {host}:{port}...")
        client = carla.Client(host, port)
        client.set_timeout(20.0)
        world = client.get_world()

        # ── 查找/生成 ego 车辆 ──
        # CARLA 同步模式下 get_actors() 可能返回空 → 临时退出同步模式
        # 注意：这不会影响 E2E 的 tick 循环，因为 apply_settings
        # 在 carla_interface 的下一个 tick 才生效
        settings = world.get_settings()
        was_sync = settings.synchronous_mode
        if was_sync:
            settings.synchronous_mode = False
            world.apply_settings(settings)
            self.get_logger().info("已临时退出同步模式以查找ego车辆...")
            time.sleep(0.5)

        ego = None
        # 优先查找 E2E ego 车辆 (支持 hero / ego_vehicle 两种角色名)
        for actor in world.get_actors():
            if "vehicle" in actor.type_id and actor.attributes.get("role_name") in ("hero", "ego_vehicle"):
                ego = actor
                break
        # 备选：任意 vehicle（含 Pipeline 自动生成的测试车）
        if not ego:
            for actor in world.get_actors():
                if "vehicle" in actor.type_id:
                    ego = actor
                    break
        if ego:
            self.get_logger().info(f"挂载到现有车辆: {ego.type_id} (role={ego.attributes.get('role_name')})")
            self.own_vehicle = False  # 不负责销毁 — E2E 会清理
        else:
            # 无可复用车辆 → 生成一辆测试车
            import random
            spawn_pts = world.get_map().get_spawn_points()
            if not spawn_pts:
                raise RuntimeError("无可用出生点")
            bp = world.get_blueprint_library().find("vehicle.tesla.model3")
            bp.set_attribute("role_name", "hero")
            # 确保已在异步模式（已退出同步模式），spawn 前先 tick 一次让设置生效
            world.tick()
            random.shuffle(spawn_pts)
            for sp in spawn_pts:
                try:
                    ego = world.spawn_actor(bp, sp)
                    break
                except RuntimeError:
                    continue  # 出生点碰撞 → 尝试下一个
            if not ego:
                raise RuntimeError("所有出生点均碰撞或CARLA未响应，无法生成测试车辆")
            self.get_logger().info(f"已生成测试车辆: {ego.type_id}")
            self.own_vehicle = True  # 退出时需自行销毁

        self.ego_vehicle = ego
        self.get_logger().info(f"ego车辆: {ego.type_id}")

        # 恢复 E2E 同步模式
        if was_sync:
            settings = world.get_settings()
            settings.synchronous_mode = True
            world.apply_settings(settings)
            self.get_logger().info("已恢复CARLA同步模式")

        # ── 生成 6路语义分割相机 ──
        # 每路相机位置由 CAMERA_CONFIGS 定义，经 WHEELBASE_HALF 转换后挂载
        self.cameras = []
        for direction, cfg in CAMERA_CONFIGS.items():
            # base_link → CARLA vehicle center 坐标转换
            x_car = cfg["x"] - WHEELBASE_HALF  # X: 减去半轴距
            y_car = cfg["y"]                    # Y: 不变
            z_car = cfg["z"]                    # Z: 不变
            yaw_deg = cfg["yaw"]
            fov = cfg["fov"]

            # 语义分割传感器蓝图
            seg_bp = world.get_blueprint_library().find(
                "sensor.camera.semantic_segmentation")
            seg_bp.set_attribute("image_size_x", str(width))
            seg_bp.set_attribute("image_size_y", str(height))
            seg_bp.set_attribute("fov", str(fov))
            seg_bp.set_attribute("sensor_tick", str(1.0 / fps))

            cam_tf = carla.Transform(
                carla.Location(x=x_car, y=y_car, z=z_car),
                carla.Rotation(pitch=0.0, yaw=yaw_deg, roll=0.0),
            )
            camera = world.spawn_actor(seg_bp, cam_tf, attach_to=ego)

            # ── 回调闭包 ──
            # Python 闭包晚期绑定问题：循环变量 direction 在 lambda
            # 中会绑定到最终值 → 使用 make_callback 提前绑定
            def make_callback(cam, d):
                """闭包捕获相机对象和方向名，为每路相机创建独立回调"""
                def callback(image):
                    self._on_image(image, d)
                return callback

            camera.listen(make_callback(camera, direction))
            self.cameras.append(camera)
            self.get_logger().info(
                f"  {direction}: carla_xyz=({x_car:.3f},{y_car:.3f},{z_car:.3f}) "
                f"yaw={yaw_deg}° fov={fov}°"
            )

        self.get_logger().info(f"6路语义分割相机已启动 @ {fps}FPS")

    def _on_image(self, image, direction):
        """
        CARLA 语义分割帧回调。

        处理流程：
          CARLA raw_data (BGRA, 4通道)
            → CityScapesPalette 调色板 (仿真语义分割可视化)
            → BGR 提取 (去掉A通道)
            → ROS Image 消息
            → 可选存盘 (PNG)
        """
        # CARLA 语义分割 → CityScapes 调色板 (标准语义分割可视化)
        image.convert(carla.ColorConverter.CityScapesPalette)
        # raw_data: BGRA uint8 [H×W×4]
        raw = np.frombuffer(image.raw_data, dtype=np.uint8).reshape(
            (self.height, self.width, 4))
        bgr = raw[:, :, :3]  # 丢弃 Alpha 通道

        # 构建 ROS Image 消息
        msg = self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        # 注：使用 ROS 节点时间，非 CARLA 仿真时间
        # 如需与 LiDAR 时间戳对齐，请使用模块内置的 semantic_segmentation_node
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f"semantic_camera_{direction}/camera_optical_link"
        self.pubs[direction].publish(msg)

        # 可选存盘
        if self.output_dir:
            d = Path(self.output_dir) / direction
            d.mkdir(parents=True, exist_ok=True)
            path = str(d / f"seg_{image.frame:06d}.png")
            image.save_to_disk(path)

        # 每30帧统计 (仅FRONT方向计数, 避免6路重复刷屏)
        if direction == "FRONT":
            self.frame_count += 1
            if self.frame_count % 30 == 0:
                self.get_logger().info(f"已发布 {self.frame_count} 帧 (全部6方向)")

    def close(self):
        """清理：销毁相机 → 若自建车辆则销毁车辆"""
        for camera in self.cameras:
            camera.destroy()
        if (hasattr(self, "own_vehicle") and self.own_vehicle
                and hasattr(self, "ego_vehicle") and self.ego_vehicle.is_alive):
            self.ego_vehicle.destroy()
        self.get_logger().info("6路语义相机已销毁")


def main():
    parser = argparse.ArgumentParser(description="6方向语义分割相机 (独立脚本)")
    parser.add_argument("--host", default="127.0.0.1", help="CARLA 主机地址")
    parser.add_argument("--port", type=int, default=2000, help="CARLA 端口")
    parser.add_argument("--fps", type=float, default=10.0, help="发布帧率")
    parser.add_argument("--width", type=int, default=1600, help="图像宽度")
    parser.add_argument("--height", type=int, default=900, help="图像高度")
    parser.add_argument("--no-save", action="store_true", help="不保存PNG到磁盘")
    args = parser.parse_args()

    rclpy.init()
    node = SixDirectionSemanticPublisher(
        args.host, args.port, args.fps,
        args.width, args.height,
        not args.no_save)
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
