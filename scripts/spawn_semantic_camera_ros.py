#!/usr/bin/env python3
"""
6方向语义分割相机 — 位置与CARLA原生RGB相机完全一致。

发布话题（6路）:
  /perception/semantic_segmentation/FRONT/image
  /perception/semantic_segmentation/FRONT_LEFT/image
  /perception/semantic_segmentation/FRONT_RIGHT/image
  /perception/semantic_segmentation/BACK/image
  /perception/semantic_segmentation/BACK_LEFT/image
  /perception/semantic_segmentation/BACK_RIGHT/image

用法:
  python3 spawn_semantic_camera_ros.py [--host 127.0.0.1] [--fps 10] [--no-save]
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

# base_link→CARLA vehicle center: x_carla = x_base - wheelbase/2 (=1.425m)
WHEELBASE_HALF = 1.425

# 6相机位置 (base_link: X前 Y右 Z上), yaw度, FOV度
# 来源: carla_sensor_kit_description/config/sensor_kit_calibration.yaml
CAMERA_CONFIGS = {
    "FRONT":       {"x": 2.225, "y":  0.000, "z": 1.600, "yaw":    0.0, "fov": 70.0},
    "FRONT_LEFT":  {"x": 1.695, "y": -0.550, "z": 1.600, "yaw":  -55.0, "fov": 70.0},
    "FRONT_RIGHT": {"x": 1.695, "y":  0.550, "z": 1.600, "yaw":   55.0, "fov": 70.0},
    "BACK":        {"x":-0.575, "y":  0.000, "z": 1.600, "yaw":  180.0, "fov":110.0},
    "BACK_LEFT":   {"x": 1.105, "y": -0.550, "z": 1.600, "yaw": -110.0, "fov": 70.0},
    "BACK_RIGHT":  {"x": 1.105, "y":  0.550, "z": 1.600, "yaw":  110.0, "fov": 70.0},
}


class SixDirectionSemanticPublisher(Node):
    def __init__(self, host, port, fps, width, height, save):
        super().__init__("semantic_camera_publisher")
        self.bridge = CvBridge()
        self.width = width
        self.height = height
        self.frame_count = 0
        self.output_dir = Path.home() / "semantic_output" if save else None
        if self.output_dir:
            self.output_dir.mkdir(parents=True, exist_ok=True)

        # 每方向独立发布者
        self.pubs = {}
        for direction in CAMERA_CONFIGS:
            topic = f"/perception/semantic_segmentation/{direction}/image"
            self.pubs[direction] = self.create_publisher(Image, topic, 10)

        # CARLA连接
        self.get_logger().info(f"连接CARLA {host}:{port}...")
        client = carla.Client(host, port)
        client.set_timeout(20.0)
        world = client.get_world()

        # 临时退出同步模式以查找E2E ego车辆
        settings = world.get_settings()
        was_sync = settings.synchronous_mode
        if was_sync:
            settings.synchronous_mode = False
            world.apply_settings(settings)
            self.get_logger().info("已临时退出同步模式以查找ego车辆...")
            time.sleep(0.5)

        # 查找/生成ego车辆
        ego = None
        for actor in world.get_actors():
            if "vehicle" in actor.type_id and actor.attributes.get("role_name") == "hero":
                ego = actor
                break
        if not ego:
            for actor in world.get_actors():
                if "vehicle" in actor.type_id:
                    ego = actor
                    break
        if ego:
            self.get_logger().info(f"复用E2E ego车辆: {ego.type_id}")
            self.own_vehicle = False
        else:
            import random
            spawn_pts = world.get_map().get_spawn_points()
            if not spawn_pts:
                raise RuntimeError("无可用出生点")
            bp = world.get_blueprint_library().find("vehicle.tesla.model3")
            bp.set_attribute("role_name", "hero")
            random.shuffle(spawn_pts)
            for sp in spawn_pts:
                try:
                    ego = world.spawn_actor(bp, sp)
                    break
                except RuntimeError:
                    continue
            if not ego:
                raise RuntimeError("所有出生点均碰撞，无法生成测试车辆")
            self.get_logger().info(f"已生成测试车辆: {ego.type_id}")
            self.own_vehicle = True

        self.ego_vehicle = ego
        self.get_logger().info(f"ego车辆: {ego.type_id}")

        # 恢复E2E同步模式
        if was_sync:
            settings = world.get_settings()
            settings.synchronous_mode = True
            world.apply_settings(settings)
            self.get_logger().info("已恢复CARLA同步模式")

        # 生成6路语义分割相机
        self.cameras = []
        for direction, cfg in CAMERA_CONFIGS.items():
            # base_link → CARLA vehicle center
            x_car = cfg["x"] - WHEELBASE_HALF
            y_car = cfg["y"]  # Y-right, CARLA原生
            z_car = cfg["z"]
            yaw_deg = cfg["yaw"]
            fov = cfg["fov"]

            seg_bp = world.get_blueprint_library().find("sensor.camera.semantic_segmentation")
            seg_bp.set_attribute("image_size_x", str(width))
            seg_bp.set_attribute("image_size_y", str(height))
            seg_bp.set_attribute("fov", str(fov))
            seg_bp.set_attribute("sensor_tick", str(1.0 / fps))

            cam_tf = carla.Transform(
                carla.Location(x=x_car, y=y_car, z=z_car),
                carla.Rotation(pitch=0.0, yaw=yaw_deg, roll=0.0),
            )
            camera = world.spawn_actor(seg_bp, cam_tf, attach_to=ego)

            def make_callback(cam, d):
                """闭包捕获相机对象和方向名"""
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
        image.convert(carla.ColorConverter.CityScapesPalette)
        raw = np.frombuffer(image.raw_data, dtype=np.uint8).reshape((self.height, self.width, 4))
        bgr = raw[:, :, :3]

        msg = self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f"semantic_camera_{direction}/camera_optical_link"
        self.pubs[direction].publish(msg)

        if self.output_dir:
            d = Path(self.output_dir) / direction
            d.mkdir(parents=True, exist_ok=True)
            path = str(d / f"seg_{image.frame:06d}.png")
            image.save_to_disk(path)

        # 每30帧统计（只对FRONT方向计数避免刷屏）
        if direction == "FRONT":
            self.frame_count += 1
            if self.frame_count % 30 == 0:
                self.get_logger().info(f"已发布 {self.frame_count} 帧 (全部6方向)")

    def close(self):
        for camera in self.cameras:
            camera.destroy()
        if self.own_vehicle and hasattr(self, "ego_vehicle") and self.ego_vehicle.is_alive:
            self.ego_vehicle.destroy()
        self.get_logger().info("6路语义相机已销毁")


def main():
    parser = argparse.ArgumentParser(description="6方向语义分割相机")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--width", type=int, default=1600)
    parser.add_argument("--height", type=int, default=900)
    parser.add_argument("--no-save", action="store_true")
    args = parser.parse_args()

    rclpy.init()
    node = SixDirectionSemanticPublisher(args.host, args.port, args.fps,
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
