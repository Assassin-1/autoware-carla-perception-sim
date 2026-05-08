#!/usr/bin/env python3
"""
在CARLA中生成语义分割相机，通过ROS 2话题实时发布。

用法（容器内）:
  source /opt/autoware/setup.bash
  python3 /autoware-carla-perception-sim/scripts/spawn_semantic_camera_ros.py

发布话题:
  /perception/semantic_segmentation/image  — CityScapes调色板彩色图
  /perception/semantic_segmentation/raw    — 原始标签灰度图
"""

import os
import sys
import time
import argparse
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np

try:
    import carla
except ImportError:
    print("安装CARLA Python API...")
    os.system("pip3 install --break-system-packages carla==0.9.16 2>/dev/null || pip3 install carla==0.9.16")
    import carla


class SemanticSegmentationPublisher(Node):
    """发布语义分割图像的ROS 2节点"""

    def __init__(self, host="127.0.0.1", port=2000, fps=10.0, width=1920, height=1080, fov=90.0):
        super().__init__("semantic_segmentation_publisher")
        self.bridge = CvBridge()
        self.width = width
        self.height = height
        self.frame_count = 0

        # 发布者
        self.pub_color = self.create_publisher(Image, "/perception/semantic_segmentation/image", 10)
        self.pub_raw = self.create_publisher(Image, "/perception/semantic_segmentation/raw", 10)
        self.get_logger().info("语义分割发布者已就绪")

        # 连接CARLA
        self.get_logger().info(f"连接CARLA {host}:{port}...")
        client = carla.Client(host, port)
        client.set_timeout(20.0)
        world = client.get_world()

        # 查找ego车辆（等待最多60秒）
        ego_vehicle = None
        self.get_logger().info("等待ego车辆生成...")
        for i in range(120):
            for actor in world.get_actors():
                if "vehicle" in actor.type_id and actor.attributes.get("role_name") == "hero":
                    ego_vehicle = actor
                    break
            if not ego_vehicle:
                for actor in world.get_actors():
                    if "vehicle" in actor.type_id:
                        ego_vehicle = actor
                        break
            if ego_vehicle:
                break
            time.sleep(0.5)

        if not ego_vehicle:
            # 列出所有actor帮助调试
            actors = list(world.get_actors())
            self.get_logger().error(f"未找到车辆。CARLA中共有 {len(actors)} 个actor:")
            for a in actors[:20]:
                self.get_logger().error(f"  {a.type_id} role={a.attributes.get('role_name','?')}")
            raise RuntimeError("No ego vehicle found - 请确认E2E仿真已生成车辆")

        self.get_logger().info(f"ego车辆: {ego_vehicle.type_id}")

        # 创建语义分割相机
        bp_lib = world.get_blueprint_library()
        seg_bp = bp_lib.find("sensor.camera.semantic_segmentation")
        seg_bp.set_attribute("image_size_x", str(width))
        seg_bp.set_attribute("image_size_y", str(height))
        seg_bp.set_attribute("fov", str(fov))
        seg_bp.set_attribute("sensor_tick", str(1.0 / fps))

        transform = carla.Transform(
            carla.Location(x=1.5, y=0.0, z=2.4)
        )
        self.camera = world.spawn_actor(seg_bp, transform, attach_to=ego_vehicle)
        self.camera.listen(self._on_image)
        self.get_logger().info(f"语义分割相机已启动 @ {fps}FPS")

        # 定时器用于ROS spin
        self.create_timer(0.1, lambda: None)

    def _on_image(self, image):
        """CARLA回调：接收图像并转为ROS消息发布"""
        self.frame_count += 1

        # 转换为CityScapes调色板
        image.convert(carla.ColorConverter.CityScapesPalette)
        raw = np.frombuffer(image.raw_data, dtype=np.uint8)
        raw = raw.reshape((self.height, self.width, 4))
        bgr = raw[:, :, :3]

        # 发布彩色图像
        msg_color = self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        msg_color.header.stamp = self.get_clock().now().to_msg()
        msg_color.header.frame_id = "camera"
        self.pub_color.publish(msg_color)

        # 发布原始标签（R通道提取，作为mono8）
        raw_label = raw[:, :, 2].copy()
        msg_raw = self.bridge.cv2_to_imgmsg(raw_label, encoding="mono8")
        msg_raw.header.stamp = msg_color.header.stamp
        msg_raw.header.frame_id = "camera"
        self.pub_raw.publish(msg_raw)

        if self.frame_count % 30 == 0:
            self.get_logger().info(f"已发布 {self.frame_count} 帧")

    def close(self):
        if hasattr(self, "camera"):
            self.camera.destroy()
            self.get_logger().info("相机已销毁")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--height", type=int, default=1080)
    parser.add_argument("--fov", type=float, default=90.0)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = SemanticSegmentationPublisher(
        host=args.host, port=args.port,
        fps=args.fps, width=args.width,
        height=args.height, fov=args.fov
    )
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
