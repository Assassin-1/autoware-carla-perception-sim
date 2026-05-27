#!/usr/bin/env python3
"""
在CARLA中生成语义分割相机，保存分割图像并可选发布ROS 2话题。

用法:
  python3 spawn_semantic_camera.py [--host 127.0.0.1] [--port 2000] [--ros]

输出:
  ~/semantic_output/  — 语义分割PNG图像（CityScapes调色板）
"""

import argparse
import os
import sys
import time
from pathlib import Path

try:
    import carla
except ImportError:
    print("错误: 需要安装carla Python API")
    print("  pip3 install carla==0.9.16")
    sys.exit(1)

try:
    import cv2
    import numpy as np
    CV2_AVAILABLE = True
except ImportError:
    CV2_AVAILABLE = False
    print("警告: cv2未安装，图像将仅保存原始格式")


def main():
    parser = argparse.ArgumentParser(description="CARLA语义分割相机")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--output", default=str(Path.home() / "semantic_output"))
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--height", type=int, default=1080)
    parser.add_argument("--fov", type=float, default=90.0)
    args = parser.parse_args()

    # 连接CARLA
    client = carla.Client(args.host, args.port)
    client.set_timeout(20.0)
    world = client.get_world()
    print(f"已连接CARLA: {args.host}:{args.port}")

    # 查找ego车辆
    ego_vehicle = None
    for actor in world.get_actors():
        if "vehicle" in actor.type_id and actor.attributes.get("role_name") == "hero":
            ego_vehicle = actor
            break
    if not ego_vehicle:
        # 回退：取任意车辆
        for actor in world.get_actors():
            if "vehicle" in actor.type_id:
                ego_vehicle = actor
                break
    if not ego_vehicle:
        print("错误: 未找到ego车辆。请先启动Autoware E2E仿真生成车辆。")
        sys.exit(1)
    print(f"已找到ego车辆: {ego_vehicle.type_id} (ID: {ego_vehicle.id})")

    # 创建输出目录
    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)
    print(f"输出目录: {output_dir}")

    # 创建语义分割相机
    blueprint_library = world.get_blueprint_library()
    seg_bp = blueprint_library.find("sensor.camera.semantic_segmentation")
    seg_bp.set_attribute("image_size_x", str(args.width))
    seg_bp.set_attribute("image_size_y", str(args.height))
    seg_bp.set_attribute("fov", str(args.fov))
    seg_bp.set_attribute("sensor_tick", str(1.0 / args.fps))

    # 相机安装位置：车前挡风玻璃处
    transform = carla.Transform(
        carla.Location(x=1.5, y=0.0, z=2.4),
        carla.Rotation(pitch=0, yaw=0, roll=0)
    )

    camera = world.spawn_actor(seg_bp, transform, attach_to=ego_vehicle)
    print(f"语义分割相机已生成 (ID: {camera.id})")

    frame_count = [0]  # 可变引用

    def process_image(image):
        frame_count[0] += 1
        # 保存CityScapes调色板PNG（彩色可视化）
        image.convert(carla.ColorConverter.CityScapesPalette)
        path = str(output_dir / f"seg_{image.frame:06d}.png")
        image.save_to_disk(path)
        print(f"\r已保存 {frame_count[0]} 帧 → {path}", end="")

        if CV2_AVAILABLE:
            # 同时保存原始语义标签（13位编码的raw数据作为灰度PNG）
            raw_path = str(output_dir / f"seg_raw_{image.frame:06d}.png")
            raw = np.frombuffer(image.raw_data, dtype=np.uint8)
            raw = raw.reshape((args.height, args.width, 4))[:, :, 2]  # R通道
            cv2.imwrite(raw_path, raw)

    camera.listen(process_image)
    print("正在录制语义分割图像... 按 Ctrl+C 停止")

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print(f"\n停止。共保存 {frame_count[0]} 帧。")
    finally:
        camera.destroy()
        print("相机已销毁。")


if __name__ == "__main__":
    main()
