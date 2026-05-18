#!/usr/bin/env python3
"""
生成ego车辆 + 6路语义分割相机并持续运行（不依赖ROS）。

用法:
  python3 spawn_ego_and_cameras.py [--fps 10]

输出:
  ~/semantic_output/{FRONT,FRONT_LEFT,...}/seg_*.png

运行期间CARLA actors保持存活。按Ctrl+C停止并清理。
"""

import argparse
import math
import os
import random
import signal
import sys
import time
from pathlib import Path

try:
    import carla
except ImportError:
    print("carla Python API 未安装: pip3 install carla==0.9.16")
    sys.exit(1)

# base_link→CARLA vehicle center 转换 (wheelbase/2 = 1.425m)
WHEELBASE_HALF = 1.425

CAMERA_CONFIGS = {
    "FRONT":       {"x": 2.225, "y":  0.000, "z": 1.600, "yaw":    0.0, "fov": 70.0},
    "FRONT_LEFT":  {"x": 1.695, "y": -0.550, "z": 1.600, "yaw":  -55.0, "fov": 70.0},
    "FRONT_RIGHT": {"x": 1.695, "y":  0.550, "z": 1.600, "yaw":   55.0, "fov": 70.0},
    "BACK":        {"x":-0.575, "y":  0.000, "z": 1.600, "yaw":  180.0, "fov":110.0},
    "BACK_LEFT":   {"x": 1.105, "y": -0.550, "z": 1.600, "yaw": -110.0, "fov": 70.0},
    "BACK_RIGHT":  {"x": 1.105, "y":  0.550, "z": 1.600, "yaw":  110.0, "fov": 70.0},
}


def main():
    parser = argparse.ArgumentParser(description="ego车辆 + 6路语义分割相机")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--width", type=int, default=1600)
    parser.add_argument("--height", type=int, default=900)
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(20.0)
    world = client.get_world()
    print(f"已连接CARLA: {args.host}:{args.port}")

    # 临时退出同步模式以查看E2E生成的ego车辆
    settings = world.get_settings()
    was_sync = settings.synchronous_mode
    if was_sync:
        settings.synchronous_mode = False
        world.apply_settings(settings)
        print("已临时退出同步模式以查找ego车辆...")
        time.sleep(0.5)

    # 查找或创建ego车辆
    actors = world.get_actors()
    vehicles = [a for a in actors if "vehicle" in a.type_id]
    ego = None
    own_vehicle = False
    for v in vehicles:
        if v.attributes.get("role_name") == "hero":
            ego = v
            break
    if not ego and vehicles:
        ego = vehicles[0]
    if ego:
        print(f"复用E2E ego车辆: {ego.type_id} id={ego.id}")
    if not ego:
        spawn_pts = world.get_map().get_spawn_points()
        random.shuffle(spawn_pts)
        bp = world.get_blueprint_library().find("vehicle.tesla.model3")
        bp.set_attribute("role_name", "hero")
        for sp in spawn_pts:
            try:
                ego = world.spawn_actor(bp, sp)
                print(f"已生成ego车辆: id={ego.id} @ {sp.location}")
                break
            except RuntimeError:
                continue
        if not ego:
            print("ERROR: 所有出生点均碰撞")
            sys.exit(1)
        own_vehicle = True
        # 自建车辆才开自动驾驶
        try:
            ego.set_autopilot(True, client.get_trafficmanager().get_port())
        except Exception:
            pass
    time.sleep(1)
    print(f"车辆位置: {ego.get_location()}")

    # 创建6路语义分割相机
    cameras = []
    output_dir = Path.home() / "semantic_output"
    frame_counts = {"FRONT": 0, "FRONT_LEFT": 0, "FRONT_RIGHT": 0,
                    "BACK": 0, "BACK_LEFT": 0, "BACK_RIGHT": 0}

    for direction, cfg in CAMERA_CONFIGS.items():
        x_car = cfg["x"] - WHEELBASE_HALF
        y_car = cfg["y"]
        z_car = cfg["z"]
        yaw_deg = cfg["yaw"]
        fov = cfg["fov"]

        seg_bp = world.get_blueprint_library().find("sensor.camera.semantic_segmentation")
        seg_bp.set_attribute("image_size_x", str(args.width))
        seg_bp.set_attribute("image_size_y", str(args.height))
        seg_bp.set_attribute("fov", str(fov))
        seg_bp.set_attribute("sensor_tick", str(1.0 / args.fps))

        cam_tf = carla.Transform(
            carla.Location(x=x_car, y=y_car, z=z_car),
            carla.Rotation(pitch=0.0, yaw=yaw_deg, roll=0.0),
        )
        camera = world.spawn_actor(seg_bp, cam_tf, attach_to=ego)
        cameras.append(camera)

        d = output_dir / direction
        d.mkdir(parents=True, exist_ok=True)

        def make_callback(cam, dir_name):
            def cb(image):
                frame_counts[dir_name] = frame_counts.get(dir_name, 0) + 1
                image.convert(carla.ColorConverter.CityScapesPalette)
                path = str(output_dir / dir_name / f"seg_{image.frame:06d}.png")
                image.save_to_disk(path)
            return cb

        camera.listen(make_callback(camera, direction))
        print(f"  {direction}: x={x_car:.3f} y={y_car:.3f} z={z_car:.3f} yaw={yaw_deg} fov={fov}")

    print(f"6路语义分割相机已启动 @ {args.fps}FPS")

    # 恢复E2E的同步模式
    if was_sync:
        settings.synchronous_mode = True
        world.apply_settings(settings)
        print("已恢复CARLA同步模式（配合E2E仿真）")

    print(f"输出: {output_dir}")
    print("脚本运行中，请勿关闭此终端。需要停止时按 Ctrl+C\n")
    sys.stdout.flush()

    def cleanup(*args):
        print("\n正在清理...")
        for cam in cameras:
            cam.destroy()
        if own_vehicle and ego is not None and ego.is_alive:
            ego.destroy()
        print("已清理")
        sys.exit(0)

    signal.signal(signal.SIGINT, cleanup)
    signal.signal(signal.SIGTERM, cleanup)

    while True:
        time.sleep(5)
        total = sum(frame_counts[d] for d in frame_counts)
        alive = ego.is_alive if ego else False
        print(f"[运行中] 车辆alive={alive} 位置={ego.get_location()} 累计帧={total}")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
