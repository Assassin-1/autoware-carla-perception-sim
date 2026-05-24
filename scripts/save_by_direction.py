#!/usr/bin/env python3
"""
按方向导出原始图像、语义分割图和LiDAR点云。

订阅（6路相机 + 语义分割 + LiDAR）:
  /sensing/camera/CAM_FRONT/image_raw
  /sensing/camera/CAM_FRONT_LEFT/image_raw
  /sensing/camera/CAM_FRONT_RIGHT/image_raw
  /sensing/camera/CAM_BACK/image_raw
  /sensing/camera/CAM_BACK_LEFT/image_raw
  /sensing/camera/CAM_BACK_RIGHT/image_raw
  /perception/semantic_segmentation/image
  /sensing/lidar/concatenated/pointcloud

输出目录结构:
  ~/synced_output/
    ├── 前视_FRONT/       ← 原始图像 + 语义分割图 + 检测叠加图 + 点云
    ├── 左前_FRONT_LEFT/
    ├── 右前_FRONT_RIGHT/
    ├── 后视_BACK/
    ├── 左后_BACK_LEFT/
    └── 右后_BACK_RIGHT/
每帧保存: cam_{ts}.png, seg_{ts}.png, overlay_{ts}.png, pcd_{ts}.pcd

用法（容器内，E2E仿真+语义相机运行中）:
  source /opt/autoware/setup.bash
  python3 /workspace/scripts/save_by_direction.py
  按 Enter 保存当前帧，按 q+Enter 退出
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from cv_bridge import CvBridge
import cv2
import numpy as np
from pathlib import Path

CAMERAS = {
    "FRONT":       "/sensing/camera/CAM_FRONT/image_raw",
    "FRONT_LEFT":  "/sensing/camera/CAM_FRONT_LEFT/image_raw",
    "FRONT_RIGHT": "/sensing/camera/CAM_FRONT_RIGHT/image_raw",
    "BACK":        "/sensing/camera/CAM_BACK/image_raw",
    "BACK_LEFT":   "/sensing/camera/CAM_BACK_LEFT/image_raw",
    "BACK_RIGHT":  "/sensing/camera/CAM_BACK_RIGHT/image_raw",
}

DIR_NAMES = {
    "FRONT":       "前视_FRONT",
    "FRONT_LEFT":  "左前_FRONT_LEFT",
    "FRONT_RIGHT": "右前_FRONT_RIGHT",
    "BACK":        "后视_BACK",
    "BACK_LEFT":   "左后_BACK_LEFT",
    "BACK_RIGHT":  "右后_BACK_RIGHT",
}


class DirectionSyncedSaver(Node):
    def __init__(self):
        super().__init__("direction_synced_saver")
        self.bridge = CvBridge()

        self.latest_cams = {d: None for d in CAMERAS}
        self.latest_segs = {d: None for d in CAMERAS}
        self.latest_overlays = {d: None for d in CAMERAS}
        self.latest_pcd = None
        # Pipeline 直连语义话题（无方向前缀，作为回退）
        self.latest_flat_seg_color = None  # /perception/semantic_segmentation/image
        self.latest_flat_seg_raw = None    # /perception/semantic_segmentation/raw

        self.base_dir = Path.home() / "synced_output"
        self.base_dir.mkdir(parents=True, exist_ok=True)

        # 为每个方向创建子目录
        for dname in DIR_NAMES.values():
            (self.base_dir / dname).mkdir(parents=True, exist_ok=True)

        # 订阅6路RGB相机（使用RELIABLE匹配CARLA桥接QoS）
        cam_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE,
            depth=1)
        for direction, topic in CAMERAS.items():
            self.create_subscription(Image, topic,
                                     lambda m, d=direction: self._on_cam(m, d),
                                     cam_qos)

        # 订阅6路语义分割图（独立脚本 spawn_semantic_camera_ros.py 发布）
        for direction in CAMERAS:
            self.create_subscription(
                Image, f"/perception/semantic_segmentation/{direction}/image",
                lambda m, d=direction: self._on_seg(m, d), 10)
        # 订阅Pipeline直连语义话题（无方向前缀，作为回退）
        self.create_subscription(Image, "/perception/semantic_segmentation/image",
                                 self._on_flat_seg_color, 10)
        self.create_subscription(Image, "/perception/semantic_segmentation/raw",
                                 self._on_flat_seg_raw, 10)
        # 订阅6路检测框叠加图（含目标距离标注）
        # 使用RELIABLE + KEEP_LAST(10)匹配发布者QoS
        for direction in CAMERAS:
            self.create_subscription(
                Image, f"/perception/detection_overlay/{direction}/image",
                lambda m, d=direction: self._on_overlay(m, d), 10)

        # 订阅LiDAR（Autoware点云用BEST_EFFORT）
        lidar_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE,
            depth=1)
        self.create_subscription(PointCloud2, "/sensing/lidar/concatenated/pointcloud",
                                 self._on_pcd, lidar_qos)

        self.get_logger().info(f"6路相机 + 语义分割 + 检测叠加 + LiDAR 已就绪")
        self.get_logger().info(f"输出目录: {self.base_dir}")
        self.get_logger().info("按 Enter 保存当前帧（6个方向），按 q+Enter 退出")

    def _on_cam(self, msg, direction):
        self.latest_cams[direction] = msg

    def _on_seg(self, msg, direction):
        self.latest_segs[direction] = msg

    def _on_overlay(self, msg, direction):
        self.latest_overlays[direction] = msg

    def _on_flat_seg_color(self, msg):
        self.latest_flat_seg_color = msg

    def _on_flat_seg_raw(self, msg):
        self.latest_flat_seg_raw = msg

    def _on_pcd(self, msg):
        self.latest_pcd = msg

    def save_current_frame(self):
        # 检查数据完整性
        missing = []
        for d in CAMERAS:
            if self.latest_cams[d] is None:
                missing.append(d)
        if missing:
            self.get_logger().warn(f"尚缺相机: {', '.join(missing)}")
            return
        seg_missing = [d for d in CAMERAS if self.latest_segs[d] is None]
        if seg_missing:
            self.get_logger().warn(f"语义分割图缺失 {len(seg_missing)} 方向: {seg_missing[:4]}...")
            # 继续保存，不return
        if self.latest_pcd is None:
            self.get_logger().warn("尚缺LiDAR点云")
            return

        # 以FRONT相机时间戳为基准
        stamp = self.latest_cams["FRONT"].header.stamp
        ts_str = f"{stamp.sec}_{stamp.nanosec:09d}"
        ts_ns = stamp.sec * 1e9 + stamp.nanosec

        # ---- 帧间时间差测量 ----
        time_diffs = {}
        # 6路相机间时间差 (vs FRONT)
        cam_ts = {}
        for direction in CAMERAS:
            st = self.latest_cams[direction].header.stamp
            cam_ts[direction] = st.sec + st.nanosec * 1e-9
        for direction in CAMERAS:
            if direction != "FRONT":
                diff_ms = (cam_ts[direction] - cam_ts["FRONT"]) * 1000.0
                time_diffs[f"cam_{direction}_vs_FRONT"] = diff_ms

        # 语义分割 vs 相机时间差 (同方向)
        for direction in CAMERAS:
            if self.latest_segs[direction] is not None:
                seg_st = self.latest_segs[direction].header.stamp
                seg_ts = seg_st.sec + seg_st.nanosec * 1e-9
                diff_ms = (seg_ts - cam_ts[direction]) * 1000.0
                time_diffs[f"seg_{direction}_vs_cam"] = diff_ms

        # LiDAR点云 vs FRONT相机时间差
        pcd_st = self.latest_pcd.header.stamp
        pcd_ts = pcd_st.sec + pcd_st.nanosec * 1e-9
        pcd_diff_ms = (pcd_ts - cam_ts["FRONT"]) * 1000.0
        time_diffs["pcd_vs_cam_FRONT"] = pcd_diff_ms

        # 汇总输出
        cam_abs_diffs = [abs(v) for k, v in time_diffs.items() if k.startswith("cam_")]
        seg_abs_diffs = [abs(v) for k, v in time_diffs.items() if k.startswith("seg_")]
        max_cam_diff = max(cam_abs_diffs) if cam_abs_diffs else 0.0
        max_seg_diff = max(seg_abs_diffs) if seg_abs_diffs else 0.0

        self.get_logger().info(
            f"时间差: seg<{max_seg_diff:.1f}ms, pcd<{abs(pcd_diff_ms):.1f}ms, "
            f"cam间<{max_cam_diff:.1f}ms "
            f"({', '.join(f'{k}={v:.1f}ms' for k, v in sorted(time_diffs.items()))})")
        # ---- 帧间时间差测量结束 ----

        saved_count = 0
        for direction in CAMERAS:
            dname = DIR_NAMES[direction]
            folder = self.base_dir / dname

            # 保存原始相机图像
            cam_img = self.bridge.imgmsg_to_cv2(self.latest_cams[direction], "bgr8")
            cv2.imwrite(str(folder / f"cam_{ts_str}.png"), cam_img)

            # 保存LiDAR点云（每方向同一份360°点云）
            self._save_pcd(self.latest_pcd, folder / f"pcd_{ts_str}.pcd")

            # 语义分割图（优先方向话题，回退Pipeline直连话题）
            seg_msg = self.latest_segs.get(direction)
            if seg_msg is None:
                seg_msg = self.latest_flat_seg_color  # Pipeline 无方向前缀回退
            if seg_msg is not None:
                seg_img = self.bridge.imgmsg_to_cv2(seg_msg, "bgr8")
                cv2.imwrite(str(folder / f"seg_{ts_str}.png"), seg_img)
            else:
                info_path = folder / f"seg_{ts_str}.txt"
                info_path.write_text(f"语义分割图缺失: {direction}\n")

            # 检测框叠加图（含目标距离标注）
            if self.latest_overlays.get(direction) is not None:
                overlay_img = self.bridge.imgmsg_to_cv2(
                    self.latest_overlays[direction], "bgr8")
                cv2.imwrite(str(folder / f"overlay_{ts_str}.png"), overlay_img)

            saved_count += 1

        self.get_logger().info(f"[{ts_str}] 已保存 {saved_count}/6 个方向")

    def _save_pcd(self, msg, path):
        dtype_list = []
        for field in msg.fields:
            if field.name in ('x', 'y', 'z', 'intensity'):
                dtype_list.append((field.name, '<f4'))
        if not dtype_list:
            dtype_list = [('x', '<f4'), ('y', '<f4'), ('z', '<f4')]

        data = np.frombuffer(msg.data, dtype=np.dtype(dtype_list))
        has_i = 'intensity' in data.dtype.names
        n = len(data)

        with open(path, 'w') as f:
            f.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\n")
            f.write("SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n")
            f.write(f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n")
            f.write(f"POINTS {n}\nDATA ascii\n")
            for row in data:
                i = float(row['intensity']) if has_i else 0.0
                f.write(f"{row['x']:.6f} {row['y']:.6f} {row['z']:.6f} {i:.6f}\n")


def main():
    rclpy.init()
    node = DirectionSyncedSaver()
    print("\n按 Enter 保存（6方向×3文件），按 q+Enter 退出\n")
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            user = input()
            if user.strip().lower() == 'q':
                break
            node.save_current_frame()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print("已退出")


if __name__ == "__main__":
    main()
