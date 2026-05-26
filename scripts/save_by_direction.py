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
    ├── radar/                    ← 毫米波雷达 (PCD格式)
    ├── 前视_FRONT/               ← 原始图像 + 语义分割图 + 检测叠加图 + 点云
    ├── 左前_FRONT_LEFT/
    ├── 右前_FRONT_RIGHT/
    ├── 后视_BACK/
    ├── 左后_BACK_LEFT/
    └── 右后_BACK_RIGHT/
每帧保存: cam_{ts}.png, seg_{ts}.png, overlay_{ts}.png, pcd_{ts}.pcd, distances_{ts}.txt
雷达独立目录: radar_{名称}_{ts}.pcd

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
        self.latest_radars = {}  # radar_topic -> PointCloud2
        # Pipeline 直连语义话题（无方向前缀，作为回退）
        self.latest_flat_seg_color = None
        self.latest_flat_seg_raw = None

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

        # 订阅3路毫米波雷达（BEST_EFFORT匹配CARLA桥接QoS）
        radar_topics = [
            "/sensing/radar/front/raw",
            "/sensing/radar/front_left/raw",
            "/sensing/radar/front_right/raw",
            "/sensing/radar/rear/raw",
        ]
        for rt in radar_topics:
            self.create_subscription(PointCloud2, rt,
                                     lambda m, t=rt: self._on_radar(m, t), lidar_qos)

        # ── CARLA 连接 (优先，用于距离查询) ──
        try:
            import carla
            self.carla_client = carla.Client("localhost", 2000)
            self.carla_client.set_timeout(3.0)
            self.carla_world = self.carla_client.get_world()
            self.get_logger().info("CARLA 距离查询已就绪")
        except Exception:
            self.carla_client = None
        # ── 检测结果订阅 (fallback，E2E运行时使用) ──
        self.latest_detections = None
        try:
            from autoware_perception_msgs.msg import DetectedObjects
            det_qos = rclpy.qos.QoSProfile(
                reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
                durability=rclpy.qos.DurabilityPolicy.VOLATILE, depth=1)
            for t in ["/perception/object_recognition/detection/centerpoint/objects",
                      "/perception/object_recognition/detection/clustering/objects",
                      "/perception/object_recognition/detection/detection_by_tracker/objects"]:
                self.create_subscription(DetectedObjects, t, self._on_detections, det_qos)
            self.get_logger().info("检测话题距离提取已就绪 (fallback)")
        except Exception:
            pass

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

    def _on_detections(self, msg):
        self.latest_detections = msg

    def _on_radar(self, msg, topic):
        self.latest_radars[topic] = msg

    def _on_pcd(self, msg):
        self.latest_pcd = msg

    def _query_distances(self):
        """获取目标距离。优先CARLA API，fallback ROS2检测话题。"""
        # 优先 CARLA API
        if self.carla_client is not None:
            carla_result = self._query_distances_carla()
            if any(carla_result.values()):
                return carla_result
        # fallback: ROS2 检测话题
        return self._query_distances_ros()

    def _query_distances_carla(self):
        """CARLA API查询NPC距离并按FOV分方向"""
        import math, time
        result = {d: [] for d in CAMERAS}
        try:
            world = self.carla_world
            s = world.get_settings(); was = s.synchronous_mode
            if was: s.synchronous_mode = False; world.apply_settings(s); time.sleep(0.3)
            ego = None
            for a in world.get_actors():
                if "vehicle" in a.type_id and a.attributes.get("role_name","") in ("ego_vehicle","hero"):
                    ego = a; break
            if ego is None:
                if was: s.synchronous_mode = True; world.apply_settings(s)
                return result
            et = ego.get_transform(); el = et.location; eyaw = math.radians(et.rotation.yaw)
            npcs = [(a.type_id.split(".")[-1][:12], a.get_transform().location.x, a.get_transform().location.y,
                     math.sqrt((a.get_transform().location.x-el.x)**2 + (a.get_transform().location.y-el.y)**2))
                    for a in world.get_actors() if "vehicle" in a.type_id and "traffic" in a.attributes.get("role_name","")]
            if not npcs:
                if was: s.synchronous_mode = True; world.apply_settings(s)
                return result
            cos_y, sin_y = math.cos(-eyaw), math.sin(-eyaw)
            for name, wx, wy, d in npcs:
                for direction, cfg in CAMERAS.items():
                    bx = cos_y*(wx-el.x) - sin_y*(wy-el.y); by = sin_y*(wx-el.x) + cos_y*(wy-el.y)
                    cam_x = cfg["x"] - 1.425; cam_yaw = math.radians(cfg["yaw"])
                    dx = bx - cam_x; dy = by - cfg["y"]
                    cos_c, sin_c = math.cos(-cam_yaw), math.sin(-cam_yaw)
                    xc = cos_c*dx - sin_c*dy
                    if xc > 0.5 and math.atan2(abs(sin_c*dx + cos_c*dy), xc) < math.radians(cfg["fov"]/2.0):
                        result[direction].append((name, d, bx, by))
            if was: s.synchronous_mode = True; world.apply_settings(s)
        except Exception:
            pass
        return result

    def _query_distances_ros(self):
        """从ROS2检测话题提取(world坐标，无FOV过滤)"""
        import math
        result = {d: [] for d in CAMERAS}
        if self.latest_detections is None:
            return result
        for obj in self.latest_detections.objects:
            px = obj.kinematics.pose_with_covariance.pose.position.x
            py = obj.kinematics.pose_with_covariance.pose.position.y
            d = math.sqrt(px*px + py*py)
            label = "unknown"
            if obj.classification:
                best = max(obj.classification, key=lambda c: c.probability)
                labels = {0:"unknown",1:"car",2:"truck",3:"bus",5:"motorcycle",6:"bicycle",7:"pedestrian"}
                label = labels.get(best.label, "unknown")
            for direction in CAMERAS:
                result[direction].append((label, d, px, py))
        return result
        """从 CARLA 查询各方向相机视野内目标距离。
        返回 {direction: [(name, distance_m, world_xy), ...]}"""
        result = {d: [] for d in CAMERAS}
        if self.carla_client is None:
            return result
        was_sync = False
        try:
            import math, time
            world = self.carla_world
            # 临时退出同步模式以查询 actors（避免 get_actors 超时）
            settings = world.get_settings()
            was_sync = settings.synchronous_mode
            if was_sync:
                settings.synchronous_mode = False
                world.apply_settings(settings)
                time.sleep(0.3)
            # 获取 ego 车辆位姿
            ego = None
            for a in world.get_actors():
                if "vehicle" in a.type_id and a.attributes.get("role_name", "") in ("ego_vehicle", "hero"):
                    ego = a; break
            if ego is None:
                if was_sync:
                    settings.synchronous_mode = True
                    world.apply_settings(settings)
                return result
            et = ego.get_transform()
            el = et.location
            eyaw = math.radians(et.rotation.yaw)

            # 获取所有 traffic NPC
            npcs = []
            for a in world.get_actors():
                if "vehicle" in a.type_id and "traffic" in a.attributes.get("role_name", ""):
                    loc = a.get_transform().location
                    d = math.sqrt((loc.x - el.x)**2 + (loc.y - el.y)**2)
                    name = a.type_id.split(".")[-1][:12]
                    npcs.append((name, loc.x, loc.y, loc.z, d))
            if not npcs:
                return result

            # 变换到 base_link
            cos_y, sin_y = math.cos(-eyaw), math.sin(-eyaw)
            bl_npcs = []
            for name, wx, wy, wz, d in npcs:
                dx = wx - el.x; dy = wy - el.y
                bx = cos_y * dx - sin_y * dy
                by = sin_y * dx + cos_y * dy
                bl_npcs.append((name, bx, by, wz - el.z, d, wx, wy))

            # 每方向判断 NPC 是否在 FOV 内
            for direction, cfg in CAMERAS.items():
                cam_x = cfg["x"] - 1.425  # WHEELBASE_HALF
                cam_yaw = math.radians(cfg["yaw"])
                cos_c, sin_c = math.cos(-cam_yaw), math.sin(-cam_yaw)
                half_fov = math.radians(cfg["fov"] / 2.0)
                for name, bx, by, bz, d, wx, wy in bl_npcs:
                    dx = bx - cam_x; dy = by - cfg["y"]
                    xc = cos_c * dx - sin_c * dy  # 相机前方距离
                    yc = sin_c * dx + cos_c * dy  # 侧向距离
                    if xc > 0.5:  # 在相机前方
                        angle = math.atan2(abs(yc), xc)
                        if angle < half_fov:
                            result[direction].append((name, d, wx, wy))
        except Exception as e:
            self.get_logger().debug(f"距离查询失败: {e}")
        finally:
            if was_sync:
                try:
                    settings.synchronous_mode = True
                    world.apply_settings(settings)
                except Exception:
                    pass
        return result

    def save_current_frame(self):
        # 检查数据完整性——sem可用则继续，仅cam缺失不阻断
        cam_missing = [d for d in CAMERAS if self.latest_cams[d] is None]
        if cam_missing:
            self.get_logger().warn(f"相机缺失{cam_missing[:4]}，用语义图回退")
            for d in cam_missing:
                if self.latest_segs.get(d) is not None:
                    self.latest_cams[d] = self.latest_segs[d]
        if all(self.latest_cams[d] is None for d in CAMERAS) and all(self.latest_segs.get(d) is None for d in CAMERAS):
            self.get_logger().warn("既无相机也无语义数据，跳过")
            return

        # 以任意可用消息的时间戳为基准
        ref = (self.latest_cams.get("FRONT") or self.latest_segs.get("FRONT")
               or list(self.latest_segs.values())[0] if any(self.latest_segs.values()) else None)
        if ref is None:
            return
        stamp = ref.header.stamp
        ts_str = f"{stamp.sec}_{stamp.nanosec:09d}"
        ts_ns = stamp.sec * 1e9 + stamp.nanosec

        # ---- 帧间时间差测量 ----
        time_diffs = {}
        # 6路相机间时间差 (vs FRONT)
        cam_ts = {}
        for direction in CAMERAS:
            if self.latest_cams[direction] is None:
                continue
            st = self.latest_cams[direction].header.stamp
            cam_ts[direction] = st.sec + st.nanosec * 1e-9
        for direction in CAMERAS:
            if direction != "FRONT" and direction in cam_ts and "FRONT" in cam_ts:
                diff_ms = (cam_ts[direction] - cam_ts["FRONT"]) * 1000.0
                time_diffs[f"cam_{direction}_vs_FRONT"] = diff_ms

        # 语义分割 vs 相机时间差 (同方向)
        for direction in CAMERAS:
            if self.latest_segs[direction] is not None and direction in cam_ts:
                seg_st = self.latest_segs[direction].header.stamp
                seg_ts = seg_st.sec + seg_st.nanosec * 1e-9
                diff_ms = (seg_ts - cam_ts[direction]) * 1000.0
                time_diffs[f"seg_{direction}_vs_cam"] = diff_ms

        # LiDAR点云 vs FRONT相机时间差（FRONT可能缺失）
        pcd_diff_ms = 0.0
        ref_cam = cam_ts.get("FRONT", cam_ts.get(next(iter(cam_ts), None))) if cam_ts else None
        if self.latest_pcd is not None and ref_cam is not None:
            pcd_st = self.latest_pcd.header.stamp
            pcd_ts = pcd_st.sec + pcd_st.nanosec * 1e-9
            pcd_diff_ms = (pcd_ts - ref_cam) * 1000.0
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

        # ---- 目标距离查询 ----
        dist_data = self._query_distances()
        # ---- 目标距离查询结束 ----

        saved_count = 0

        # ── 保存毫米波雷达 ──
        radar_dir = self.base_dir / "radar"
        radar_dir.mkdir(parents=True, exist_ok=True)
        for rt, rmsg in self.latest_radars.items():
            if rmsg is not None:
                radar_name = rt.replace("/sensing/radar/", "").replace("/raw", "").replace("/", "_")
                self._save_pcd(rmsg, radar_dir / f"radar_{radar_name}_{ts_str}.pcd")

        # ── 保存6方向数据 ──
        for direction in CAMERAS:
            dname = DIR_NAMES[direction]
            folder = self.base_dir / dname

            # 保存原始相机图像（仅当cam≠sem回退时）
            cam_msg = self.latest_cams.get(direction)
            sem_msg = self.latest_segs.get(direction)
            if cam_msg is not None and cam_msg is not sem_msg:
                cam_img = self.bridge.imgmsg_to_cv2(cam_msg, "bgr8")
                cv2.imwrite(str(folder / f"cam_{ts_str}.png"), cam_img)

            # 保存LiDAR点云（可选）
            if self.latest_pcd is not None:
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

            # 目标距离日志 (从检测话题提取)
            dets = dist_data.get(direction, [])
            if dets:
                log_path = folder / f"distances_{ts_str}.txt"
                lines = [f"# {direction} 方向识别的目标距离 (base_link坐标系)", f"# 时间戳: {ts_str}"]
                lines.append(f"{'类别':<12} {'距离':>8} {'x_bl':>8} {'y_bl':>8}")
                lines.append("-" * 40)
                for label, d, px, py in sorted(dets, key=lambda x: x[1]):
                    lines.append(f"  {label:<10} {d:>8.1f}m {px:>8.1f} {py:>8.1f}")
                log_path.write_text("\n".join(lines))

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
