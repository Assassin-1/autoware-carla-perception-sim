#!/usr/bin/env python3
"""
自动导出3帧数据（无需交互）。

数据来源策略（保证Pipeline参与度可追溯）:
  - 目标检测: 优先从ROS2话题 /perception/object_recognition/detection/objects
              (CenterPoint + PointPainting + 语义一致性检查 完整链路)
              若Pipeline无输出则回退到CARLA API，LOG中明确标注
  - 相机图像: /sensing/camera/CAM_{DIR}/image_raw (semantic_segmentation_node发布)
  - 语义分割: /perception/semantic_segmentation/{DIR}/image (semantic_segmentation_node发布)
  - 雷达点云: /sensing/radar/{NAME}/raw (semantic_segmentation_node发布)

Pipeline参与证明:
  - LOG文件头部包含: 检测数据来源话题、Pipeline节点链路、检测帧时间戳
  - 若使用CARLA回退: LOG头部显式标注 "⚠ 数据来源: CARLA API真值(非Pipeline)"
"""
import rclpy, cv2, numpy as np, math, time
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from cv_bridge import CvBridge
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
    "FRONT": "前视_FRONT", "FRONT_LEFT": "左前_FRONT_LEFT",
    "FRONT_RIGHT": "右前_FRONT_RIGHT", "BACK": "后视_BACK",
    "BACK_LEFT": "左后_BACK_LEFT", "BACK_RIGHT": "右后_BACK_RIGHT",
}

WHEELBASE_HALF = 1.425
CAMERA_CONFIGS = {
    "FRONT":       {"x": 2.225, "y":  0.000, "yaw":    0.0, "fov": 70.0},
    "FRONT_LEFT":  {"x": 1.695, "y": -0.550, "yaw":  -55.0, "fov": 70.0},
    "FRONT_RIGHT": {"x": 1.695, "y":  0.550, "yaw":   55.0, "fov": 70.0},
    "BACK":        {"x":-0.575, "y":  0.000, "yaw":  180.0, "fov":110.0},
    "BACK_LEFT":   {"x": 1.105, "y": -0.550, "yaw": -110.0, "fov": 70.0},
    "BACK_RIGHT":  {"x": 1.105, "y":  0.550, "yaw":  110.0, "fov": 70.0},
}

# Pipeline检测话题列表（按优先级，订阅到就用，不要求全部）
DETECTION_TOPICS = [
    "/perception/object_recognition/detection/objects",
    "/perception/object_recognition/detection/centerpoint/objects",
    "/perception/object_recognition/detection/centerpoint/objects_before_filter",
]

LABEL_MAP = {0:"unknown", 1:"car", 2:"truck", 3:"bus", 4:"trailer",
             5:"motorcycle", 6:"bicycle", 7:"pedestrian", 8:"animal"}


class AutoExporter(Node):
    def __init__(self):
        super().__init__("auto_exporter")
        self.bridge = CvBridge()
        self.latest_cam = {}
        self.latest_seg_color = {}
        self.latest_seg_raw = {}
        self.latest_radar = {}
        self.latest_flat_seg = None
        self.latest_flat_raw = None

        # Pipeline检测结果缓存
        self.latest_detections = None       # 最新DetectedObjects消息
        self.detection_topic_used = None     # 实际收到数据的话题
        self.detection_timestamp = None      # 检测结果的时间戳

        self.base_dir = Path.home() / "synced_output"
        self.base_dir.mkdir(parents=True, exist_ok=True)
        for dname in DIR_NAMES.values():
            (self.base_dir / dname).mkdir(parents=True, exist_ok=True)
        (self.base_dir / "radar").mkdir(parents=True, exist_ok=True)

        # Camera subscription
        cam_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE, depth=5)
        for d, topic in CAMERAS.items():
            self.create_subscription(Image, topic, lambda m, d=d: self._on_cam(m, d), cam_qos)

        # Semantic segmentation subscription
        for d in CAMERAS:
            self.create_subscription(Image, f"/perception/semantic_segmentation/{d}/image",
                                     lambda m, d=d: self._on_seg_color(m, d), 10)
            self.create_subscription(Image, f"/perception/semantic_segmentation/{d}/raw",
                                     lambda m, d=d: self._on_seg_raw(m, d), 10)
        self.create_subscription(Image, "/perception/semantic_segmentation/image",
                                 self._on_flat_seg, 10)

        # Radar subscription
        radar_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE, depth=5)
        for rt in ("/sensing/radar/front/raw", "/sensing/radar/front_left/raw",
                    "/sensing/radar/front_right/raw"):
            self.create_subscription(PointCloud2, rt, lambda m, t=rt: self._on_radar(m, t), radar_qos)

        # ★ Pipeline检测结果订阅（核心：保证Pipeline参与度）
        try:
            from autoware_perception_msgs.msg import DetectedObjects
            det_qos = rclpy.qos.QoSProfile(
                reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
                durability=rclpy.qos.DurabilityPolicy.VOLATILE, depth=5)
            for topic in DETECTION_TOPICS:
                self.create_subscription(
                    DetectedObjects, topic,
                    lambda msg, t=topic: self._on_detections(msg, t),
                    det_qos)
            self.get_logger().info(f"Pipeline检测话题订阅就绪 ({len(DETECTION_TOPICS)}个)")
        except ImportError:
            self.get_logger().warn("autoware_perception_msgs不可用，检测数据将回退到CARLA API")

        self.get_logger().info("订阅就绪，等待数据...")

    # ── 传感器回调 ──
    def _on_cam(self, msg, d): self.latest_cam[d] = msg
    def _on_seg_color(self, msg, d): self.latest_seg_color[d] = msg
    def _on_seg_raw(self, msg, d): self.latest_seg_raw[d] = msg
    def _on_flat_seg(self, msg): self.latest_flat_seg = msg
    def _on_radar(self, msg, t):
        name = t.replace("/sensing/radar/","").replace("/raw","")
        self.latest_radar[name] = msg

    def _on_detections(self, msg, topic):
        """★ Pipeline检测结果回调 — 这是Pipeline参与的核心证据"""
        self.latest_detections = msg
        self.detection_topic_used = topic
        if msg.objects:
            self.detection_timestamp = msg.objects[0].kinematics.pose_with_covariance.pose.position

    # ── 距离查询 ──
    def _query_detections(self):
        """
        获取目标数据。优先级:
          1. Pipeline ROS2检测结果 (CenterPoint → PointPainting → 语义一致性检查)
          2. CARLA API真值 (回退，LOG中标注来源)
        """
        # ── 优先: Pipeline检测结果 ──
        pipeline_result = self._query_pipeline()
        has_pipeline_data = any(len(v) > 0 for v in pipeline_result.values())

        if has_pipeline_data:
            self.get_logger().info(
                f"使用Pipeline检测数据 (来源: {self.detection_topic_used})")
            return pipeline_result, "pipeline"

        # ── 回退: CARLA API ──
        self.get_logger().warn(
            "Pipeline无检测输出——回退到CARLA API真值 (非Pipeline数据)")
        return self._query_carla(), "carla_fallback"

    def _query_pipeline(self):
        """从Pipeline ROS2检测话题提取目标（含FOV可见性判定）"""
        result = {d: [] for d in CAMERAS}
        if self.latest_detections is None or not self.latest_detections.objects:
            return result

        for obj in self.latest_detections.objects:
            px = obj.kinematics.pose_with_covariance.pose.position.x
            py = obj.kinematics.pose_with_covariance.pose.position.y
            pz = obj.kinematics.pose_with_covariance.pose.position.z
            d = math.sqrt(px*px + py*py)
            # 类别
            label = "unknown"
            conf = 0.0
            if obj.classification:
                best = max(obj.classification, key=lambda c: c.probability)
                label = LABEL_MAP.get(best.label, "unknown")
                conf = best.probability
            # FOV可见性判定 (base_link坐标)
            vis = self._visible_cameras_in_bl(px, py)
            primary = vis[0] if vis else "other"
            for direction in CAMERAS:
                result[direction].append((label, d, px, py, primary, vis, conf))
        return result

    def _query_carla(self):
        """CARLA API直接查询NPC世界坐标（回退数据源，非Pipeline）"""
        result = {d: [] for d in CAMERAS}
        try:
            import carla
            client = carla.Client("localhost", 2000)
            client.set_timeout(10.0)
            time.sleep(0.1)
            world = client.get_world()
            s = world.get_settings(); was = s.synchronous_mode
            if was: s.synchronous_mode = False; world.apply_settings(s); time.sleep(0.3)
            ego = None
            for a in world.get_actors():
                if "vehicle" in a.type_id and a.attributes.get("role_name","") in ("ego_vehicle","hero"):
                    ego = a; break
            if ego is None:
                if was: s.synchronous_mode = True; world.apply_settings(s)
                return result
            et = ego.get_transform(); el = et.location
            eyaw = math.radians(et.rotation.yaw)
            npcs = []
            for a in world.get_actors():
                if "vehicle" in a.type_id and "traffic" in a.attributes.get("role_name",""):
                    loc = a.get_transform().location
                    d = math.sqrt((loc.x-el.x)**2 + (loc.y-el.y)**2)
                    name = a.type_id.split(".")[-1][:12]
                    vis = self._visible_cameras(loc.x, loc.y, loc.z, el, eyaw)
                    npcs.append((name, d, loc.x, loc.y, vis))
            if was: s.synchronous_mode = True; world.apply_settings(s)
            for d in CAMERAS:
                for name, dist, wx, wy, vis in npcs:
                    primary = vis[0] if vis else "other"
                    result[d].append((name, dist, wx, wy, primary, vis, 0.0))
        except Exception as e:
            self.get_logger().warn(f"CARLA query failed: {e}")
        return result

    def _visible_cameras(self, wx, wy, wz, ego_loc, ego_yaw):
        """世界坐标 → 可见相机列表"""
        cos_e, sin_e = math.cos(-ego_yaw), math.sin(-ego_yaw)
        bx = cos_e*(wx-ego_loc.x) - sin_e*(wy-ego_loc.y)
        by = sin_e*(wx-ego_loc.x) + cos_e*(wy-ego_loc.y)
        return self._visible_cameras_in_bl(bx, by)

    def _visible_cameras_in_bl(self, bx, by):
        """base_link坐标 → 可见相机列表"""
        visible = []
        for d, cfg in CAMERA_CONFIGS.items():
            cx = cfg["x"] - WHEELBASE_HALF; cy = cfg["y"]
            yr = math.radians(cfg["yaw"])
            cos_c, sin_c = math.cos(-yr), math.sin(-yr)
            dx = bx - cx; dy = by - cy
            xc = cos_c*dx - sin_c*dy; yc = sin_c*dx + cos_c*dy
            if xc > 0.5:
                ang = math.atan2(abs(yc), xc)
                if ang < math.radians(cfg["fov"]/2.0):
                    visible.append((xc, d))
        visible.sort()
        return [v[1] for v in visible]

    # ── PCD保存 ──
    def _save_pcd(self, msg, path):
        dtype_list = []
        for f in msg.fields:
            if f.name in ('x','y','z','intensity'):
                dtype_list.append((f.name, '<f4'))
        if not dtype_list:
            dtype_list = [('x','<f4'),('y','<f4'),('z','<f4')]
        data = np.frombuffer(msg.data, dtype=np.dtype(dtype_list))
        has_i = 'intensity' in data.dtype.names
        n = len(data)
        with open(path, 'w') as f:
            f.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n")
            f.write(f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA ascii\n")
            for row in data:
                i = float(row['intensity']) if has_i else 0.0
                f.write(f"{row['x']:.6f} {row['y']:.6f} {row['z']:.6f} {i:.6f}\n")

    # ── 帧保存 ──
    def save_frame(self):
        ts_ns = self.get_clock().now().nanoseconds
        ts_str = f"{int(time.time())}"

        # ★ 获取检测数据 + 数据来源标记
        dist_data, data_source = self._query_detections()
        pipeline_topic = self.detection_topic_used or "(无Pipeline数据)"
        det_count = len(self.latest_detections.objects) if self.latest_detections else 0

        cam_count = sum(1 for d in CAMERAS if self.latest_cam.get(d) is not None)
        seg_count = sum(1 for d in CAMERAS if self.latest_seg_color.get(d) is not None)
        rad_count = len(self.latest_radar)
        self.get_logger().info(
            f"Frame: cam={cam_count}/6 seg={seg_count}/6 radar={rad_count} "
            f"det={det_count} [{data_source}]")

        for d in CAMERAS:
            folder = self.base_dir / DIR_NAMES[d]

            # Camera
            if self.latest_cam.get(d):
                img = self.bridge.imgmsg_to_cv2(self.latest_cam[d], "bgr8")
                cv2.imwrite(str(folder / f"cam_{ts_str}.png"), img)

            # Semantic
            seg = self.latest_seg_color.get(d) or self.latest_flat_seg
            if seg:
                img = self.bridge.imgmsg_to_cv2(seg, "bgr8")
                cv2.imwrite(str(folder / f"seg_{ts_str}.png"), img)

            # ★ 距离LOG — 含数据来源证明
            dets = dist_data.get(d, [])
            log_path = folder / f"distances_{ts_str}.txt"
            lines = self._build_log_header(d, ts_str, data_source, pipeline_topic, det_count, dets)
            log_path.write_text("\n".join(lines))

        # Radar PCD
        radar_dir = self.base_dir / "radar"
        for name, rmsg in self.latest_radar.items():
            try:
                self._save_pcd(rmsg, radar_dir / f"radar_{name}_{ts_str}.pcd")
            except Exception:
                pass

        self.get_logger().info(f"Frame {ts_str} saved [source: {data_source}]")

    def _build_log_header(self, direction, ts_str, data_source, pipeline_topic, det_count, dets):
        """构建含Pipeline参与证明的LOG文件内容"""
        lines = []
        lines.append(f"# ============================================================")
        lines.append(f"# {direction} 方向 — 目标检测结果")
        lines.append(f"# 导出时间戳: {ts_str}")
        lines.append(f"# ----------------------------------------------------------")

        if data_source == "pipeline":
            lines.append(f"# ✅ 数据来源: PIPELINE检测")
            lines.append(f"#    ROS2话题: {pipeline_topic}")
            lines.append(f"#    Pipeline链路: CARLA传感器 → semantic_segmentation_node")
            lines.append(f"#                   → point_painting_fusion_node (语义着色)")
            lines.append(f"#                   → CenterPoint (3D检测)")
            lines.append(f"#                   → semantic_consistency_checker_node (语义验证)")
            lines.append(f"#    本帧检测目标数: {det_count}")
            lines.append(f"# ============================================================")
            lines.append(f"  {'类别':<12} {'距离':>8} {'x_bl':>8} {'y_bl':>8}  {'置信度':>8}  {'识别相机':<24}")
            lines.append(f"  " + "-" * 75)
            for item in sorted(dets, key=lambda x: x[1]):
                label, dd, px, py, primary, vis, conf = item
                vstr = "/".join(vis) if vis else "无"
                lines.append(f"  {label:<10} {dd:>8.1f}m {px:>8.1f} {py:>8.1f}  {conf:>7.2f}  {vstr:<24}")
        else:
            lines.append(f"# ⚠ 数据来源: CARLA API 真值 (非Pipeline输出)")
            lines.append(f"#    原因: Pipeline检测话题 ({pipeline_topic}) 无数据")
            lines.append(f"#    以下数据为CARLA仿真引擎直接查询的NPC世界坐标")
            lines.append(f"#    仅供传感器覆盖验证参考，不代表Pipeline检测性能")
            lines.append(f"# ============================================================")
            lines.append(f"  {'名称':<16} {'距离':>8} {'x_w':>8} {'y_w':>8}  {'识别相机':<24}")
            lines.append(f"  " + "-" * 65)
            for item in sorted(dets, key=lambda x: x[1]):
                name, dd, px, py, primary, vis, _ = item
                vstr = "/".join(vis) if vis else "无"
                lines.append(f"  {name:<14} {dd:>8.1f}m {px:>8.1f} {py:>8.1f}  {vstr:<24}")
        return lines


def main():
    rclpy.init()
    node = AutoExporter()
    # 等待数据收集 (DDS discovery + 话题数据到达)
    deadline = time.time() + 30
    while time.time() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.5)
        cam_count = sum(1 for d in CAMERAS if node.latest_cam.get(d) is not None)
        if cam_count >= 3:
            # Show pipeline status
            has_det = node.latest_detections is not None and len(node.latest_detections.objects) > 0
            node.get_logger().info(
                f"已收到{cam_count}/6路相机数据, "
                f"Pipeline检测: {'有数据('+str(len(node.latest_detections.objects))+'目标)' if has_det else '无数据'}")
            break

    # 保存3帧
    for i in range(3):
        node.get_logger().info(f"=== 保存第{i+1}帧 ===")
        node.save_frame()
        t0 = time.time()
        while time.time() - t0 < 3 and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)

    # 输出总结
    node.get_logger().info("导出完成")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
