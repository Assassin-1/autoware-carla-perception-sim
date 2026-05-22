#!/usr/bin/env python3
"""
3D目标检测精度评估工具 — 将检测结果与CARLA真值对比，计算mAP/Precision/Recall。

用法:
  python3 eval_detection.py [--host 127.0.0.1] [--duration 30] [--output report.json]
"""

import argparse
import json
import math
import sys
import time
from collections import defaultdict
from pathlib import Path

import numpy as np

try:
    import carla
except ImportError:
    print("carla Python API 未安装: pip3 install carla==0.9.16")
    sys.exit(1)

import rclpy
from rclpy.node import Node
from autoware_perception_msgs.msg import DetectedObjects, DetectedObject
from sensor_msgs.msg import PointCloud2

# 类别映射
CLASS_NAMES = {0: "unknown", 1: "car", 2: "truck", 3: "bus", 5: "motorcycle",
               6: "bicycle", 7: "pedestrian"}


class DetectionEvaluator(Node):
    def __init__(self, host, port, eval_duration):
        super().__init__("detection_evaluator")
        self.carla_client = carla.Client(host, port)
        self.carla_client.set_timeout(10)
        self.world = self.carla_client.get_world()
        self.eval_duration = eval_duration
        self.start_time = None
        self.results = []  # 每帧: {detections, ground_truth, frame_id}

        # 自动发现检测话题（优先），手动列表作为fallback
        det_topics = self._discover_detection_topics()
        if not det_topics:
            det_topics = [
                "/perception/object_recognition/detection/painted_objects",
                "/perception/object_recognition/detection/centerpoint/objects",
                "/perception/object_recognition/detection/clustering/objects",
            ]
        self.get_logger().info(f"检测话题: {', '.join(det_topics)}")
        dt_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE, depth=10)
        for t in det_topics:
            self.create_subscription(DetectedObjects, t, self._on_detection, dt_qos)

        # 订阅LiDAR（匹配BEST_EFFORT QoS）
        lidar_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE, depth=1)
        self.latest_pcd = None
        self.create_subscription(
            PointCloud2,
            "/sensing/lidar/concatenated/pointcloud",
            self._on_pcd, lidar_qos)

        self.get_logger().info(f"评估器已就绪，将持续{self.eval_duration}秒")

    def _discover_detection_topics(self):
        """通过 ros2 topic list 自动发现检测话题"""
        import subprocess
        try:
            result = subprocess.run(
                ["ros2", "topic", "list"], capture_output=True, text=True, timeout=5)
            topics = result.stdout.strip().split("\n")
            pattern = "/perception/object_recognition/detection/"
            return sorted([t for t in topics if pattern in t and "/objects" in t
                           and "/validation" not in t and "/debug" not in t
                           and "/feature" not in t and t.endswith("/objects")])
        except Exception:
            return []

    def _on_pcd(self, msg):
        self.latest_pcd = msg

    def _base_link_to_world(self, x, y, z, ego_tf):
        """将base_link坐标转换到世界坐标"""
        ex, ey, ez, eyaw = ego_tf
        cos_y, sin_y = math.cos(eyaw), math.sin(eyaw)
        vx, vy, vz = x - 1.425, y, z
        wx = cos_y * vx - sin_y * vy + ex
        wy = sin_y * vx + cos_y * vy + ey
        wz = vz + ez
        return (wx, wy, wz)

    def _on_detection(self, msg):
        if self.start_time is None:
            self.start_time = time.time()

        elapsed = time.time() - self.start_time
        if elapsed > self.eval_duration:
            return

        # 先提取CARLA真值（含ego位姿用于坐标变换）
        gt, ego_tf = self._get_carla_ground_truth()

        # 提取检测结果并转换到世界坐标
        detections = []
        self._last_det_raw = None  # 用于诊断
        for obj in msg.objects:
            dx = obj.kinematics.pose_with_covariance.pose.position.x
            dy = obj.kinematics.pose_with_covariance.pose.position.y
            dz = obj.kinematics.pose_with_covariance.pose.position.z
            dyaw = self._quat_to_yaw(obj.kinematics.pose_with_covariance.pose.orientation)
            # 坐标变换：base_link → world
            if ego_tf:
                wx, wy, wz = self._base_link_to_world(dx, dy, dz, ego_tf)
                dyaw = dyaw + ego_tf[3]
                if self._last_det_raw is None:
                    self._last_det_raw = (dx, dy, dz, wx, wy, wz)
            else:
                wx, wy, wz = dx, dy, dz

            detections.append({
                "center": (wx, wy, wz),
                "size": (obj.shape.dimensions.x,
                        obj.shape.dimensions.y,
                        obj.shape.dimensions.z),
                "yaw": dyaw,
                "label": obj.classification[0].label if obj.classification else 0,
                "confidence": obj.existence_probability,
            })

        self.results.append({
            "frame_id": elapsed,
            "detections": detections,
            "ground_truth": gt,
        })

        if len(self.results) % 5 == 0:
            gt_count = self._last_gt_count if hasattr(self, "_last_gt_count") else 0
            skipped = self._last_gt_skipped if hasattr(self, "_last_gt_skipped") else {}
            tf_ok = "✓" if ego_tf else "✗"
            self.get_logger().info(
                f"已评估 {len(self.results)} 帧 ({elapsed:.1f}s/{self.eval_duration}s) "
                f"GT={gt_count} TF={tf_ok} (过滤: {skipped})")
            # 输出第一帧的坐标诊断
            if len(self.results) == 5 and detections and gt:
                d0 = detections[0]
                self.get_logger().info(
                    f"样本检测#1: world=({d0['center'][0]:.1f},{d0['center'][1]:.1f}) "
                    f"size=({d0['size'][0]:.1f}x{d0['size'][1]:.1f}) label={d0['label']}")
                if len(gt) > 0:
                    # 找最近GT
                    best_d = float('inf')
                    best_gt = None
                    for g in gt:
                        dist = math.sqrt((d0['center'][0]-g['center'][0])**2 +
                                        (d0['center'][1]-g['center'][1])**2)
                        if dist < best_d:
                            best_d = dist
                            best_gt = g
                    if best_gt:
                        self.get_logger().info(
                            f"  最近GT: world=({best_gt['center'][0]:.1f},{best_gt['center'][1]:.1f}) "
                            f"dist={best_d:.1f}m label={best_gt['label']} type={best_gt.get('type_id','?')}")
                if ego_tf:
                    self.get_logger().info(
                        f"  Ego位姿: world=({ego_tf[0]:.1f},{ego_tf[1]:.1f}) yaw={math.degrees(ego_tf[3]):.1f}°")
                if hasattr(self, '_last_det_raw') and self._last_det_raw:
                    bx, by, bz, wx, wy, wz = self._last_det_raw
                    self.get_logger().info(
                        f"  检测base_link=({bx:.1f},{by:.1f},{bz:.1f}) → world=({wx:.1f},{wy:.1f},{wz:.1f})")

    def _quat_to_yaw(self, q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    def _get_carla_ground_truth(self):
        """从CARLA获取所有交通参与者的真值+ego车辆位姿"""
        gt = []
        ego_tf = None
        was_sync = False
        orig_fixed_delta = 0.05
        try:
            settings = self.world.get_settings()
            was_sync = settings.synchronous_mode
            orig_fixed_delta = settings.fixed_delta_seconds
            if was_sync:
                settings.synchronous_mode = False
                self.world.apply_settings(settings)
                time.sleep(0.5)  # 等待carla_interface的tick周期使设置生效
        except Exception:
            pass

        try:
            actors = self.world.get_actors()
            skipped = {"hero": 0, "static": 0, "no_role": 0, "other": 0}
            for actor in actors:
                tid = actor.type_id
                role = actor.attributes.get("role_name", "")
                # 跳过ego车辆，但提取hero位姿用于坐标变换
                if role in ("hero", "ego", "rviz", "ego_vehicle"):
                    if role in ("hero", "ego_vehicle") and ego_tf is None:
                        t = actor.get_transform()
                        ego_tf = (t.location.x, t.location.y, t.location.z,
                                  math.radians(t.rotation.yaw))
                    skipped["hero"] += 1
                    continue
                # 跳过传感器、控制器、spectator、静态道具、交通设施
                if tid.startswith(("sensor.", "controller.", "spectator",
                                  "static.", "traffic.")):
                    skipped["static"] += 1
                    continue
                # 地图自带停放车辆/行人没有role_name，跳过
                if role == "" and not tid.startswith("walker.pedestrian"):
                    skipped["no_role"] += 1
                    continue
                # 行人：仅统计有role_name的（由spawn_traffic生成的NPC）
                if tid.startswith("walker.pedestrian") and role == "":
                    skipped["no_role"] += 1
                    continue

                if tid.startswith("vehicle."):
                    if any(x in tid for x in ("truck", "carlamotors", "firetruck")):
                        label = 2
                    elif "bus" in tid:
                        label = 3
                    elif any(x in tid for x in ("motorcycle", "harley",
                              "yamaha", "vespa", "kawasaki", "bmwgrandtourer")):
                        label = 5
                    elif any(x in tid for x in ("diamondback", "bh", "gazelle",
                              "crossbike", "bicycle")):
                        label = 6
                    else:
                        label = 1  # car
                elif tid.startswith("walker.pedestrian"):
                    label = 7
                else:
                    skipped["other"] += 1
                    continue

                bb = actor.bounding_box
                loc = actor.get_location()
                t = actor.get_transform()
                # bounding_box.location是actor位置到包围盒中心的偏移
                cx = loc.x + bb.location.x
                cy = loc.y + bb.location.y
                cz = loc.z + bb.location.z
                gt.append({
                    "center": (cx, cy, cz),
                    "size": (bb.extent.x * 2, bb.extent.y * 2, bb.extent.z * 2),
                    "yaw": math.radians(t.rotation.yaw),
                    "label": label,
                    "type_id": tid,
                    "role": role,
                })
            self._last_gt_skipped = skipped
            self._last_gt_count = len(gt)
            self._last_ego_tf = ego_tf
        except Exception as e:
            self.get_logger().warn(f"获取真值失败: {e}")
            gt = []
            self._last_ego_tf = None

        if was_sync:
            try:
                settings.synchronous_mode = True
                settings.fixed_delta_seconds = orig_fixed_delta
                self.world.apply_settings(settings)
            except Exception:
                pass
        return gt, self._last_ego_tf



def compute_3d_iou(det, gt):
    """BEV平面上计算3D IoU"""
    def get_corners(cx, cy, sx, sy, yaw):
        corners = np.array([
            [-sx/2, -sy/2], [sx/2, -sy/2], [sx/2, sy/2], [-sx/2, sy/2],
        ])
        c, s = np.cos(yaw), np.sin(yaw)
        R = np.array([[c, -s], [s, c]])
        return np.dot(corners, R.T) + np.array([cx, cy])

    det_corners = get_corners(det["center"][0], det["center"][1],
                               det["size"][0], det["size"][1], det["yaw"])
    gt_corners = get_corners(gt["center"][0], gt["center"][1],
                              gt["size"][0], gt["size"][1], gt["yaw"])

    try:
        from shapely.geometry import Polygon
        det_poly = Polygon(det_corners)
        gt_poly = Polygon(gt_corners)
        if not det_poly.is_valid or not gt_poly.is_valid:
            return 0.0
        intersection = det_poly.intersection(gt_poly).area
        union = det_poly.union(gt_poly).area
        return intersection / union if union > 0 else 0.0
    except ImportError:
        dx = det["center"][0] - gt["center"][0]
        dy = det["center"][1] - gt["center"][1]
        dist = math.sqrt(dx*dx + dy*dy)
        # 用检测框和GT框的平均尺寸，至少2m用于粗匹配
        avg_size = (max(det["size"][0], det["size"][1]) +
                    max(gt["size"][0], gt["size"][1])) / 4
        match_radius = max(avg_size, 2.0)
        return max(0.0, 1.0 - dist / match_radius)


def evaluate_all(results, iou_threshold=0.5):
    """汇总所有帧的评估指标"""
    # 按类别统计
    tp_per_class = defaultdict(int)
    fp_per_class = defaultdict(int)
    fn_per_class = defaultdict(int)
    confidence_scores = defaultdict(list)
    matched_count = 0
    total_detections = 0
    total_gt = 0

    for frame in results:
        dets = frame["detections"]
        gts = frame["ground_truth"]

        total_detections += len(dets)
        total_gt += len(gts)

        # 匹配检测到真值
        matched_gt = set()
        for det in dets:
            best_iou = 0.0
            best_gt_idx = -1
            for i, gt in enumerate(gts):
                if i in matched_gt:
                    continue
                # 类别匹配：如果检测器输出unknown(0)，仅按位置匹配
                if det["label"] != 0 and gt["label"] != 0 and det["label"] != gt["label"]:
                    continue
                iou = compute_3d_iou(det, gt)
                if iou > best_iou:
                    best_iou = iou
                    best_gt_idx = i

            label = det["label"]
            confidence_scores[label].append(det["confidence"])

            if best_iou >= iou_threshold and best_gt_idx >= 0:
                tp_per_class[label] += 1
                matched_gt.add(best_gt_idx)
                matched_count += 1
            else:
                fp_per_class[label] += 1

        # 未匹配的真值 = FN
        for i, gt in enumerate(gts):
            if i not in matched_gt:
                fn_per_class[gt["label"]] += 1

    # 计算每类的precision/recall
    class_metrics = {}
    for label in CLASS_NAMES:
        tp = tp_per_class[label]
        fp = fp_per_class[label]
        fn = fn_per_class[label]
        precision = tp / (tp + fp) if (tp + fp) > 0 else 0.0
        recall = tp / (tp + fn) if (tp + fn) > 0 else 0.0
        f1 = 2 * precision * recall / (precision + recall) if (precision + recall) > 0 else 0.0
        class_metrics[label] = {
            "name": CLASS_NAMES[label],
            "tp": tp, "fp": fp, "fn": fn,
            "precision": round(precision, 4),
            "recall": round(recall, 4),
            "f1": round(f1, 4),
        }

    # 总体指标
    total_tp = sum(tp_per_class.values())
    total_fp = sum(fp_per_class.values())
    total_fn = sum(fn_per_class.values())
    overall_precision = total_tp / (total_tp + total_fp) if (total_tp + total_fp) > 0 else 0.0
    overall_recall = total_tp / (total_tp + total_fn) if (total_tp + total_fn) > 0 else 0.0
    overall_f1 = (2 * overall_precision * overall_recall /
                  (overall_precision + overall_recall) if (overall_precision + overall_recall) > 0 else 0.0)

    return {
        "total_frames": len(results),
        "total_detections": total_detections,
        "total_ground_truth": total_gt,
        "matched_detections": matched_count,
        "iou_threshold": iou_threshold,
        "overall": {
            "precision": round(overall_precision, 4),
            "recall": round(overall_recall, 4),
            "f1": round(overall_f1, 4),
        },
        "per_class": class_metrics,
        "diagnosis": {
            "avg_detections_per_frame": round(total_detections / len(results), 2)
            if results else 0,
            "avg_gt_per_frame": round(total_gt / len(results), 2) if results else 0,
            "det_label_distribution": {
                CLASS_NAMES.get(lab, str(lab)): len(scores)
                for lab, scores in confidence_scores.items()
            },
        },
    }


def print_report(metrics):
    """打印评估报告"""
    print("\n" + "=" * 70)
    print("  3D目标检测精度评估报告")
    print("=" * 70)
    print(f"  评估帧数: {metrics['total_frames']}")
    print(f"  检测总数: {metrics['total_detections']}")
    print(f"  真值总数: {metrics['total_ground_truth']}")
    print(f"  成功匹配: {metrics['matched_detections']}")
    print(f"  IoU阈值:  {metrics['iou_threshold']}")
    print("-" * 70)
    print(f"  {'类别':<12} {'Precision':>10} {'Recall':>10} {'F1':>10} {'TP':>6} {'FP':>6} {'FN':>6}")
    print("-" * 70)
    for label, m in metrics["per_class"].items():
        if m["tp"] + m["fp"] + m["fn"] == 0:
            continue
        print(f"  {m['name']:<12} {m['precision']:>10.4f} {m['recall']:>10.4f} "
              f"{m['f1']:>10.4f} {m['tp']:>6} {m['fp']:>6} {m['fn']:>6}")
    print("-" * 70)
    o = metrics["overall"]
    print(f"  {'OVERALL':<12} {o['precision']:>10.4f} {o['recall']:>10.4f} "
          f"{o['f1']:>10.4f}")
    print("=" * 70)

    # 质量评级
    if o["f1"] >= 0.7:
        quality = "良好 ✓"
    elif o["f1"] >= 0.5:
        quality = "一般 △"
    else:
        quality = "较差 ✗ — 检查: NPC数量、检测话题hz、label分布"
    print(f"  检测质量: {quality}")
    if "diagnosis" in metrics:
        d = metrics["diagnosis"]
        print(f"  平均每帧检测数: {d['avg_detections_per_frame']}")
        print(f"  检测标签分布: {d['det_label_distribution']}")
    print("=" * 70 + "\n")


def main():
    parser = argparse.ArgumentParser(description="3D目标检测精度评估")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--duration", type=int, default=30,
                       help="评估持续时间（秒，默认30）")
    parser.add_argument("--iou", type=float, default=0.1,
                       help="BEV匹配阈值（默认0.1，中心距离法下≈2m匹配半径）")
    parser.add_argument("--output", type=str, default=None,
                       help="输出JSON报告路径")
    parser.add_argument("--no-carla", action="store_true",
                       help="无CARLA模式：仅打印检测统计")
    args = parser.parse_args()

    rclpy.init()
    evaluator = DetectionEvaluator(args.host, args.port, args.duration)

    print(f"\n开始评估，将持续 {args.duration} 秒...")
    print("请确保:")
    print("  1. E2E仿真运行中（有交通参与者）")
    print("  2. PointPainting Pipeline启动")
    print(f"  3. 或运行 python3 spawn_traffic.py --cars 10 --walkers 10 生成NPC\n")

    try:
        end_time = time.time() + args.duration + 2
        while rclpy.ok() and time.time() < end_time:
            rclpy.spin_once(evaluator, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        evaluator.destroy_node()
        rclpy.shutdown()

    if len(evaluator.results) == 0:
        print("错误: 未收集到任何评估数据。请确认检测话题有数据。")
        print("  ros2 topic echo /perception/object_recognition/detection/painted_objects")
        return

    print(f"\n收集到 {len(evaluator.results)} 帧数据，开始计算...")
    metrics = evaluate_all(evaluator.results, iou_threshold=args.iou)
    print_report(metrics)

    if args.output:
        with open(args.output, "w") as f:
            json.dump(metrics, f, indent=2, ensure_ascii=False)
        print(f"报告已保存: {args.output}")


if __name__ == "__main__":
    main()
