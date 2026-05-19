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
        self.last_painted_frame = None
        self.results = []  # 每帧: {detections, ground_truth, frame_id}

        # 订阅检测结果（尝试painted_objects → centerpoint → clustering）
        det_topic = "/perception/object_recognition/detection/painted_objects"
        self.create_subscription(
            DetectedObjects, det_topic, self._on_detection, 10)
        # 同时订阅centerpoint作为fallback
        self.create_subscription(
            DetectedObjects,
            "/perception/object_recognition/detection/centerpoint/objects",
            self._on_detection_centerpoint, 10)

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

    def _on_pcd(self, msg):
        self.latest_pcd = msg

    def _on_detection_centerpoint(self, msg):
        """CenterPoint检测结果作为fallback"""
        if self.start_time is not None and time.time() - self.start_time > self.eval_duration:
            return
        # 仅在没有painted_objects数据时使用centerpoint
        if hasattr(self, 'last_painted_frame') and self.last_painted_frame is not None:
            return
        self._on_detection(msg)

    def _on_detection(self, msg):
        if self.start_time is None:
            self.start_time = time.time()

        elapsed = time.time() - self.start_time
        if elapsed > self.eval_duration:
            return

        # 提取检测结果
        detections = []
        for obj in msg.objects:
            detections.append({
                "center": (obj.kinematics.pose_with_covariance.pose.position.x,
                          obj.kinematics.pose_with_covariance.pose.position.y,
                          obj.kinematics.pose_with_covariance.pose.position.z),
                "size": (obj.shape.dimensions.x,
                        obj.shape.dimensions.y,
                        obj.shape.dimensions.z),
                "yaw": self._quat_to_yaw(obj.kinematics.pose_with_covariance.pose.orientation),
                "label": obj.classification[0].label if obj.classification else 0,
                "confidence": obj.existence_probability,
            })

        # 提取CARLA真值
        gt = self._get_carla_ground_truth()

        self.results.append({
            "frame_id": elapsed,
            "detections": detections,
            "ground_truth": gt,
        })

        if len(self.results) % 10 == 0:
            self.get_logger().info(
                f"已评估 {len(self.results)} 帧 ({elapsed:.1f}s/{self.eval_duration}s)")

    def _quat_to_yaw(self, q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    def _get_carla_ground_truth(self):
        """从CARLA获取所有交通参与者的真值"""
        gt = []
        try:
            actors = self.world.get_actors()
            for actor in actors:
                if "vehicle" not in actor.type_id and "walker" not in actor.type_id:
                    continue
                if actor.attributes.get("role_name") in ("hero", "ego", "rviz"):
                    continue

                bb = actor.bounding_box
                loc = actor.get_location()
                transform = actor.get_transform()

                # 确定类别
                if "vehicle" in actor.type_id:
                    label = 1  # car
                    if "truck" in actor.type_id or "carlamotors" in actor.type_id:
                        label = 2
                    elif "bus" in actor.type_id:
                        label = 3
                    elif "motorcycle" in actor.type_id:
                        label = 5
                    elif "bicycle" in actor.type_id or "bike" in actor.type_id:
                        label = 6
                elif "walker" in actor.type_id:
                    label = 7  # pedestrian

                gt.append({
                    "center": (loc.x, loc.y, loc.z + bb.extent.z),
                    "size": (bb.extent.x * 2, bb.extent.y * 2, bb.extent.z * 2),
                    "yaw": math.radians(transform.rotation.yaw),
                    "label": label,
                })
        except Exception:
            pass
        return gt


def compute_3d_iou(det, gt):
    """BEV平面上的3D IoU（仅X-Y平面，简化版）"""
    # 将中心+尺寸+偏航转为4个角点
    def get_corners(cx, cy, sx, sy, yaw):
        corners = np.array([
            [-sx / 2, -sy / 2],
            [sx / 2, -sy / 2],
            [sx / 2, sy / 2],
            [-sx / 2, sy / 2],
        ])
        c, s = np.cos(yaw), np.sin(yaw)
        R = np.array([[c, -s], [s, c]])
        corners = np.dot(corners, R.T) + np.array([cx, cy])
        return corners

    det_corners = get_corners(det["center"][0], det["center"][1],
                               det["size"][0], det["size"][1], det["yaw"])
    gt_corners = get_corners(gt["center"][0], gt["center"][1],
                              gt["size"][0], gt["size"][1], gt["yaw"])

    # 使用shapely（若可用）或简化方法计算IoU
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
        # 简化：用中心距离近似
        dx = det["center"][0] - gt["center"][0]
        dy = det["center"][1] - gt["center"][1]
        dist = math.sqrt(dx * dx + dy * dy)
        size = max(det["size"][0], det["size"][1]) / 2
        return max(0.0, 1.0 - dist / (size + 0.1))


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
                if det["label"] != gt["label"]:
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
        quality = "较差 ✗"
    print(f"  检测质量: {quality}")
    print("=" * 70 + "\n")


def main():
    parser = argparse.ArgumentParser(description="3D目标检测精度评估")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--duration", type=int, default=30,
                       help="评估持续时间（秒，默认30）")
    parser.add_argument("--iou", type=float, default=0.3,
                       help="BEV IoU匹配阈值（默认0.3）")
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
