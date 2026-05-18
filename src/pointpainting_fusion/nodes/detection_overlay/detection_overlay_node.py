#!/usr/bin/env python3
"""
3D检测框投影节点 - 将检测结果以3D框形式叠加到相机图像上。

订阅:
  /perception/object_recognition/detection/objects  (3D检测结果)
  /sensing/camera/CAM_FRONT/image_raw               (相机图像)

发布:
  /perception/detection_overlay/image                (带检测框的图像)

参数:
  camera_topic: 相机话题 (默认 /sensing/camera/CAM_FRONT/image_raw)
  detection_topic: 检测话题 (默认 /perception/object_recognition/detection/objects)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from autoware_perception_msgs.msg import DetectedObjects
from cv_bridge import CvBridge
import cv2
import numpy as np


class DetectionOverlayNode(Node):
    def __init__(self):
        super().__init__("detection_overlay_node")
        self.bridge = CvBridge()

        self.declare_parameter("camera_topic", "/sensing/camera/CAM_FRONT/image_raw")
        self.declare_parameter("detection_topic", "/perception/object_recognition/detection/objects")

        self.latest_image = None
        self.latest_objects = None
        self.camera_matrix = np.array([[960, 0, 960], [0, 960, 540], [0, 0, 1]], dtype=np.float64)

        cam_topic = self.get_parameter("camera_topic").value
        det_topic = self.get_parameter("detection_topic").value

        self.create_subscription(Image, cam_topic, self._on_image, 10)
        self.create_subscription(DetectedObjects, det_topic, self._on_detection, 10)
        self.create_subscription(CameraInfo, cam_topic.replace("image_raw", "camera_info"),
                                 self._on_camera_info, 10)
        self.pub = self.create_publisher(Image, "/perception/detection_overlay/image", 10)
        self.create_timer(0.1, self._process)

        self.colors = {
            "car": (0, 255, 0), "truck": (0, 200, 0), "bus": (0, 180, 0),
            "motorcycle": (255, 200, 0), "bicycle": (255, 150, 0),
            "pedestrian": (0, 0, 255), "unknown": (128, 128, 128),
        }
        self.get_logger().info("检测框叠加节点已就绪")

    def _on_image(self, msg): self.latest_image = msg
    def _on_detection(self, msg): self.latest_objects = msg
    def _on_camera_info(self, msg): self.camera_matrix = np.array(msg.k).reshape(3, 3)

    def _process(self):
        if self.latest_image is None or self.latest_objects is None:
            return
        try:
            img = self.bridge.imgmsg_to_cv2(self.latest_image, "bgr8")
        except Exception:
            return

        for obj in self.latest_objects.objects:
            label = "unknown"
            if obj.classification:
                best = max(obj.classification, key=lambda c: c.probability)
                label = {0: "unknown", 1: "car", 2: "truck", 3: "bus",
                         4: "trailer", 5: "motorcycle", 6: "bicycle",
                         7: "pedestrian", 8: "animal"}.get(best.label, "unknown")
            color = self.colors.get(label, (128, 128, 128))

            cx = obj.kinematics.pose_with_covariance.pose.position.x
            cy = obj.kinematics.pose_with_covariance.pose.position.y
            cz = obj.kinematics.pose_with_covariance.pose.position.z
            l, w, h = obj.shape.dimensions.x, obj.shape.dimensions.y, obj.shape.dimensions.z
            q = obj.kinematics.pose_with_covariance.pose.orientation
            yaw = np.arctan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

            cos_y, sin_y = np.cos(yaw), np.sin(yaw)
            corners_obj = np.array([
                [l/2, w/2, h/2], [l/2, -w/2, h/2], [-l/2, -w/2, h/2], [-l/2, w/2, h/2],
                [l/2, w/2, -h/2], [l/2, -w/2, -h/2], [-l/2, -w/2, -h/2], [-l/2, w/2, -h/2],
            ])
            rot = np.array([[cos_y, -sin_y, 0], [sin_y, cos_y, 0], [0, 0, 1]])
            corners_lidar = corners_obj @ rot.T + np.array([cx, cy, cz])

            corners_cam = np.zeros_like(corners_lidar)
            corners_cam[:, 0] = -corners_lidar[:, 1]
            corners_cam[:, 1] = -corners_lidar[:, 2]
            corners_cam[:, 2] = corners_lidar[:, 0]

            pts_2d = []
            for pt in corners_cam:
                if pt[2] <= 0.1:
                    break
                uv = self.camera_matrix @ (pt[:2] / pt[2])
                pts_2d.append((int(uv[0]), int(uv[1])))

            if len(pts_2d) != 8:
                continue
            pts = np.array(pts_2d, dtype=np.int32)
            edges = [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)]
            for i, j in edges:
                cv2.line(img, tuple(pts[i]), tuple(pts[j]), color, 2)

            cx_px = int(np.mean(pts[:, 0]))
            top_y = int(np.min(pts[:, 1]))
            conf = obj.classification[0].probability if obj.classification else 0.0
            text = f"{label} {conf:.2f}"
            (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            cv2.rectangle(img, (cx_px-tw//2-2, top_y-th-6), (cx_px+tw//2+2, top_y-2), color, -1)
            cv2.putText(img, text, (cx_px-tw//2, top_y-4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 1)

        out = self.bridge.cv2_to_imgmsg(img, "bgr8")
        out.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(out)


def main():
    rclpy.init()
    node = DetectionOverlayNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
