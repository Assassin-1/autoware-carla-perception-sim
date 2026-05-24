#!/usr/bin/env python3
"""
3D检测框投影节点 — 将检测结果投影到6路相机图像上。

订阅:
  /perception/object_recognition/detection/objects  (3D检测结果)
  /sensing/camera/CAM_*/image_raw                    (6路相机图像)
  /sensing/camera/CAM_*/camera_info                  (6路相机内参)

发布:
  /perception/detection_overlay/CAM_*/image           (6路带检测框的图像)

TF变换:
  base_link → <camera>/camera_optical_link (每路相机独立TF)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from autoware_perception_msgs.msg import DetectedObjects
from cv_bridge import CvBridge
import tf2_ros
import cv2
import numpy as np
import math

CAMERAS = ["CAM_FRONT", "CAM_FRONT_LEFT", "CAM_FRONT_RIGHT",
           "CAM_BACK", "CAM_BACK_LEFT", "CAM_BACK_RIGHT"]

LABEL_MAP = {0: "unknown", 1: "car", 2: "truck", 3: "bus",
             4: "trailer", 5: "motorcycle", 6: "bicycle",
             7: "pedestrian", 8: "animal"}

COLORS = {"car": (0, 255, 0), "truck": (0, 200, 0), "bus": (0, 180, 0),
          "motorcycle": (255, 200, 0), "bicycle": (255, 150, 0),
          "pedestrian": (0, 0, 255), "unknown": (128, 128, 128)}

BOX_EDGES = [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)]


class DetectionOverlayNode(Node):
    def __init__(self):
        super().__init__("detection_overlay_node")
        self.bridge = CvBridge()

        # 每相机独立存储
        self.images = {}       # cam_name → Image msg
        self.camera_matrices = {}  # cam_name → 3x3 np.array
        self.latest_objects = None

        # TF (base_link → camera optical frame)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # 订阅检测（BEST_EFFORT匹配E2E发布者QoS）
        det_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE,
            depth=1)
        det_topics = [
            "/perception/object_recognition/detection/clustering/objects",
            "/perception/object_recognition/detection/centerpoint/objects",
            "/perception/object_recognition/detection/detection_by_tracker/objects",
            "/perception/object_recognition/detection/objects",
        ]
        for t in det_topics:
            self.create_subscription(DetectedObjects, t, self._on_detection, det_qos)

        # 订阅6路相机 + 相机内参（BEST_EFFORT匹配CARLA桥接QoS）
        cam_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE,
            depth=1)
        for cam in CAMERAS:
            img_topic = f"/sensing/camera/{cam}/image_raw"
            info_topic = f"/sensing/camera/{cam}/camera_info"
            overlay_topic = f"/perception/detection_overlay/{cam}/image"

            self.create_subscription(Image, img_topic,
                                     lambda msg, c=cam: self._on_image(c, msg), cam_qos)
            self.create_subscription(CameraInfo, info_topic,
                                     lambda msg, c=cam: self._on_camera_info(c, msg), cam_qos)

            # 为每路相机创建独立发布者
            pub = self.create_publisher(Image, overlay_topic, 10)
            setattr(self, f"pub_{cam}", pub)

        # 定时处理 (10Hz)
        self.create_timer(0.1, self._process)

        self.get_logger().info(f"检测框叠加节点已就绪 ({len(CAMERAS)}路相机)")

    def _on_detection(self, msg):
        self.latest_objects = msg

    def _on_image(self, cam_name, msg):
        self.images[cam_name] = msg

    def _on_camera_info(self, cam_name, msg):
        self.camera_matrices[cam_name] = np.array(msg.k).reshape(3, 3)

    def _process(self):
        if self.latest_objects is None:
            return

        for cam in CAMERAS:
            if cam not in self.images or cam not in self.camera_matrices:
                continue
            try:
                img = self.bridge.imgmsg_to_cv2(self.images[cam], "bgr8")
            except Exception:
                continue
            self._draw_on_image(cam, img)
            out = self.bridge.cv2_to_imgmsg(img, "bgr8")
            out.header.stamp = self.images[cam].header.stamp
            out.header.frame_id = f"{cam}/camera_optical_link"
            getattr(self, f"pub_{cam}").publish(out)

        # 统计
        cam_ready = sum(1 for c in CAMERAS
                        if c in self.images and c in self.camera_matrices)
        if cam_ready < len(CAMERAS):
            self.get_logger().debug(f"相机就绪: {cam_ready}/{len(CAMERAS)}")

    def _draw_on_image(self, cam, img):
        """将检测框投影到单个相机图像上"""
        cam_matrix = self.camera_matrices.get(cam)
        if cam_matrix is None:
            return

        child_frame = f"{cam}/camera_optical_link"

        for obj in self.latest_objects.objects:
            # 获取标签
            label = "unknown"
            conf = 0.0
            if obj.classification:
                best = max(obj.classification, key=lambda c: c.probability)
                label = LABEL_MAP.get(best.label, "unknown")
                conf = best.probability
            color = COLORS.get(label, (128, 128, 128))

            # 检测框中心坐标 (base_link或world)
            pose = obj.kinematics.pose_with_covariance.pose
            cx, cy, cz = pose.position.x, pose.position.y, pose.position.z
            l, w, h = obj.shape.dimensions.x, obj.shape.dimensions.y, obj.shape.dimensions.z
            q = pose.orientation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

            # 8个角点 (物体坐标系)
            cos_y, sin_y = math.cos(yaw), math.sin(yaw)
            corners_obj = np.array([
                [ l/2,  w/2,  h/2], [ l/2, -w/2,  h/2], [-l/2, -w/2,  h/2], [-l/2,  w/2,  h/2],
                [ l/2,  w/2, -h/2], [ l/2, -w/2, -h/2], [-l/2, -w/2, -h/2], [-l/2,  w/2, -h/2],
            ])
            rot = np.array([[cos_y, -sin_y, 0], [sin_y, cos_y, 0], [0, 0, 1]])
            corners_lidar = corners_obj @ rot.T + np.array([cx, cy, cz])

            # TF变换 base_link → camera optical frame
            corners_cam = self._transform_to_camera(corners_lidar, child_frame)
            if corners_cam is None:
                continue

            # 投影到2D图像
            pts_2d = []
            for pt in corners_cam:
                if pt[2] <= 0.1:  # 在相机后方
                    break
                uv = cam_matrix @ (pt[:2] / pt[2])
                pts_2d.append((int(uv[0]), int(uv[1])))

            if len(pts_2d) != 8:
                continue

            pts = np.array(pts_2d, dtype=np.int32)
            for i, j in BOX_EDGES:
                if (0 <= pts[i][0] < img.shape[1] and 0 <= pts[i][1] < img.shape[0] and
                    0 <= pts[j][0] < img.shape[1] and 0 <= pts[j][1] < img.shape[0]):
                    cv2.line(img, tuple(pts[i]), tuple(pts[j]), color, 2)

            # 标签文字（含距离）
            cx_px = int(np.mean(pts[:, 0]))
            top_y = int(np.min(pts[:, 1]))
            dist = math.sqrt(cx*cx + cy*cy)
            text = f"{label} {conf:.2f} {dist:.1f}m"
            (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.4, 1)
            tx = max(0, cx_px - tw // 2 - 2)
            ty = max(th + 4, top_y - th - 4)
            cv2.rectangle(img, (tx, top_y - th - 6 if top_y - th - 6 > 0 else 0),
                          (tx + tw + 4, ty), color, -1)
            cv2.putText(img, text, (tx + 2, ty - 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

    def _transform_to_camera(self, corners_lidar, child_frame):
        """将 lidar 坐标系下的角点变换到相机光心坐标系。
        lidar frame: x前, y左, z上
        camera optical: z前, x右, y下
        """
        try:
            tf_future = self.tf_buffer.wait_for_transform_async(
                child_frame, "base_link", rclpy.time.Time())
            rclpy.spin_until_future_complete(self, tf_future, timeout_sec=0.3)
            if not tf_future.done():
                return None
            result = tf_future.result()
            if result is None or not hasattr(result, 'transform'):
                return None
            transform = result
        except Exception:
            return None

        # base_link → camera_optical_link 的变换
        t = transform.transform.translation
        r = transform.transform.rotation
        qx, qy, qz, qw = r.x, r.y, r.z, r.w
        R = np.array([
            [1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw),   2*(qx*qz+qy*qw)],
            [2*(qx*qy+qz*qw),   1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)],
            [2*(qx*qz-qy*qw),   2*(qy*qz+qx*qw),   1-2*(qx*qx+qy*qy)],
        ])
        corners_bl = corners_lidar.copy()
        corners_cam = (R @ corners_bl.T).T + np.array([t.x, t.y, t.z])
        return corners_cam


def main():
    rclpy.init()
    node = DetectionOverlayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
