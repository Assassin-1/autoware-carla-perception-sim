"""
Data Processor - BEV data processing utilities.
"""

from typing import List, Tuple, Optional, Any
import numpy as np

try:
    from bev_perception_fusion.msg import BevObject
    HAS_ROS_MSGS = True
except ImportError:
    HAS_ROS_MSGS = False
    BevObject = Any


class BevDataProcessor:
    """BEV data processing utilities."""

    @staticmethod
    def project_to_bev(
        points: np.ndarray,
        x_range: Tuple[float, float] = (-50, 50),
        y_range: Tuple[float, float] = (-50, 50),
        resolution: float = 0.1
    ) -> np.ndarray:
        """
        Project 3D point cloud to 2D BEV grid.

        Args:
            points: Nx3 array of 3D points (x, y, z)
            x_range: BEV x-axis range (min, max) in meters
            y_range: BEV y-axis range (min, max) in meters
            resolution: BEV grid resolution in meters per pixel

        Returns:
            2D BEV grid array
        """
        x_min, x_max = x_range
        y_min, y_max = y_range

        # Calculate grid dimensions
        grid_width = int((x_max - x_min) / resolution)
        grid_height = int((y_max - y_min) / resolution)

        # Initialize empty grid
        bev_grid = np.zeros((grid_height, grid_width), dtype=np.float32)

        # Filter points in range
        mask = (
            (points[:, 0] >= x_min) & (points[:, 0] < x_max) &
            (points[:, 1] >= y_min) & (points[:, 1] < y_max)
        )
        filtered_points = points[mask]

        if len(filtered_points) > 0:
            # Convert to grid coordinates
            x_indices = ((filtered_points[:, 0] - x_min) / resolution).astype(int)
            y_indices = ((filtered_points[:, 1] - y_min) / resolution).astype(int)

            # Set grid values
            bev_grid[y_indices, x_indices] = filtered_points[:, 2]

        return bev_grid

    @staticmethod
    def detection_to_bbox(
        detection: BevObject
    ) -> Tuple[float, float, float, float, float]:
        """
        Convert BevObject to BEV bounding box.

        Args:
            detection: BevObject message

        Returns:
            Tuple of (x, y, length, width, yaw)
        """
        return (
            detection.x,
            detection.y,
            detection.length,
            detection.width,
            detection.yaw
        )

    @staticmethod
    def calculate_iou(
        box1: Tuple[float, float, float, float, float],
        box2: Tuple[float, float, float, float, float]
    ) -> float:
        """
        Calculate IoU (Intersection over Union) between two BEV boxes.

        Args:
            box1: First box (x, y, length, width, yaw)
            box2: Second box (x, y, length, width, yaw)

        Returns:
            IoU value between 0 and 1
        """
        # Simplified axis-aligned IoU for demonstration
        # Real implementation would handle rotated boxes
        x1, y1, l1, w1, _ = box1
        x2, y2, l2, w2, _ = box2

        x1_min = x1 - l1 / 2
        x1_max = x1 + l1 / 2
        y1_min = y1 - w1 / 2
        y1_max = y1 + w1 / 2

        x2_min = x2 - l2 / 2
        x2_max = x2 + l2 / 2
        y2_min = y2 - w2 / 2
        y2_max = y2 + w2 / 2

        # Calculate intersection
        inter_x_min = max(x1_min, x2_min)
        inter_x_max = min(x1_max, x2_max)
        inter_y_min = max(y1_min, y2_min)
        inter_y_max = min(y1_max, y2_max)

        if inter_x_max <= inter_x_min or inter_y_max <= inter_y_min:
            return 0.0

        inter_area = (inter_x_max - inter_x_min) * (inter_y_max - inter_y_min)
        area1 = l1 * w1
        area2 = l2 * w2
        union_area = area1 + area2 - inter_area

        return inter_area / union_area if union_area > 0 else 0.0

    @staticmethod
    def merge_overlapping_detections(
        detections: List[BevObject],
        iou_threshold: float = 0.5
    ) -> List[BevObject]:
        """
        Merge overlapping detections.

        Args:
            detections: List of BevObject
            iou_threshold: IoU threshold for merging

        Returns:
            Merged list of BevObject
        """
        if not detections:
            return []

        # Sort by confidence descending
        sorted_detections = sorted(detections, key=lambda d: d.confidence, reverse=True)

        merged = []
        used = [False] * len(sorted_detections)

        for i, det1 in enumerate(sorted_detections):
            if used[i]:
                continue

            merged_detection = det1
            used[i] = True

            for j, det2 in enumerate(sorted_detections[i+1:], i+1):
                if used[j]:
                    continue

                box1 = BevDataProcessor.detection_to_bbox(det1)
                box2 = BevDataProcessor.detection_to_bbox(det2)
                iou = BevDataProcessor.calculate_iou(box1, box2)

                if iou > iou_threshold:
                    # Keep the one with higher confidence (already sorted)
                    used[j] = True

            merged.append(merged_detection)

        return merged
