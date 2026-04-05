"""
BEV View Widget - Renders BEV space with detections, point clouds, and grid.
"""

from typing import List, Optional, Any
import math

from PyQt5.QtWidgets import QWidget, QSizePolicy
from PyQt5.QtCore import Qt, QPointF, QRectF
from PyQt5.QtGui import QPainter, QPen, QBrush, QColor, QFont, QTransform

from bev_perception_core import BevPerceptionConfig

try:
    from bev_perception_fusion.msg import BevObject
    HAS_ROS_MSGS = True
except ImportError:
    HAS_ROS_MSGS = False
    BevObject = Any


class BevViewWidget(QWidget):
    """BEV view display widget."""

    def __init__(self, config: BevPerceptionConfig, parent=None):
        super().__init__(parent)
        self.config = config
        self.detections: List[BevObject] = []
        self._cached_detections: List[BevObject] = []
        self.lidar_points = None
        self._cached_lidar_points = None
        self.radar_points = None
        self._scale = 5.0  # pixels per meter
        self._offset_x = 0.0
        self._offset_y = 0.0

        self.setMinimumSize(400, 400)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self._theme = self._load_dark_theme()

    def _load_dark_theme(self) -> dict:
        """Load dark theme colors."""
        return {
            'background': QColor(30, 30, 30),
            'foreground': QColor(255, 255, 255),
            'grid': QColor(58, 58, 58),
            'ego_vehicle': QColor(74, 144, 217),
            'detection': {
                'car': QColor(255, 107, 107),
                'truck': QColor(255, 165, 0),
                'bus': QColor(255, 215, 0),
                'pedestrian': QColor(78, 205, 196),
                'bicycle': QColor(149, 225, 211),
                'unknown': QColor(153, 153, 153)
            },
            'sensors': {
                'lidar': QColor(127, 255, 127),
                'radar': QColor(127, 127, 255)
            }
        }

    def paintEvent(self, event):
        """Paint the BEV view."""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        # Clear background
        painter.fillRect(self.rect(), self._theme['background'])

        # Calculate viewport center
        center_x = self.width() / 2 + self._offset_x
        center_y = self.height() / 2 + self._offset_y

        # Set up transform: y-axis flipped (BEV y is left)
        transform = QTransform()
        transform.translate(center_x, center_y)
        transform.scale(self._scale, -self._scale)
        painter.setTransform(transform)

        # Draw grid
        if self.config.get('bev_view.show_grid', True):
            self._draw_grid(painter)

        # Draw ego vehicle
        if self.config.get('bev_view.show_ego_vehicle', True):
            self._draw_ego_vehicle(painter)

        # Draw LiDAR points
        if self.lidar_points is not None and self.config.get('sensors.show_lidar', True):
            self._draw_lidar_points(painter)

        # Draw detection boxes
        self._draw_detections(painter)

    def _draw_grid(self, painter: QPainter):
        """Draw BEV grid."""
        x_min, x_max = self.config.get('bev_view.x_range', [-50, 50])
        y_min, y_max = self.config.get('bev_view.y_range', [-50, 50])
        grid_step = 10.0

        pen = QPen(self._theme['grid'], 0.5)
        painter.setPen(pen)

        # Vertical lines
        x = grid_step * math.floor(x_min / grid_step)
        while x <= x_max:
            painter.drawLine(QPointF(x, y_min), QPointF(x, y_max))
            x += grid_step

        # Horizontal lines
        y = grid_step * math.floor(y_min / grid_step)
        while y <= y_max:
            painter.drawLine(QPointF(x_min, y), QPointF(x_max, y))
            y += grid_step

        # Axes
        axis_pen = QPen(self._theme['foreground'], 1.0)
        painter.setPen(axis_pen)
        painter.drawLine(QPointF(x_min, 0), QPointF(x_max, 0))  # X-axis
        painter.drawLine(QPointF(0, y_min), QPointF(0, y_max))  # Y-axis

    def _draw_ego_vehicle(self, painter: QPainter):
        """Draw ego vehicle at origin."""
        # Vehicle dimensions (approximate)
        vehicle_length = 4.8
        vehicle_width = 2.0

        brush = QBrush(self._theme['ego_vehicle'])
        painter.setBrush(brush)
        painter.setPen(Qt.NoPen)

        # Draw vehicle rectangle
        rect = QRectF(
            -vehicle_length / 2,
            -vehicle_width / 2,
            vehicle_length,
            vehicle_width
        )
        painter.drawRect(rect)

        # Draw direction indicator
        pen = QPen(self._theme['foreground'], 2.0)
        painter.setPen(pen)
        painter.drawLine(QPointF(0, 0), QPointF(vehicle_length / 2 + 0.5, 0))

    def _draw_lidar_points(self, painter: QPainter):
        """Draw LiDAR point cloud."""
        if self.lidar_points is None:
            return

        pen = QPen(self._theme['sensors']['lidar'], 1.0)
        painter.setPen(pen)

        # This is simplified - real implementation would parse PointCloud2
        for point in self.lidar_points[:1000]:  # Limit for performance
            painter.drawPoint(QPointF(point[0], point[1]))

    def _draw_detections(self, painter: QPainter):
        """Draw detection bounding boxes."""
        for det in self.detections:
            color = self._theme['detection'].get(
                det.classification_label.lower(),
                self._theme['detection']['unknown']
            )

            # Draw bounding box
            self._draw_bounding_box(painter, det, color)

            # Draw label
            if self.config.get('detection.show_labels', True):
                self._draw_label(painter, det, color)

    def _draw_bounding_box(self, painter: QPainter, det: BevObject, color: QColor):
        """Draw rotated bounding box."""
        pen = QPen(color, 2.0)
        brush = QBrush(color, Qt.DiagCrossPattern)
        painter.setPen(pen)
        painter.setBrush(brush)

        # Calculate corners
        half_length = det.length / 2
        half_width = det.width / 2

        cos_yaw = math.cos(det.yaw)
        sin_yaw = math.sin(det.yaw)

        # Four corners
        corners = [
            QPointF(
                det.x + half_length * cos_yaw - half_width * sin_yaw,
                det.y + half_length * sin_yaw + half_width * cos_yaw
            ),
            QPointF(
                det.x + half_length * cos_yaw + half_width * sin_yaw,
                det.y + half_length * sin_yaw - half_width * cos_yaw
            ),
            QPointF(
                det.x - half_length * cos_yaw + half_width * sin_yaw,
                det.y - half_length * sin_yaw - half_width * cos_yaw
            ),
            QPointF(
                det.x - half_length * cos_yaw - half_width * sin_yaw,
                det.y - half_length * sin_yaw + half_width * cos_yaw
            )
        ]

        # Draw polygon
        painter.drawPolygon(corners)

        # Draw velocity arrow
        if self.config.get('detection.show_velocity', True):
            vel_pen = QPen(color, 1.5)
            painter.setPen(vel_pen)
            painter.drawLine(
                QPointF(det.x, det.y),
                QPointF(det.x + det.velocity_x, det.y + det.velocity_y)
            )

    def _draw_label(self, painter: QPainter, det: BevObject, color: QColor):
        """Draw detection label."""
        label_text = det.classification_label
        if self.config.get('detection.show_confidence', True):
            label_text += f" {det.confidence:.2f}"

        # Save transform for text rendering
        transform = painter.transform()
        painter.resetTransform()

        # Map BEV position to screen position
        screen_pos = transform.map(QPointF(det.x, det.y))

        # Draw text
        font = QFont("Arial", 8)
        painter.setFont(font)
        pen = QPen(color)
        painter.setPen(pen)
        painter.drawText(int(screen_pos.x()), int(screen_pos.y()) - 10, label_text)

        # Restore transform
        painter.setTransform(transform)

    def _detections_equal(self, dets1: List[BevObject], dets2: List[BevObject]) -> bool:
        """Check if two detection lists are equal."""
        if len(dets1) != len(dets2):
            return False

        for d1, d2 in zip(dets1, dets2):
            # Quick check by ID and key properties
            if d1.id != d2.id:
                return False
            if abs(d1.confidence - d2.confidence) > 0.001:
                return False
            if abs(d1.x - d2.x) > 0.001:
                return False
            if abs(d1.y - d2.y) > 0.001:
                return False

        return True

    def update_detections(self, detections: List[BevObject]):
        """Update the list of detections with change detection."""
        # Skip update if detections haven't changed
        if self._detections_equal(self._cached_detections, detections):
            return

        self._cached_detections = detections
        self.detections = detections
        self.update()

    def update_lidar(self, points):
        """Update LiDAR point cloud with change detection."""
        # Skip update if points are the same object
        if points is self._cached_lidar_points:
            return

        self._cached_lidar_points = points
        self.lidar_points = points
        self.update()

    def wheelEvent(self, event):
        """Handle wheel event for zooming."""
        delta = event.angleDelta().y() / 120.0
        zoom_factor = 1.1 ** delta
        self._scale *= zoom_factor
        self._scale = max(1.0, min(self._scale, 20.0))
        self.update()

    def mousePressEvent(self, event):
        """Handle mouse press for panning."""
        if event.button() == Qt.LeftButton:
            self._drag_start = event.pos()

    def mouseMoveEvent(self, event):
        """Handle mouse move for panning."""
        if event.buttons() == Qt.LeftButton and hasattr(self, '_drag_start'):
            delta = event.pos() - self._drag_start
            self._offset_x += delta.x()
            self._offset_y += delta.y()
            self._drag_start = event.pos()
            self.update()
