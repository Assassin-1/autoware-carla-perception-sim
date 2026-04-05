"""
Detection List - Displays list of detected objects.
"""

from typing import List, Optional
from PyQt5.QtWidgets import QWidget, QVBoxLayout, QGroupBox, QTableWidget, QTableWidgetItem, QHeaderView
from PyQt5.QtCore import Qt, pyqtSignal

try:
    from bev_perception_fusion.msg import BevObject
    HAS_ROS_MSGS = True
except ImportError:
    HAS_ROS_MSGS = False
    BevObject = object


class DetectionList(QWidget):
    """Detection list widget."""

    detection_selected = pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._cached_detections: List[BevObject] = []
        self._init_ui()

    def _init_ui(self):
        """Initialize UI."""
        layout = QVBoxLayout(self)

        group = QGroupBox("Detection List")
        group_layout = QVBoxLayout()

        self.table = QTableWidget()
        self.table.setColumnCount(5)
        self.table.setHorizontalHeaderLabels(["ID", "Type", "Confidence", "Distance", "Speed"])

        # Configure headers
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.Stretch)
        header.setSectionResizeMode(2, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(4, QHeaderView.ResizeToContents)

        # Connect selection signal
        self.table.itemSelectionChanged.connect(self._on_selection_changed)

        group_layout.addWidget(self.table)
        group.setLayout(group_layout)
        layout.addWidget(group)

    def _detections_equal(self, dets1: List[BevObject], dets2: List[BevObject]) -> bool:
        """Check if two detection lists are equal."""
        if len(dets1) != len(dets2):
            return False

        for d1, d2 in zip(dets1, dets2):
            # Quick check by ID and confidence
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
        """Update the detection list with change detection."""
        # Skip update if detections haven't changed
        if self._detections_equal(self._cached_detections, detections):
            return

        self._cached_detections = detections
        self.table.setRowCount(len(detections))

        for row, det in enumerate(detections):
            # ID
            id_item = QTableWidgetItem(str(det.id))
            id_item.setData(Qt.UserRole, det.id)
            self.table.setItem(row, 0, id_item)

            # Type
            type_item = QTableWidgetItem(det.classification_label)
            self.table.setItem(row, 1, type_item)

            # Confidence
            conf_item = QTableWidgetItem(f"{det.confidence:.2f}")
            self.table.setItem(row, 2, conf_item)

            # Distance
            distance = (det.x**2 + det.y**2)**0.5
            dist_item = QTableWidgetItem(f"{distance:.1f}m")
            self.table.setItem(row, 3, dist_item)

            # Speed
            speed = (det.velocity_x**2 + det.velocity_y**2)**0.5
            speed_item = QTableWidgetItem(f"{speed:.1f}m/s")
            self.table.setItem(row, 4, speed_item)

    def _on_selection_changed(self):
        """Handle detection selection."""
        items = self.table.selectedItems()
        if items:
            row = items[0].row()
            id_item = self.table.item(row, 0)
            det_id = id_item.data(Qt.UserRole)
            self.detection_selected.emit(det_id)
