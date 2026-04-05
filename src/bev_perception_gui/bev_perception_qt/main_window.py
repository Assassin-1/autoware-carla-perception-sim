"""
Main Window - PyQt main window for BEV perception GUI.
"""

import sys
import threading
from typing import Optional

from PyQt5.QtWidgets import (
    QMainWindow, QWidget, QSplitter, QHBoxLayout,
    QVBoxLayout, QStatusBar, QMenuBar, QAction, QFileDialog, QTextEdit
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal, pyqtSlot
from PyQt5.QtGui import QKeySequence

import rclpy
from rclpy.executors import MultiThreadedExecutor

from bev_perception_core import (
    BevPerceptionConfig,
    BevPerceptionRosInterface
)
from bev_perception_fusion.msg import BevPerceptionOutput

from .widgets.bev_view_widget import BevViewWidget
from .widgets.sensor_panel import SensorPanel
from .widgets.detection_list import DetectionList


class BevPerceptionMainWindow(QMainWindow):
    """Main window for BEV perception GUI."""

    def __init__(self, config: Optional[BevPerceptionConfig] = None):
        super().__init__()
        self.config = config or BevPerceptionConfig()
        self._ros_executor: Optional[MultiThreadedExecutor] = None
        self._ros_thread: Optional[threading.Thread] = None
        self._ros_interface: Optional[BevPerceptionRosInterface] = None
        self._cached_detections = []
        self._cached_mode = ''

        self._init_ui()
        self._init_ros()
        self._init_timer()

    def _init_ui(self):
        """Initialize UI."""
        self.setWindowTitle("BEV Perception GUI")
        self.setMinimumSize(1200, 800)

        # Create central widget
        central = QWidget()
        self.setCentralWidget(central)

        main_layout = QHBoxLayout(central)

        # Create splitter
        splitter = QSplitter(Qt.Horizontal)

        # Left panel
        left_panel = QWidget()
        left_layout = QVBoxLayout(left_panel)

        self.sensor_panel = SensorPanel()
        left_layout.addWidget(self.sensor_panel)

        self.detection_list = DetectionList()
        left_layout.addWidget(self.detection_list, 1)

        splitter.addWidget(left_panel)

        # Right panel
        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)

        self.bev_view = BevViewWidget(self.config)
        right_layout.addWidget(self.bev_view, 2)

        # Detail panel
        self.detail_panel = QTextEdit()
        self.detail_panel.setReadOnly(True)
        self.detail_panel.setMaximumHeight(150)
        right_layout.addWidget(self.detail_panel)

        splitter.addWidget(right_panel)

        # Set splitter sizes
        splitter.setSizes([300, 900])
        main_layout.addWidget(splitter)

        # Create menu bar
        self._create_menu_bar()

        # Create status bar
        self.status_bar = QStatusBar()
        self.setStatusBar(self.status_bar)
        self.status_bar.showMessage("Ready")

        # Connect signals
        self.sensor_panel.mode_changed.connect(self._on_mode_changed)
        self.detection_list.detection_selected.connect(self._on_detection_selected)

    def _create_menu_bar(self):
        """Create menu bar."""
        menubar = self.menuBar()

        # File menu
        file_menu = menubar.addMenu("&File")

        load_config_action = QAction("&Load Config...", self)
        load_config_action.setShortcut(QKeySequence.Open)
        load_config_action.triggered.connect(self._load_config)
        file_menu.addAction(load_config_action)

        save_config_action = QAction("&Save Config...", self)
        save_config_action.setShortcut(QKeySequence.Save)
        save_config_action.triggered.connect(self._save_config)
        file_menu.addAction(save_config_action)

        file_menu.addSeparator()

        exit_action = QAction("E&xit", self)
        exit_action.setShortcut(QKeySequence.Quit)
        exit_action.triggered.connect(self.close)
        file_menu.addAction(exit_action)

        # View menu
        view_menu = menubar.addMenu("&View")

        # Tools menu
        tools_menu = menubar.addMenu("&Tools")

        # Help menu
        help_menu = menubar.addMenu("&Help")

    def _init_ros(self):
        """Initialize ROS 2."""
        if not rclpy.ok():
            rclpy.init()

        self._ros_interface = BevPerceptionRosInterface("bev_perception_gui")

        # Register callbacks
        self._ros_interface.register_callback('bev_objects', self._on_bev_objects)

        # Start ROS executor in separate thread
        self._ros_executor = MultiThreadedExecutor()
        self._ros_executor.add_node(self._ros_interface.get_node())

        self._ros_thread = threading.Thread(target=self._spin_ros, daemon=True)
        self._ros_thread.start()

        self.status_bar.showMessage("Connected to ROS 2")

    def _spin_ros(self):
        """Spin ROS executor."""
        if self._ros_executor:
            self._ros_executor.spin()

    def _init_timer(self):
        """Initialize update timer."""
        self._fps_timer = QTimer()
        self._fps_timer.timeout.connect(self._update_status)
        self._fps_timer.start(1000)

        self._frame_count = 0

    def _detections_equal(self, dets1, dets2) -> bool:
        """Check if two detection lists are equal."""
        if len(dets1) != len(dets2):
            return False

        for d1, d2 in zip(dets1, dets2):
            if d1.id != d2.id:
                return False
            if abs(d1.confidence - d2.confidence) > 0.001:
                return False
            if abs(d1.x - d2.x) > 0.001:
                return False
            if abs(d1.y - d2.y) > 0.001:
                return False

        return True

    @pyqtSlot(BevPerceptionOutput)
    def _on_bev_objects(self, msg: BevPerceptionOutput):
        """Handle BEV objects message with change detection."""
        # Only update if detections have changed
        if not self._detections_equal(self._cached_detections, msg.objects):
            self._cached_detections = msg.objects
            self.bev_view.update_detections(msg.objects)
            self.detection_list.update_detections(msg.objects)

        # Only update mode if it has changed
        if msg.performance_mode != self._cached_mode:
            self._cached_mode = msg.performance_mode
            self.sensor_panel.set_mode(msg.performance_mode)

        self._frame_count += 1

    def _on_mode_changed(self, mode: str):
        """Handle mode change request."""
        if self._ros_interface:
            self._ros_interface.set_performance_mode(mode)
        self.status_bar.showMessage(f"Switched to {mode} mode")

    def _on_detection_selected(self, det_id: int):
        """Handle detection selection."""
        # Find the detection and show details
        for det in self.bev_view.detections:
            if det.id == det_id:
                details = (
                    f"ID: {det.id}\n"
                    f"Type: {det.classification_label}\n"
                    f"Confidence: {det.confidence:.2f}\n"
                    f"Position: ({det.x:.2f}, {det.y:.2f}, {det.z:.2f})\n"
                    f"Size: {det.length:.2f} x {det.width:.2f} x {det.height:.2f}\n"
                    f"Yaw: {det.yaw:.2f} rad\n"
                    f"Velocity: ({det.velocity_x:.2f}, {det.velocity_y:.2f})"
                )
                self.detail_panel.setText(details)
                break

    def _update_status(self):
        """Update status bar."""
        fps = self._frame_count
        self.status_bar.showMessage(
            f"Mode: {self.config.get('theme')} | "
            f"FPS: {fps} | "
            f"Detections: {len(self.bev_view.detections)}"
        )
        self._frame_count = 0

    def _load_config(self):
        """Load configuration from file."""
        file_path, _ = QFileDialog.getOpenFileName(
            self, "Load Configuration", "", "YAML Files (*.yaml *.yml)"
        )
        if file_path:
            self.config = BevPerceptionConfig(file_path)
            self.status_bar.showMessage(f"Loaded config from {file_path}")

    def _save_config(self):
        """Save configuration to file."""
        file_path, _ = QFileDialog.getSaveFileName(
            self, "Save Configuration", "", "YAML Files (*.yaml *.yml)"
        )
        if file_path:
            self.config.save(file_path)
            self.status_bar.showMessage(f"Saved config to {file_path}")

    def closeEvent(self, event):
        """Handle close event."""
        if self._ros_executor:
            self._ros_executor.shutdown()
        if self._ros_interface:
            self._ros_interface.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
        event.accept()


def main():
    """Main entry point."""
    from PyQt5.QtWidgets import QApplication

    app = QApplication(sys.argv)

    config = BevPerceptionConfig()
    window = BevPerceptionMainWindow(config)
    window.show()

    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
