"""
Sensor Panel - Displays sensor status and performance mode selection.
"""

from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QGroupBox, QRadioButton, QButtonGroup,
    QLabel, QHBoxLayout
)
from PyQt5.QtCore import pyqtSignal


class SensorPanel(QWidget):
    """Sensor status and control panel."""

    mode_changed = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._current_mode = 'balanced'
        self._cached_lidar_hz = -1.0
        self._cached_radar_hz = -1.0
        self._cached_camera_hz = -1.0
        self._init_ui()

    def _init_ui(self):
        """Initialize UI."""
        layout = QVBoxLayout(self)

        # Performance mode group
        mode_group = QGroupBox("Performance Mode")
        mode_layout = QVBoxLayout()

        self.mode_group = QButtonGroup(self)
        self.accuracy_radio = QRadioButton("Accuracy")
        self.balanced_radio = QRadioButton("Balanced")
        self.speed_radio = QRadioButton("Speed")

        self.balanced_radio.setChecked(True)

        self.mode_group.addButton(self.accuracy_radio, 0)
        self.mode_group.addButton(self.balanced_radio, 1)
        self.mode_group.addButton(self.speed_radio, 2)

        mode_layout.addWidget(self.accuracy_radio)
        mode_layout.addWidget(self.balanced_radio)
        mode_layout.addWidget(self.speed_radio)
        mode_group.setLayout(mode_layout)
        layout.addWidget(mode_group)

        # Sensor status group
        sensor_group = QGroupBox("Sensor Status")
        sensor_layout = QVBoxLayout()

        self.lidar_status = QLabel("✓ LiDAR: -- Hz")
        self.radar_status = QLabel("✓ Radar×3: -- Hz")
        self.camera_status = QLabel("✓ Camera×6: -- Hz")

        sensor_layout.addWidget(self.lidar_status)
        sensor_layout.addWidget(self.radar_status)
        sensor_layout.addWidget(self.camera_status)
        sensor_group.setLayout(sensor_layout)
        layout.addWidget(sensor_group)

        # Add stretch
        layout.addStretch()

        # Connect signals
        self.mode_group.buttonClicked.connect(self._on_mode_changed)

    def _on_mode_changed(self, button):
        """Handle mode change."""
        if button == self.accuracy_radio:
            mode = 'accuracy'
        elif button == self.balanced_radio:
            mode = 'balanced'
        elif button == self.speed_radio:
            mode = 'speed'
        else:
            return

        if mode != self._current_mode:
            self._current_mode = mode
            self.mode_changed.emit(mode)

    def set_mode(self, mode: str):
        """Set current mode with change detection."""
        if mode == self._current_mode:
            return

        self._current_mode = mode
        if mode == 'accuracy':
            self.accuracy_radio.setChecked(True)
        elif mode == 'balanced':
            self.balanced_radio.setChecked(True)
        elif mode == 'speed':
            self.speed_radio.setChecked(True)

    def update_sensor_frequencies(self, lidar_hz: float, radar_hz: float, camera_hz: float):
        """Update sensor frequency display with change detection."""
        # Skip update if frequencies haven't changed significantly
        changed = False

        if abs(lidar_hz - self._cached_lidar_hz) > 0.1:
            self._cached_lidar_hz = lidar_hz
            changed = True

        if abs(radar_hz - self._cached_radar_hz) > 0.1:
            self._cached_radar_hz = radar_hz
            changed = True

        if abs(camera_hz - self._cached_camera_hz) > 0.1:
            self._cached_camera_hz = camera_hz
            changed = True

        if changed:
            self.lidar_status.setText(f"✓ LiDAR: {lidar_hz:.1f} Hz")
            self.radar_status.setText(f"✓ Radar×3: {radar_hz:.1f} Hz")
            self.camera_status.setText(f"✓ Camera×6: {camera_hz:.1f} Hz")
