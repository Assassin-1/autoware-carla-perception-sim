#!/usr/bin/env python3
"""
模拟数据可视化演示

这个演示展示如何使用模拟数据来可视化BEV感知结果，
无需ROS 2环境和实际传感器硬件。

使用方法:
    python demo_mock_data.py
    python demo_mock_data.py --num-objects 20
    python demo_mock_data.py --mode speed
"""

import sys
from pathlib import Path

# 添加项目路径
project_root = Path(__file__).parent.parent
src_path = project_root / "src"
sys.path.insert(0, str(src_path))

import argparse
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QVBoxLayout, QHBoxLayout,
    QWidget, QLabel, QPushButton, QSlider, QGroupBox
)
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QPainter, QColor, QPen, QFont


# 导入模拟数据生成器
sys.path.insert(0, str(project_root))
from tests.mock_data import MockDataGenerator


class BevVisualizationWidget(QWidget):
    """BEV可视化组件"""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(400, 400)
        self.detections = []
        self.setStyleSheet("background-color: #0f0f1a;")

    def set_detections(self, detections):
        """设置检测结果"""
        self.detections = detections
        self.update()

    def paintEvent(self, event):
        """绘制事件"""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        w = self.width()
        h = self.height()
        center_x = w // 2
        center_y = h // 2

        # 绘制网格
        painter.setPen(QPen(QColor(40, 40, 80), 1))
        grid_size = 40
        for x in range(0, w, grid_size):
            painter.drawLine(x, 0, x, h)
        for y in range(0, h, grid_size):
            painter.drawLine(0, y, w, y)

        # 绘制坐标轴
        painter.setPen(QPen(QColor(200, 200, 220), 2))
        painter.drawLine(center_x, 0, center_x, h)
        painter.drawLine(0, center_y, w, center_y)

        # 绘制自车（中心点）
        painter.setBrush(QColor(0, 200, 100))
        painter.setPen(QPen(QColor(0, 255, 150), 2))
        painter.drawRect(center_x - 15, center_y - 8, 30, 16)

        # 绘制检测结果
        scale = 3  # 像素/米
        for det in self.detections:
            x = center_x + det.x * scale
            y = center_y - det.y * scale

            # 根据类型选择颜色
            color = self._get_color_for_class(det.classification_label)
            painter.setBrush(color)
            painter.setPen(QPen(color.lighter(150), 2))

            # 绘制边界框
            box_w = det.length * scale
            box_h = det.width * scale
            painter.drawRect(int(x - box_w/2), int(y - box_h/2), int(box_w), int(box_h))

            # 绘制ID和置信度
            painter.setPen(QColor(255, 255, 255))
            painter.setFont(QFont("Arial", 8))
            painter.drawText(int(x - 20), int(y - box_h/2 - 5),
                           f"ID:{det.id} {det.confidence:.2f}")

    def _get_color_for_class(self, class_label):
        """根据类别获取颜色"""
        color_map = {
            "car": QColor(255, 100, 100),
            "pedestrian": QColor(100, 255, 100),
            "bicycle": QColor(100, 100, 255),
            "motorcycle": QColor(255, 200, 100),
            "truck": QColor(200, 100, 255),
            "bus": QColor(100, 255, 255),
        }
        return color_map.get(class_label, QColor(200, 200, 200))


class MockDataDemoWindow(QMainWindow):
    """模拟数据演示窗口"""

    def __init__(self, num_objects=10, mode="balanced"):
        super().__init__()
        self.mock_data = MockDataGenerator()
        self.num_objects = num_objects
        self.mode = mode
        self.timer = QTimer()
        self.timer.timeout.connect(self._update_data)

        self._create_ui()
        self.setWindowTitle("BEV感知 - 模拟数据演示")
        self.setMinimumSize(800, 600)

        # 初始数据
        self._update_data()

    def _create_ui(self):
        """创建UI"""
        central = QWidget()
        central.setStyleSheet("background-color: #1e1e2e;")
        self.setCentralWidget(central)
        main_layout = QHBoxLayout(central)

        # 左侧：BEV视图
        self.bev_view = BevVisualizationWidget()
        main_layout.addWidget(self.bev_view, stretch=3)

        # 右侧：控制面板
        control_panel = QWidget()
        control_panel.setStyleSheet("background-color: #1e1e2e;")
        control_layout = QVBoxLayout(control_panel)
        main_layout.addWidget(control_panel, stretch=1)

        # 状态组
        status_group = QGroupBox("状态")
        status_group.setStyleSheet("QGroupBox { color: #cdd6f4; font-weight: bold; border: 2px solid #45475a; border-radius: 8px; margin-top: 10px; padding-top: 10px; } QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }")
        status_layout = QVBoxLayout()
        self.mode_label = QLabel(f"模式: {self.mode}")
        self.mode_label.setStyleSheet("color: #cdd6f4;")
        self.count_label = QLabel(f"检测数: {self.num_objects}")
        self.count_label.setStyleSheet("color: #cdd6f4;")
        status_layout.addWidget(self.mode_label)
        status_layout.addWidget(self.count_label)
        status_group.setLayout(status_layout)
        control_layout.addWidget(status_group)

        # 控制组
        control_group = QGroupBox("控制")
        control_group.setStyleSheet("QGroupBox { color: #cdd6f4; font-weight: bold; border: 2px solid #45475a; border-radius: 8px; margin-top: 10px; padding-top: 10px; } QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }")
        control_layout_inner = QVBoxLayout()

        # 物体数量滑块
        count_label = QLabel("物体数量:")
        count_label.setStyleSheet("color: #cdd6f4;")
        control_layout_inner.addWidget(count_label)
        self.count_slider = QSlider(Qt.Horizontal)
        self.count_slider.setMinimum(1)
        self.count_slider.setMaximum(50)
        self.count_slider.setValue(self.num_objects)
        self.count_slider.valueChanged.connect(self._on_count_changed)
        control_layout_inner.addWidget(self.count_slider)

        # 播放/暂停按钮
        self.play_button = QPushButton("暂停")
        self.play_button.setStyleSheet("QPushButton { background-color: #89b4fa; color: #1e1e2e; border: none; padding: 8px 16px; border-radius: 4px; font-weight: bold; } QPushButton:hover { background-color: #b4befe; }")
        self.play_button.clicked.connect(self._toggle_play)
        control_layout_inner.addWidget(self.play_button)

        # 刷新按钮
        refresh_button = QPushButton("刷新数据")
        refresh_button.setStyleSheet("QPushButton { background-color: #89b4fa; color: #1e1e2e; border: none; padding: 8px 16px; border-radius: 4px; font-weight: bold; } QPushButton:hover { background-color: #b4befe; }")
        refresh_button.clicked.connect(self._update_data)
        control_layout_inner.addWidget(refresh_button)

        control_group.setLayout(control_layout_inner)
        control_layout.addWidget(control_group)

        control_layout.addStretch()

        # 开始播放
        self.playing = True
        self.timer.start(500)  # 500ms更新一次

    def _update_data(self):
        """更新数据"""
        output = self.mock_data.generate_output(
            num_objects=self.num_objects,
            performance_mode=self.mode
        )
        self.bev_view.set_detections(output.objects)
        self.count_label.setText(f"检测数: {len(output.objects)}")
        self.mode_label.setText(f"模式: {output.performance_mode}")

    def _on_count_changed(self, value):
        """物体数量变化"""
        self.num_objects = value
        self.count_label.setText(f"检测数: {self.num_objects}")

    def _toggle_play(self):
        """切换播放/暂停"""
        self.playing = not self.playing
        if self.playing:
            self.timer.start(500)
            self.play_button.setText("暂停")
        else:
            self.timer.stop()
            self.play_button.setText("播放")


def main():
    """主函数"""
    parser = argparse.ArgumentParser(
        description="BEV感知模拟数据可视化演示",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
    python demo_mock_data.py                    # 默认设置
    python demo_mock_data.py --num-objects 20  # 20个物体
    python demo_mock_data.py --mode speed       # 速度优先模式
        """
    )
    parser.add_argument(
        "--num-objects", type=int, default=10,
        help="模拟检测到的物体数量 (默认: 10)"
    )
    parser.add_argument(
        "--mode", type=str, default="balanced",
        choices=["accuracy", "balanced", "speed"],
        help="性能模式 (默认: balanced)"
    )
    args = parser.parse_args()

    app = QApplication(sys.argv)

    # 设置中文字体支持 - 多种字体回退
    from PyQt5.QtGui import QFont
    font = QFont()
    font.setPointSize(10)
    # 尝试多种中文字体，确保兼容性
    font_families = [
        "Noto Sans CJK SC",
        "WenQuanYi Micro Hei",
        "Microsoft YaHei",
        "SimHei",
        "AR PL UKai CN",
        "DejaVu Sans",
    ]
    for family in font_families:
        font.setFamily(family)
        if font.exactMatch():
            break
    app.setFont(font)

    window = MockDataDemoWindow(num_objects=args.num_objects, mode=args.mode)
    window.show()

    print("=" * 60)
    print("BEV感知 - 模拟数据演示")
    print("=" * 60)
    print("")
    print(f"模式: {args.mode}")
    print(f"物体数量: {args.num_objects}")
    print("")
    print("控制:")
    print("  - 拖动滑块调整物体数量")
    print("  - 点击'暂停'停止自动更新")
    print("  - 点击'刷新数据'生成新数据")
    print("")

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
