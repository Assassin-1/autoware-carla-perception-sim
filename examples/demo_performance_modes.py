#!/usr/bin/env python3
"""
性能模式切换演示

这个演示展示三种性能模式的区别：
- accuracy  - 精度优先模式
- balanced  - 平衡模式 (默认)
- speed     - 速度优先模式

使用方法:
    python demo_performance_modes.py
    python demo_performance_modes.py --initial-mode accuracy
"""

import sys
from pathlib import Path

# 添加项目路径
project_root = Path(__file__).parent.parent
src_path = project_root / "src"
sys.path.insert(0, str(src_path))

import argparse
import time
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QVBoxLayout, QHBoxLayout,
    QWidget, QLabel, QPushButton, QButtonGroup, QRadioButton,
    QGroupBox, QProgressBar, QTextEdit
)
from PyQt5.QtCore import Qt, QTimer

# 导入模拟数据生成器
sys.path.insert(0, str(project_root))
from tests.mock_data import MockDataGenerator


# 性能模式配置
MODE_CONFIGS = {
    "accuracy": {
        "name": "精度优先",
        "description": "最高检测精度，但推理速度较慢",
        "latency_ms": 150,
        "detection_quality": 1.0,
        "color": "#e74c3c",
    },
    "balanced": {
        "name": "平衡模式",
        "description": "在精度和速度之间取得平衡",
        "latency_ms": 80,
        "detection_quality": 0.8,
        "color": "#f39c12",
    },
    "speed": {
        "name": "速度优先",
        "description": "最快的推理速度，但精度稍低",
        "latency_ms": 30,
        "detection_quality": 0.6,
        "color": "#27ae60",
    },
}


class PerformanceModeDemoWindow(QMainWindow):
    """性能模式演示窗口"""

    def __init__(self, initial_mode="balanced"):
        super().__init__()
        self.mock_data = MockDataGenerator()
        self.current_mode = initial_mode
        self.frame_count = 0
        self.start_time = time.time()

        # 先创建定时器
        self.timer = QTimer()
        self.timer.timeout.connect(self._simulate_frame)

        self._create_ui()
        self.setWindowTitle("BEV感知 - 性能模式演示")
        self.setMinimumSize(700, 550)
        self._apply_mode(initial_mode)

    def _create_ui(self):
        """创建UI"""
        central = QWidget()
        central.setStyleSheet("background-color: #1e1e2e;")
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)

        # 模式选择组
        mode_group = QGroupBox("性能模式选择")
        mode_group.setStyleSheet("QGroupBox { color: #cdd6f4; font-weight: bold; border: 2px solid #45475a; border-radius: 8px; margin-top: 10px; padding-top: 10px; } QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }")
        mode_layout = QVBoxLayout()

        self.mode_button_group = QButtonGroup()
        for mode_id, config in MODE_CONFIGS.items():
            radio = QRadioButton(f"{config['name']} ({mode_id})")
            radio.setStyleSheet(f"color: {config['color']}; font-weight: bold;")
            self.mode_button_group.addButton(radio)
            mode_layout.addWidget(radio)
            if mode_id == self.current_mode:
                radio.setChecked(True)

        self.mode_button_group.buttonClicked.connect(self._on_mode_selected)
        mode_group.setLayout(mode_layout)
        main_layout.addWidget(mode_group)

        # 信息面板
        info_group = QGroupBox("模式信息")
        info_group.setStyleSheet("QGroupBox { color: #cdd6f4; font-weight: bold; border: 2px solid #45475a; border-radius: 8px; margin-top: 10px; padding-top: 10px; } QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }")
        info_layout = QVBoxLayout()
        self.mode_description = QLabel()
        self.mode_description.setStyleSheet("color: #cdd6f4;")
        self.mode_description.setWordWrap(True)
        info_layout.addWidget(self.mode_description)

        # 指标显示
        metrics_layout = QHBoxLayout()
        self.latency_label = QLabel()
        self.latency_label.setStyleSheet("color: #cdd6f4;")
        metrics_layout.addWidget(self.latency_label)
        self.fps_label = QLabel()
        self.fps_label.setStyleSheet("color: #cdd6f4;")
        metrics_layout.addWidget(self.fps_label)
        info_layout.addLayout(metrics_layout)

        info_group.setLayout(info_layout)
        main_layout.addWidget(info_group)

        # 质量指示器
        quality_group = QGroupBox("检测质量")
        quality_group.setStyleSheet("QGroupBox { color: #cdd6f4; font-weight: bold; border: 2px solid #45475a; border-radius: 8px; margin-top: 10px; padding-top: 10px; } QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }")
        quality_layout = QVBoxLayout()
        self.quality_bar = QProgressBar()
        self.quality_bar.setRange(0, 100)
        self.quality_bar.setStyleSheet("QProgressBar { border: 2px solid #45475a; border-radius: 5px; text-align: center; background-color: #313244; } QProgressBar::chunk { background-color: #89b4fa; border-radius: 3px; }")
        quality_layout.addWidget(self.quality_bar)
        quality_group.setLayout(quality_layout)
        main_layout.addWidget(quality_group)

        # 日志输出
        log_group = QGroupBox("运行日志")
        log_group.setStyleSheet("QGroupBox { color: #cdd6f4; font-weight: bold; border: 2px solid #45475a; border-radius: 8px; margin-top: 10px; padding-top: 10px; } QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }")
        log_layout = QVBoxLayout()
        self.log_output = QTextEdit()
        self.log_output.setStyleSheet("QTextEdit { background-color: #313244; color: #cdd6f4; border: 1px solid #45475a; border-radius: 4px; }")
        self.log_output.setReadOnly(True)
        self.log_output.setMaximumHeight(150)
        log_layout.addWidget(self.log_output)
        log_group.setLayout(log_layout)
        main_layout.addWidget(log_group)

        # 控制按钮
        button_layout = QHBoxLayout()
        button_layout.addStretch()
        clear_log_btn = QPushButton("清除日志")
        clear_log_btn.setStyleSheet("QPushButton { background-color: #89b4fa; color: #1e1e2e; border: none; padding: 8px 16px; border-radius: 4px; font-weight: bold; } QPushButton:hover { background-color: #b4befe; }")
        clear_log_btn.clicked.connect(self._clear_log)
        button_layout.addWidget(clear_log_btn)
        main_layout.addLayout(button_layout)

    def _apply_mode(self, mode):
        """应用模式"""
        config = MODE_CONFIGS[mode]
        self.current_mode = mode

        # 更新UI
        self.mode_description.setText(
            f"<b>{config['name']}</b><br><br>{config['description']}"
        )
        self.latency_label.setText(f"延迟: {config['latency_ms']} ms")
        self.quality_bar.setValue(int(config["detection_quality"] * 100))

        # 重启定时器
        self.timer.setInterval(config["latency_ms"])

        self._log(f"切换到 {config['name']} 模式")

    def _on_mode_selected(self, button):
        """模式选择变化"""
        text = button.text()
        mode = text.split("(")[1].rstrip(")")
        self._apply_mode(mode)

    def _simulate_frame(self):
        """模拟一帧处理"""
        self.frame_count += 1
        elapsed = time.time() - self.start_time
        fps = self.frame_count / elapsed if elapsed > 0 else 0

        config = MODE_CONFIGS[self.current_mode]
        self.fps_label.setText(f"FPS: {1000/config['latency_ms']:.1f} (实际: {fps:.1f})")

        if self.frame_count % 30 == 0:
            output = self.mock_data.generate_output(
                num_objects=10,
                performance_mode=self.current_mode
            )
            self._log(f"处理帧 #{self.frame_count}, 检测到 {len(output.objects)} 个物体")

    def _log(self, message):
        """记录日志"""
        timestamp = time.strftime("%H:%M:%S")
        self.log_output.append(f"[{timestamp}] {message}")

    def _clear_log(self):
        """清除日志"""
        self.log_output.clear()
        self.frame_count = 0
        self.start_time = time.time()


def main():
    """主函数"""
    parser = argparse.ArgumentParser(
        description="BEV感知性能模式切换演示",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
    python demo_performance_modes.py                  # 默认平衡模式
    python demo_performance_modes.py --initial-mode accuracy  # 精度优先模式

三种模式:
    accuracy  - 精度优先，高延迟
    balanced  - 平衡模式 (默认)
    speed     - 速度优先，低延迟
        """
    )
    parser.add_argument(
        "--initial-mode", type=str, default="balanced",
        choices=["accuracy", "balanced", "speed"],
        help="初始性能模式 (默认: balanced)"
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

    window = PerformanceModeDemoWindow(initial_mode=args.initial_mode)
    window.show()

    print("=" * 60)
    print("BEV感知 - 性能模式演示")
    print("=" * 60)
    print("")
    print("三种性能模式:")
    for mode_id, config in MODE_CONFIGS.items():
        print(f"  {mode_id:10s} - {config['name']}: {config['description']}")
    print("")
    print("点击单选按钮切换模式，观察延迟和FPS的变化")
    print("")

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
