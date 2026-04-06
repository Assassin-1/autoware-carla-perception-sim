#!/usr/bin/env python3
"""
快速入门演示 - 展示基本GUI功能

这个演示展示如何创建一个简单的BEV感知可视化界面，
无需ROS 2环境即可运行。

使用方法:
    python demo_quickstart.py
"""

import sys
from pathlib import Path

# 添加项目路径
project_root = Path(__file__).parent.parent
src_path = project_root / "src"
sys.path.insert(0, str(src_path))

import argparse
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget, QLabel, QPushButton
from PyQt5.QtCore import Qt


class QuickStartWindow(QMainWindow):
    """快速入门演示窗口"""

    def __init__(self):
        super().__init__()
        self.setWindowTitle("BEV感知 - 快速入门")
        self.setMinimumSize(600, 400)
        self._create_ui()

    def _create_ui(self):
        """创建UI"""
        central = QWidget()
        central.setStyleSheet("background-color: #1e1e2e;")
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)

        # 标题
        title = QLabel("BEV多传感器融合感知模块")
        title.setAlignment(Qt.AlignCenter)
        title.setStyleSheet("font-size: 24px; font-weight: bold; margin: 20px; color: #cdd6f4;")
        layout.addWidget(title)

        # 功能列表
        features = QLabel(
            "功能特性:\n\n"
            "  • 三模态传感器融合 (相机 + LiDAR + 雷达)\n"
            "  • 三种性能模式 (精度优先 / 平衡 / 速度优先)\n"
            "  • 双输出格式 (Autoware标准 + BEV格式)\n"
            "  • 双GUI方案 (PyQt独立应用 + RViz2插件)\n"
        )
        features.setStyleSheet("font-size: 14px; padding: 20px; background: #313244; border-radius: 8px; color: #cdd6f4;")
        layout.addWidget(features)

        # 按钮
        btn = QPushButton("查看更多演示")
        btn.setStyleSheet("QPushButton { background-color: #89b4fa; color: #1e1e2e; border: none; padding: 10px 16px; border-radius: 4px; font-weight: bold; font-size: 14px; } QPushButton:hover { background-color: #b4befe; }")
        btn.clicked.connect(self._on_button_click)
        layout.addWidget(btn)

        # 底部说明
        footer = QLabel("查看 examples/ 目录获取更多演示")
        footer.setAlignment(Qt.AlignCenter)
        footer.setStyleSheet("color: #cdd6f4; margin-top: 20px;")
        layout.addWidget(footer)

        layout.addStretch()

    def _on_button_click(self):
        """按钮点击回调"""
        print("→ 查看 examples/ 目录获取更多演示!")


def main():
    """主函数"""
    parser = argparse.ArgumentParser(
        description="BEV感知快速入门演示",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
    python demo_quickstart.py          # 运行快速入门演示
        """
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

    window = QuickStartWindow()
    window.show()

    print("=" * 60)
    print("BEV感知 - 快速入门演示")
    print("=" * 60)
    print("")
    print("这是一个简单的演示，展示基本GUI功能。")
    print("查看 examples/ 目录获取更多演示:")
    print("  - demo_mock_data.py          模拟数据可视化")
    print("  - demo_performance_modes.py  性能模式切换")
    print("  - demo_gui_themes.py         主题切换")
    print("")

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
