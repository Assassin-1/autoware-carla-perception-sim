#!/usr/bin/env python3
"""
GUI主题切换演示

这个演示展示如何在深色和浅色主题之间切换。

使用方法:
    python demo_gui_themes.py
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
    QWidget, QLabel, QPushButton, QComboBox, QGroupBox,
    QTableWidget, QTableWidgetItem, QHeaderView
)
from PyQt5.QtCore import Qt


DARK_STYLE = """
QMainWindow {
    background-color: #1e1e2e;
}
QWidget {
    background-color: #1e1e2e;
    color: #cdd6f4;
}
QGroupBox {
    border: 2px solid #45475a;
    border-radius: 8px;
    margin-top: 10px;
    padding-top: 10px;
    font-weight: bold;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 5px;
}
QPushButton {
    background-color: #89b4fa;
    color: #1e1e2e;
    border: none;
    padding: 8px 16px;
    border-radius: 4px;
    font-weight: bold;
}
QPushButton:hover {
    background-color: #b4befe;
}
QPushButton:pressed {
    background-color: #74c7ec;
}
QTableWidget {
    background-color: #313244;
    border: 1px solid #45475a;
    gridline-color: #45475a;
}
QTableWidget::item {
    padding: 4px;
}
QTableWidget::item:selected {
    background-color: #89b4fa;
    color: #1e1e2e;
}
QHeaderView::section {
    background-color: #45475a;
    color: #cdd6f4;
    padding: 6px;
    border: none;
    border-right: 1px solid #313244;
}
QComboBox {
    background-color: #313244;
    border: 1px solid #45475a;
    padding: 4px;
    border-radius: 4px;
}
QComboBox::drop-down {
    border: none;
}
QComboBox::down-arrow {
    border-left: 5px solid transparent;
    border-right: 5px solid transparent;
    border-top: 5px solid #cdd6f4;
}
"""

LIGHT_STYLE = """
QMainWindow {
    background-color: #eff1f5;
}
QWidget {
    background-color: #eff1f5;
    color: #4c4f69;
}
QGroupBox {
    border: 2px solid #ccd0da;
    border-radius: 8px;
    margin-top: 10px;
    padding-top: 10px;
    font-weight: bold;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 5px;
}
QPushButton {
    background-color: #1e66f5;
    color: #eff1f5;
    border: none;
    padding: 8px 16px;
    border-radius: 4px;
    font-weight: bold;
}
QPushButton:hover {
    background-color: #7287fd;
}
QPushButton:pressed {
    background-color: #179299;
}
QTableWidget {
    background-color: #ffffff;
    border: 1px solid #ccd0da;
    gridline-color: #ccd0da;
}
QTableWidget::item {
    padding: 4px;
}
QTableWidget::item:selected {
    background-color: #1e66f5;
    color: #eff1f5;
}
QHeaderView::section {
    background-color: #ccd0da;
    color: #4c4f69;
    padding: 6px;
    border: none;
    border-right: 1px solid #bcc0cc;
}
QComboBox {
    background-color: #ffffff;
    border: 1px solid #ccd0da;
    padding: 4px;
    border-radius: 4px;
}
QComboBox::drop-down {
    border: none;
}
QComboBox::down-arrow {
    border-left: 5px solid transparent;
    border-right: 5px solid transparent;
    border-top: 5px solid #4c4f69;
}
"""


class ThemeDemoWindow(QMainWindow):
    """主题演示窗口"""

    def __init__(self):
        super().__init__()
        self.current_theme = "dark"
        self._create_ui()
        self.setWindowTitle("BEV感知 - 主题切换演示")
        self.setMinimumSize(700, 500)
        self._apply_theme()

    def _create_ui(self):
        """创建UI"""
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)

        # 顶部：主题选择器
        top_layout = QHBoxLayout()
        top_layout.addWidget(QLabel("选择主题:"))
        self.theme_combo = QComboBox()
        self.theme_combo.addItems(["深色 (Dark)", "浅色 (Light)"])
        self.theme_combo.currentIndexChanged.connect(self._on_theme_changed)
        top_layout.addWidget(self.theme_combo)
        top_layout.addStretch()
        main_layout.addLayout(top_layout)

        # 中间：内容区域
        content_layout = QHBoxLayout()

        # 左侧：信息面板
        info_group = QGroupBox("系统信息")
        info_layout = QVBoxLayout()
        info_layout.addWidget(QLabel("BEV多传感器融合感知模块"))
        info_layout.addWidget(QLabel("版本: 0.1.0"))
        info_layout.addWidget(QLabel("状态: 运行中"))
        info_layout.addStretch()
        info_group.setLayout(info_layout)
        content_layout.addWidget(info_group, stretch=1)

        # 右侧：检测列表
        table_group = QGroupBox("检测结果")
        table_layout = QVBoxLayout()
        self.table = QTableWidget()
        self.table.setColumnCount(4)
        self.table.setHorizontalHeaderLabels(["ID", "类型", "置信度", "距离"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)

        # 填充示例数据
        sample_data = [
            (1, "car", 0.95, "12.5m"),
            (2, "pedestrian", 0.88, "8.2m"),
            (3, "bicycle", 0.76, "15.0m"),
            (4, "car", 0.92, "22.1m"),
            (5, "truck", 0.85, "35.8m"),
        ]
        self.table.setRowCount(len(sample_data))
        for row, (obj_id, obj_type, conf, dist) in enumerate(sample_data):
            self.table.setItem(row, 0, QTableWidgetItem(str(obj_id)))
            self.table.setItem(row, 1, QTableWidgetItem(obj_type))
            self.table.setItem(row, 2, QTableWidgetItem(f"{conf:.2f}"))
            self.table.setItem(row, 3, QTableWidgetItem(dist))

        table_layout.addWidget(self.table)
        table_group.setLayout(table_layout)
        content_layout.addWidget(table_group, stretch=2)

        main_layout.addLayout(content_layout)

        # 底部：按钮
        bottom_layout = QHBoxLayout()
        bottom_layout.addStretch()
        refresh_btn = QPushButton("刷新数据")
        bottom_layout.addWidget(refresh_btn)
        close_btn = QPushButton("关闭")
        close_btn.clicked.connect(self.close)
        bottom_layout.addWidget(close_btn)
        main_layout.addLayout(bottom_layout)

    def _on_theme_changed(self, index):
        """主题变化"""
        self.current_theme = "dark" if index == 0 else "light"
        self._apply_theme()

    def _apply_theme(self):
        """应用主题"""
        if self.current_theme == "dark":
            qApp.setStyleSheet(DARK_STYLE)
        else:
            qApp.setStyleSheet(LIGHT_STYLE)


def main():
    """主函数"""
    parser = argparse.ArgumentParser(
        description="BEV感知GUI主题切换演示",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
    python demo_gui_themes.py          # 运行主题切换演示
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

    window = ThemeDemoWindow()
    window.show()

    print("=" * 60)
    print("BEV感知 - GUI主题切换演示")
    print("=" * 60)
    print("")
    print("使用下拉菜单在深色和浅色主题之间切换")
    print("")

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
