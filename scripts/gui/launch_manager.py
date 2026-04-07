#!/usr/bin/env python3
"""
BEV感知模块 - 可视化启动管理器
功能：
- 启动/关闭CARLA仿真器
- 启动/关闭Autoware Docker容器
- 一键部署BEV感知模块
- 实时显示运行状态和日志
"""

import sys
import os
import subprocess
import threading
from pathlib import Path
from datetime import datetime

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QTextEdit, QGroupBox, QCheckBox,
    QSplitter
)
from PyQt5.QtCore import Qt, QObject, pyqtSignal
from PyQt5.QtGui import QFont, QTextCursor


# 项目根目录
PROJECT_ROOT = Path(__file__).parent.parent
AUTOWARE_DIR = Path.home() / "autoware"
CARLA_DIR = Path.home() / "Carla_0.9.16"


class ProcessSignal(QObject):
    """线程安全的进程输出信号"""
    output = pyqtSignal(str, str)  # (text, color)
    finished = pyqtSignal(int)


class LaunchManagerWindow(QMainWindow):
    """主窗口"""

    def __init__(self):
        super().__init__()
        self.setWindowTitle("BEV感知模块 - 启动管理器")
        self.setMinimumSize(1000, 800)

        self.carla_process = None
        self.autoware_process = None
        self.process_signal = ProcessSignal()

        self._create_ui()
        self._connect_signals()
        self._check_paths()

    def _create_ui(self):
        """创建UI界面"""
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)

        splitter = QSplitter(Qt.Vertical)
        main_layout.addWidget(splitter)

        # 控制面板
        control_pane = QWidget()
        control_layout = QVBoxLayout(control_pane)

        self._create_carla_group(control_layout)
        self._create_autoware_group(control_layout)
        self._create_bev_group(control_layout)

        # 日志面板
        log_pane = QWidget()
        log_layout = QVBoxLayout(log_pane)
        self._create_log_group(log_layout)

        splitter.addWidget(control_pane)
        splitter.addWidget(log_pane)
        splitter.setSizes([350, 450])

    def _create_carla_group(self, parent_layout):
        """创建CARLA控制组"""
        group = QGroupBox("CARLA仿真器")
        layout = QVBoxLayout(group)

        self.carla_status_label = QLabel("状态: 未运行")
        self.carla_status_label.setStyleSheet("color: gray; font-weight: bold;")
        layout.addWidget(self.carla_status_label)

        carla_btn_layout = QHBoxLayout()

        self.carla_start_btn = QPushButton("启动 CARLA")
        self.carla_start_btn.clicked.connect(self.start_carla)
        carla_btn_layout.addWidget(self.carla_start_btn)

        self.carla_stop_btn = QPushButton("停止 CARLA")
        self.carla_stop_btn.clicked.connect(self.stop_carla)
        self.carla_stop_btn.setEnabled(False)
        carla_btn_layout.addWidget(self.carla_stop_btn)

        layout.addLayout(carla_btn_layout)

        self.carla_quality_check = QCheckBox("低质量模式（推荐）")
        self.carla_quality_check.setChecked(True)
        layout.addWidget(self.carla_quality_check)

        self.carla_offscreen_check = QCheckBox("无头模式（无窗口）")
        self.carla_offscreen_check.setChecked(True)
        layout.addWidget(self.carla_offscreen_check)

        parent_layout.addWidget(group)

    def _create_autoware_group(self, parent_layout):
        """创建Autoware控制组"""
        group = QGroupBox("Autoware Docker")
        layout = QVBoxLayout(group)

        self.autoware_status_label = QLabel("状态: 未运行")
        self.autoware_status_label.setStyleSheet("color: gray; font-weight: bold;")
        layout.addWidget(self.autoware_status_label)

        autoware_btn_layout = QHBoxLayout()

        self.autoware_start_btn = QPushButton("启动 Autoware")
        self.autoware_start_btn.clicked.connect(self.start_autoware)
        autoware_btn_layout.addWidget(self.autoware_start_btn)

        self.autoware_stop_btn = QPushButton("停止 Autoware")
        self.autoware_stop_btn.clicked.connect(self.stop_autoware)
        self.autoware_stop_btn.setEnabled(False)
        autoware_btn_layout.addWidget(self.autoware_stop_btn)

        layout.addLayout(autoware_btn_layout)
        parent_layout.addWidget(group)

    def _create_bev_group(self, parent_layout):
        """创建BEV感知模块控制组"""
        group = QGroupBox("BEV感知模块")
        layout = QVBoxLayout(group)

        self.bev_status_label = QLabel("状态: 未部署")
        self.bev_status_label.setStyleSheet("color: gray; font-weight: bold;")
        layout.addWidget(self.bev_status_label)

        bev_btn_layout = QHBoxLayout()

        self.bev_deploy_btn = QPushButton("一键部署BEV模块")
        self.bev_deploy_btn.clicked.connect(self.deploy_bev)
        self.bev_deploy_btn.setEnabled(False)
        bev_btn_layout.addWidget(self.bev_deploy_btn)

        self.bev_verify_btn = QPushButton("验证部署")
        self.bev_verify_btn.clicked.connect(self.verify_bev)
        self.bev_verify_btn.setEnabled(False)
        bev_btn_layout.addWidget(self.bev_verify_btn)

        layout.addLayout(bev_btn_layout)

        self.bev_python_only_check = QCheckBox("仅Python包（推荐）")
        self.bev_python_only_check.setChecked(True)
        layout.addWidget(self.bev_python_only_check)

        parent_layout.addWidget(group)

    def _create_log_group(self, parent_layout):
        """创建日志输出组"""
        group = QGroupBox("日志输出")
        layout = QVBoxLayout(group)

        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setFont(QFont("Monospace", 9))
        self.log_text.setStyleSheet("background-color: #1e1e1e; color: #d4d4d4;")
        layout.addWidget(self.log_text)

        log_btn_layout = QHBoxLayout()

        clear_btn = QPushButton("清空日志")
        clear_btn.clicked.connect(self.clear_log)
        log_btn_layout.addWidget(clear_btn)

        layout.addLayout(log_btn_layout)
        parent_layout.addWidget(group)

    def _connect_signals(self):
        """连接信号"""
        self.process_signal.output.connect(self.append_log)
        self.process_signal.finished.connect(self.on_process_finished)

    def _check_paths(self):
        """检查路径是否存在"""
        if not CARLA_DIR.exists():
            self.append_log(f"⚠ CARLA目录不存在: {CARLA_DIR}", "orange")
        if not AUTOWARE_DIR.exists():
            self.append_log(f"⚠ Autoware目录不存在: {AUTOWARE_DIR}", "orange")
        self.append_log(f"✓ 项目目录: {PROJECT_ROOT}", "green")

    def start_carla(self):
        """启动CARLA仿真器"""
        if self.carla_process and self.carla_process.poll() is None:
            self.append_log("CARLA已在运行中", "yellow")
            return

        cmd = [str(CARLA_DIR / "CarlaUE4.sh")]
        cmd.append("-prefernvidia")

        if self.carla_quality_check.isChecked():
            cmd.append("-quality-level=Low")
        if self.carla_offscreen_check.isChecked():
            cmd.append("-RenderOffScreen")
        cmd.append("-carla-rpc-host=127.0.0.1")
        cmd.append("-carla-stream-host=127.0.0.1")

        self.append_log(f"启动CARLA: {' '.join(cmd)}", "cyan")

        try:
            self.carla_process = subprocess.Popen(
                cmd,
                cwd=str(CARLA_DIR),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                universal_newlines=True
            )
            self.carla_status_label.setText("状态: 运行中")
            self.carla_status_label.setStyleSheet("color: green; font-weight: bold;")
            self.carla_start_btn.setEnabled(False)
            self.carla_stop_btn.setEnabled(True)
            self._read_process_output(self.carla_process, "CARLA")
        except Exception as e:
            self.append_log(f"启动CARLA失败: {e}", "red")
            self.carla_status_label.setText("状态: 启动失败")
            self.carla_status_label.setStyleSheet("color: red; font-weight: bold;")

    def stop_carla(self):
        """停止CARLA"""
        if self.carla_process:
            self.carla_process.terminate()
            try:
                self.carla_process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.carla_process.kill()
            self.carla_process = None
        self.carla_status_label.setText("状态: 未运行")
        self.carla_status_label.setStyleSheet("color: gray; font-weight: bold;")
        self.carla_start_btn.setEnabled(True)
        self.carla_stop_btn.setEnabled(False)
        self.append_log("CARLA已停止", "orange")

    def start_autoware(self):
        """启动Autoware Docker"""
        if self.autoware_process and self.autoware_process.poll() is None:
            self.append_log("Autoware已在运行中", "yellow")
            return

        cmd = [
            "docker", "run", "-it", "--rm", "--net=host", "--gpus", "all",
            "-e", "LOCAL_UID=0", "-e", "LOCAL_GID=0",
            "-e", "LOCAL_USER=root", "-e", "LOCAL_GROUP=root",
            "-e", f"DISPLAY={os.environ.get('DISPLAY', ':1')}",
            "-v", "/tmp/.X11-unix:/tmp/.X11-unix:ro",
            "-e", f"XAUTHORITY={os.environ.get('XAUTHORITY', '')}",
            "-e", f"XDG_RUNTIME_DIR={os.environ.get('XDG_RUNTIME_DIR', '')}",
            "-e", "NVIDIA_DRIVER_CAPABILITIES=all",
            "-e", "TZ=Asia/Shanghai",
            "-v", f"{AUTOWARE_DIR}:/workspace",
            "-v", f"{Path.home()}/autoware_map/Town01:/autoware_map:ro",
            "-v", f"{Path.home()}/autoware_data:/autoware_data:rw",
            "-v", f"{PROJECT_ROOT}:/autoware-carla-perception-sim:rw",
            "ghcr.io/autowarefoundation/autoware:universe-devel-cuda",
            "/bin/bash"
        ]

        self.append_log(f"启动Autoware Docker: {' '.join(cmd[:10])}...", "cyan")

        try:
            self.autoware_process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                universal_newlines=True
            )
            self.autoware_status_label.setText("状态: 运行中")
            self.autoware_status_label.setStyleSheet("color: green; font-weight: bold;")
            self.autoware_start_btn.setEnabled(False)
            self.autoware_stop_btn.setEnabled(True)
            self.bev_deploy_btn.setEnabled(True)
            self._read_process_output(self.autoware_process, "Autoware")
        except Exception as e:
            self.append_log(f"启动Autoware失败: {e}", "red")
            self.autoware_status_label.setText("状态: 启动失败")
            self.autoware_status_label.setStyleSheet("color: red; font-weight: bold;")

    def stop_autoware(self):
        """停止Autoware"""
        if self.autoware_process:
            self.autoware_process.terminate()
            try:
                self.autoware_process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.autoware_process.kill()
            self.autoware_process = None
        self.autoware_status_label.setText("状态: 未运行")
        self.autoware_status_label.setStyleSheet("color: gray; font-weight: bold;")
        self.autoware_start_btn.setEnabled(True)
        self.autoware_stop_btn.setEnabled(False)
        self.bev_deploy_btn.setEnabled(False)
        self.bev_verify_btn.setEnabled(False)
        self.append_log("Autoware已停止", "orange")

    def deploy_bev(self):
        """部署BEV感知模块"""
        self.append_log("开始部署BEV感知模块...", "cyan")
        self.bev_status_label.setText("状态: 部署中...")
        self.bev_status_label.setStyleSheet("color: yellow; font-weight: bold;")

        deploy_script = PROJECT_ROOT / "scripts" / "deploy-in-container.sh"
        if not deploy_script.exists():
            self.append_log(f"部署脚本不存在: {deploy_script}", "red")
            self.bev_status_label.setText("状态: 部署失败")
            self.bev_status_label.setStyleSheet("color: red; font-weight: bold;")
            return

        cmd = [str(deploy_script)]
        if self.bev_python_only_check.isChecked():
            cmd.append("--python-only")

        self.append_log(f"执行部署: {' '.join(cmd)}", "cyan")

        try:
            result = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=300
            )

            if result.stdout:
                self.append_log(result.stdout, "white")
            if result.stderr:
                self.append_log(result.stderr, "red")

            if result.returncode == 0:
                self.bev_status_label.setText("状态: 已部署")
                self.bev_status_label.setStyleSheet("color: green; font-weight: bold;")
                self.bev_verify_btn.setEnabled(True)
                self.append_log("✓ BEV感知模块部署成功", "green")
            else:
                self.bev_status_label.setText("状态: 部署失败")
                self.bev_status_label.setStyleSheet("color: red; font-weight: bold;")
                self.append_log(f"✗ 部署失败，返回码: {result.returncode}", "red")

        except subprocess.TimeoutExpired:
            self.append_log("✗ 部署超时（5分钟）", "red")
            self.bev_status_label.setText("状态: 部署超时")
            self.bev_status_label.setStyleSheet("color: orange; font-weight: bold;")
        except Exception as e:
            self.append_log(f"✗ 部署异常: {e}", "red")
            self.bev_status_label.setText("状态: 部署异常")
            self.bev_status_label.setStyleSheet("color: red; font-weight: bold;")

    def verify_bev(self):
        """验证BEV部署"""
        self.append_log("验证功能需要在Autoware容器内执行", "yellow")
        self.append_log("请在Autoware容器内运行: ros2 pkg list | grep bev_", "cyan")

    def _read_process_output(self, process, name):
        """读取进程输出"""
        def reader():
            for line in process.stdout:
                line = line.rstrip()
                if line:
                    self.process_signal.output.emit(line, "white")
            return_code = process.wait()
            self.process_signal.finished.emit(return_code)

        thread = threading.Thread(target=reader, daemon=True)
        thread.start()

    def append_log(self, text, color="white"):
        """添加日志"""
        timestamp = datetime.now().strftime("%H:%M:%S")
        color_map = {
            "white": "#d4d4d4",
            "green": "#6a9955",
            "red": "#f44747",
            "yellow": "#dcdcaa",
            "orange": "#ce9178",
            "cyan": "#4ec9b0"
        }
        html_color = color_map.get(color, "#d4d4d4")
        colored_text = f'<span style="color: {html_color};">[{timestamp}] {text}</span><br>'

        self.log_text.moveCursor(QTextCursor.End)
        self.log_text.insertHtml(colored_text)
        self.log_text.ensureCursorVisible()

    def clear_log(self):
        self.log_text.clear()

    def on_process_finished(self, return_code):
        """进程结束回调"""
        if return_code == 0:
            self.append_log(f"进程正常结束 (返回码: {return_code})", "green")
        else:
            self.append_log(f"进程异常结束 (返回码: {return_code})", "red")

        if self.carla_process and self.carla_process.poll() is not None:
            self.carla_process = None
            self.carla_status_label.setText("状态: 未运行")
            self.carla_status_label.setStyleSheet("color: gray; font-weight: bold;")
            self.carla_start_btn.setEnabled(True)
            self.carla_stop_btn.setEnabled(False)

        if self.autoware_process and self.autoware_process.poll() is not None:
            self.autoware_process = None
            self.autoware_status_label.setText("状态: 未运行")
            self.autoware_status_label.setStyleSheet("color: gray; font-weight: bold;")
            self.autoware_start_btn.setEnabled(True)
            self.autoware_stop_btn.setEnabled(False)
            self.bev_deploy_btn.setEnabled(False)
            self.bev_verify_btn.setEnabled(False)

    def closeEvent(self, event):
        """关闭窗口时清理进程"""
        if self.carla_process:
            self.carla_process.terminate()
            try:
                self.carla_process.wait(timeout=2)
            except:
                self.carla_process.kill()
        if self.autoware_process:
            self.autoware_process.terminate()
            try:
                self.autoware_process.wait(timeout=2)
            except:
                self.autoware_process.kill()
        event.accept()


def main():
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    window = LaunchManagerWindow()
    window.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
