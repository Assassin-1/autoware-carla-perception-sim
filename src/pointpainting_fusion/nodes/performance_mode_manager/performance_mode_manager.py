#!/usr/bin/env python3
"""
性能模式管理节点 — 运行动态切换 accuracy / balanced / speed 模式。

三种模式：
  accuracy  — ResNet101 语义分割, 低阈值(0.3), 小体素(0.05m), 离线标注/极限精度
  balanced  — ResNet50,  中阈值(0.5), 中体素(0.10m), 常规在线部署 (默认)
  speed     — MobileNetV2, 高阈值(0.7), 大体素(0.15m), 边缘计算/实时推理

配置文件：
  config/performance_mode/{accuracy_mode, balanced_mode, speed_mode}.yaml

切换方式：
  启动时: ros2 run ... --ros-args -p mode:=speed
  运行时: ros2 param set /performance_mode_manager mode speed

发布:
  /perception/performance_mode/current (String, latched)
    语义一致性检查器、融合节点等订阅此话题，收到后自动调整参数。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from rcl_interfaces.msg import SetParametersResult
import yaml
import os
from pathlib import Path


class PerformanceModeManager(Node):
    """
    性能模式管理器。

    工作流程：
      1. 启动时加载三个 YAML 配置文件
      2. 发布当前模式到 /perception/performance_mode/current
      3. 监听参数变更 (ros2 param set)，收到后切换模式并重新发布
    """

    def __init__(self):
        super().__init__('performance_mode_manager')

        # ── 参数声明 ──
        self.declare_parameter('mode', 'balanced')
        self.declare_parameter('config_dir', '')

        # ── 配置文件路径 ──
        # 自动检测容器内/宿主机的项目路径，避免硬编码路径失效
        config_dir = self.get_parameter('config_dir').value
        if not config_dir:
            candidates = [
                '/workspace/src/pointpainting_fusion/config/performance_mode',
                '/autoware-carla-perception-sim/src/pointpainting_fusion/config/performance_mode',
                os.path.expanduser('~/autoware-carla-perception-sim/src/pointpainting_fusion/config/performance_mode'),
            ]
            config_dir = ''
            for c in candidates:
                if os.path.isdir(c):
                    config_dir = c
                    break
            if not config_dir:
                # 最终回退：尝试从自身文件位置推导
                config_dir = str(Path(__file__).resolve().parent.parent.parent /
                                 'config' / 'performance_mode')
        self.config_dir = Path(config_dir)

        # ── 加载所有模式配置 ──
        self.mode_configs = {}
        self._load_mode_configs()

        # ── 当前模式 ──
        self.current_mode = self.get_parameter('mode').value
        self.get_logger().info(f'Initial mode: {self.current_mode}')

        # 监听 ros2 param set 动态切换
        self.add_on_set_parameters_callback(self._on_parameter_change)

        # ── QoS: latched topic → 新订阅者立即收到最新模式 ──
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,  # latched
            depth=1
        )

        # ── 发布者 ──
        self.mode_pub = self.create_publisher(
            String,
            '/perception/performance_mode/current',
            qos_profile
        )

        # 启动时立即发布一次当前模式 (latched topic 保证新节点收到)
        self._publish_current_mode()

        self.get_logger().info(
            'PointPainting performance mode manager initialized')

    def _load_mode_configs(self):
        """
        从 YAML 文件加载三种模式的语义分割配置参数。

        每个 YAML 文件包含：
          - model: 分割模型名称 (ResNet101/ResNet50/MobileNetV2)
          - confidence_threshold: 置信度阈值
          - voxel_size: 体素尺寸 (m)
          - point_radius: 点云搜索半径 (m)
        """
        mode_files = [
            'accuracy_mode.yaml',
            'balanced_mode.yaml',
            'speed_mode.yaml',
        ]

        for mode_file in mode_files:
            mode_path = self.config_dir / mode_file
            if mode_path.exists():
                with open(mode_path, 'r') as f:
                    mode_name = mode_file.replace('_mode.yaml', '')
                    self.mode_configs[mode_name] = yaml.safe_load(f)
                    self.get_logger().info(
                        f'Loaded config for mode: {mode_name}')
            else:
                self.get_logger().warn(
                    f'Config file not found: {mode_path}')

    def _on_parameter_change(self, params):
        """
        ros2 param set 回调。

        验证新 mode 是否合法 (必须在已加载的 mode_configs 中)，
        合法则调用 _apply_mode 切换。
        """
        result = SetParametersResult(successful=True)

        for param in params:
            if param.name == 'mode':
                new_mode = param.value
                if new_mode in self.mode_configs:
                    self._apply_mode(new_mode)
                    result.successful = True
                    result.reason = f'Switched to {new_mode} mode'
                else:
                    result.successful = False
                    result.reason = (
                        f'Unknown mode: {new_mode}. '
                        f'Available: {list(self.mode_configs.keys())}')

        return result

    def _apply_mode(self, mode: str):
        """
        切换性能模式并发布通知。

        语义一致性检查器 (semantic_consistency_checker_node) 订阅
        /perception/performance_mode/current，收到后自动调整
        boost/penalty/min_points/min_ratio 参数。
        """
        self.current_mode = mode
        config = self.mode_configs.get(mode, {})

        self.get_logger().info(
            f'Applying {mode} mode: '
            f'model={config.get("model", "?")}, '
            f'confidence={config.get("confidence_threshold", "?")}, '
            f'voxel={config.get("voxel_size", "?")}m, '
            f'radius={config.get("point_radius", "?")}m')

        self._publish_current_mode()

    def _publish_current_mode(self):
        """发布当前模式 (latched topic)。"""
        mode_msg = String()
        mode_msg.data = self.current_mode
        self.mode_pub.publish(mode_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PerformanceModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
