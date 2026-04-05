#!/usr/bin/env python3
"""
ROS 2话题订阅演示

这个演示展示如何订阅和显示BEV感知数据。

使用方法:
    python demo_ros_subscriber.py
    python demo_ros_subscriber.py --topic /my/custom/topic
"""

import sys
from pathlib import Path

# 添加项目路径
project_root = Path(__file__).parent.parent
src_path = project_root / "src"
sys.path.insert(0, str(src_path))

import argparse
from collections import deque

# 检查ROS 2
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    HAS_ROS = True
except ImportError:
    HAS_ROS = False

# 导入模拟数据生成器（用于无ROS模式）
sys.path.insert(0, str(project_root))


if HAS_ROS:
    # 尝试导入消息（可选）
    try:
        from bev_perception_fusion.msg import BevPerceptionOutput
        HAS_MSGS = True
    except ImportError:
        HAS_MSGS = False
        from std_msgs.msg import String

    class BevSubscriber(Node):
        """BEV数据订阅节点"""

        def __init__(self, topic="/perception/bev_objects"):
            super().__init__("bev_subscriber")
            self.message_count = 0
            self.recent_objects = deque(maxlen=100)

            # QoS配置
            qos_profile = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                depth=10
            )

            if HAS_MSGS:
                self.subscription = self.create_subscription(
                    BevPerceptionOutput,
                    topic,
                    self._bev_callback,
                    qos_profile
                )
                self.get_logger().info(f"订阅话题 (自定义消息): {topic}")
            else:
                self.subscription = self.create_subscription(
                    String,
                    topic,
                    self._string_callback,
                    qos_profile
                )
                self.get_logger().warn(f"订阅话题 (String): {topic}")
                self.get_logger().warn("自定义消息不可用，显示基础信息")

            # 统计定时器
            self.stats_timer = self.create_timer(5.0, self._print_stats)

        def _bev_callback(self, msg):
            """BEV消息回调"""
            self.message_count += 1
            self.recent_objects.extend([obj.id for obj in msg.objects])

            if self.message_count % 10 == 0:
                self.get_logger().info(
                    f"收到 #{self.message_count} | "
                    f"模式: {msg.performance_mode} | "
                    f"物体: {len(msg.objects)}"
                )

        def _string_callback(self, msg):
            """String消息回调"""
            self.message_count += 1
            if self.message_count % 10 == 0:
                self.get_logger().info(f"收到 #{self.message_count}: {msg.data}")

        def _print_stats(self):
            """打印统计信息"""
            if self.message_count == 0:
                return

            unique_objects = len(set(self.recent_objects))
            self.get_logger().info(
                f"统计: 总消息 {self.message_count} | "
                f"最近唯一ID {unique_objects}"
            )
else:
    HAS_MSGS = False
    BevSubscriber = None


def main():
    """主函数"""
    parser = argparse.ArgumentParser(
        description="BEV感知ROS 2话题订阅演示",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
    python demo_ros_subscriber.py                      # 默认设置
    python demo_ros_subscriber.py --topic /my/topic   # 自定义话题
        """
    )
    parser.add_argument(
        "--topic", type=str, default="/perception/bev_objects",
        help="ROS 2话题名称 (默认: /perception/bev_objects)"
    )
    args = parser.parse_args()

    if not HAS_ROS:
        print("错误: 未找到ROS 2，请先安装ROS 2 Humble")
        print("安装指南: https://docs.ros.org/en/humble/Installation.html")
        return 1

    print("=" * 60)
    print("BEV感知 - ROS 2话题订阅演示")
    print("=" * 60)
    print("")
    print("确保先在另一个终端运行发布者:")
    print("  python demo_ros_publisher.py")
    print("")

    rclpy.init()
    node = BevSubscriber(topic=args.topic)

    try:
        print("正在订阅数据... (按 Ctrl+C 停止)")
        print("")
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("")
        print("收到停止信号")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print("已关闭")

    return 0


if __name__ == "__main__":
    sys.exit(main())
