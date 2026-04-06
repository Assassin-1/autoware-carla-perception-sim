#!/usr/bin/env python3
"""
ROS 2话题发布演示

这个演示展示如何发布模拟的BEV感知数据到ROS 2话题。

使用方法:
    python demo_ros_publisher.py
    python demo_ros_publisher.py --topic /my/custom/topic
    python demo_ros_publisher.py --rate 10
"""

import sys
from pathlib import Path

# 添加项目路径
project_root = Path(__file__).parent.parent
src_path = project_root / "src"
sys.path.insert(0, str(src_path))

import argparse
import time

# 检查ROS 2
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    HAS_ROS = True
except ImportError:
    HAS_ROS = False

# 导入模拟数据生成器
sys.path.insert(0, str(project_root))
from tests.mock_data import MockDataGenerator


if HAS_ROS:
    # 尝试导入消息（可选）
    try:
        from bev_perception_fusion.msg import BevPerceptionOutput, BevObject
        HAS_MSGS = True
    except ImportError:
        HAS_MSGS = False
        from std_msgs.msg import String

    class MockBevPublisher(Node):
        """模拟BEV数据发布节点"""

        def __init__(self, topic="/perception/bev_objects", rate=5, mode="balanced"):
            super().__init__("mock_bev_publisher")
            self.mock_data = MockDataGenerator()
            self.mode = mode
            self.frame_count = 0

            # QoS配置
            qos_profile = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                depth=10
            )

            if HAS_MSGS:
                self.publisher = self.create_publisher(
                    BevPerceptionOutput,
                    topic,
                    qos_profile
                )
                self.get_logger().info(f"使用自定义消息类型: BevPerceptionOutput")
            else:
                self.publisher = self.create_publisher(
                    String,
                    topic,
                    qos_profile
                )
                self.get_logger().warn("自定义消息不可用，使用String代替")

            self.timer = self.create_timer(1.0 / rate, self._publish_callback)
            self.get_logger().info(f"发布话题: {topic} @ {rate}Hz")
            self.get_logger().info(f"性能模式: {mode}")

        def _publish_callback(self):
            """发布回调"""
            self.frame_count += 1
            output = self.mock_data.generate_output(
                num_objects=10,
                performance_mode=self.mode
            )

            if HAS_MSGS:
                # 构建真实消息
                msg = BevPerceptionOutput()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = "base_link"
                msg.performance_mode = output.performance_mode

                for obj in output.objects:
                    bev_obj = BevObject()
                    bev_obj.id = obj.id
                    bev_obj.classification_label = obj.classification_label
                    bev_obj.confidence = obj.confidence
                    bev_obj.x = obj.x
                    bev_obj.y = obj.y
                    bev_obj.length = obj.length
                    bev_obj.width = obj.width
                    bev_obj.heading = getattr(obj, 'heading', getattr(obj, 'yaw', 0))
                    msg.objects.append(bev_obj)

                self.publisher.publish(msg)
            else:
                # 使用String模拟
                from std_msgs.msg import String
                msg = String()
                msg.data = f"Frame {self.frame_count}: {len(output.objects)} objects, mode={output.performance_mode}"
                self.publisher.publish(msg)

            if self.frame_count % 30 == 0:
                self.get_logger().info(
                    f"Published frame #{self.frame_count}, {len(output.objects)} objects"
                )
else:
    HAS_MSGS = False
    MockBevPublisher = None


def main():
    """主函数"""
    parser = argparse.ArgumentParser(
        description="BEV感知ROS 2话题发布演示",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
    python demo_ros_publisher.py                      # 默认设置
    python demo_ros_publisher.py --topic /my/topic   # 自定义话题
    python demo_ros_publisher.py --rate 10            # 10Hz发布
    python demo_ros_publisher.py --mode speed         # 速度优先模式
        """
    )
    parser.add_argument(
        "--topic", type=str, default="/perception/bev_objects",
        help="ROS 2话题名称 (默认: /perception/bev_objects)"
    )
    parser.add_argument(
        "--rate", type=float, default=5.0,
        help="发布频率 (Hz) (默认: 5.0)"
    )
    parser.add_argument(
        "--mode", type=str, default="balanced",
        choices=["accuracy", "balanced", "speed"],
        help="性能模式 (默认: balanced)"
    )
    args = parser.parse_args()

    if not HAS_ROS:
        print("错误: 未找到ROS 2，请先安装ROS 2 Humble")
        print("安装指南: https://docs.ros.org/en/humble/Installation.html")
        return 1

    print("=" * 60)
    print("BEV感知 - ROS 2话题发布演示")
    print("=" * 60)
    print("")

    rclpy.init()
    node = MockBevPublisher(
        topic=args.topic,
        rate=args.rate,
        mode=args.mode
    )

    try:
        print("正在发布数据... (按 Ctrl+C 停止)")
        print("")
        print("在另一个终端查看话题:")
        print(f"  ros2 topic echo {args.topic}")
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
