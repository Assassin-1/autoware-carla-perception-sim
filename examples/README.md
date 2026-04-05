# BEV感知融合模块 - 示例与演示

本目录包含BEV多传感器融合感知模块的使用示例和演示。

## 快速开始

### 前置要求

- Python 3.12+
- PyQt5 (用于GUI演示)
- ROS 2 Humble (用于ROS相关演示)

安装依赖：
```bash
pip install -r ../requirements.txt
```

### 运行第一个演示

```bash
cd examples
python demo_quickstart.py
```

## 演示列表

### 无需ROS 2

| 演示 | 描述 | 命令 |
|-----|------|------|
| `demo_quickstart.py` | 快速入门 | `python demo_quickstart.py` |
| `demo_mock_data.py` | 模拟数据可视化 | `python demo_mock_data.py` |
| `demo_performance_modes.py` | 性能模式切换 | `python demo_performance_modes.py` |
| `demo_gui_themes.py` | 主题切换 | `python demo_gui_themes.py` |

### 需要ROS 2

| 演示 | 描述 | 命令 |
|-----|------|------|
| `demo_ros_publisher.py` | ROS 2话题发布 | `python demo_ros_publisher.py` |
| `demo_ros_subscriber.py` | ROS 2话题订阅 | `python demo_ros_subscriber.py` |
| `demo_full_pipeline.sh` | 完整流水线 | `./demo_full_pipeline.sh` |

### ROS 2 Launch文件

| Launch文件 | 描述 | 命令 |
|-----------|------|------|
| `demo_mock_with_gui.launch.py` | 模拟数据+GUI | `ros2 launch examples demo_mock_with_gui.launch.py` |
| `demo_complete.launch.py` | 完整演示 | `ros2 launch examples demo_complete.launch.py` |

## 详细文档

- [性能模式演示](docs/demo_performance_modes.md)
- [完整流水线演示](docs/demo_full_pipeline.md)
