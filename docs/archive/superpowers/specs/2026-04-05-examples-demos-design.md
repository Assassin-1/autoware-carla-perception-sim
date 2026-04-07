---
title: 示例与演示设计文档
date: 2026-04-05
status: 设计完成
---

# BEV感知融合模块 - 示例与演示设计文档

## 概述

本文档描述BEV多传感器融合感知模块的使用示例与演示的设计方案。

## 设计目标

- 提供从简单到复杂的完整演示覆盖
- 支持独立脚本演示和ROS 2环境演示
- 文档与代码紧密结合，易于学习和使用
- 清晰的目录结构，便于发现和使用

## 整体架构

采用**组合方案**：

### 脚本化演示
- 独立Python脚本，用于快速演示和教学
- 无需完整ROS 2环境即可运行
- 便于分步学习和调试

### ROS 2 Launch演示
- 统一的launch文件
- 用于完整ROS 2环境演示
- 符合ROS 2惯例

## 目录结构

示例文件存放在项目根目录的 `examples/` 下：

```
autoware-carla-perception-sim/
├── examples/                           # 示例目录
│   ├── README.md                       # 示例总览和快速开始
│   ├── docs/                           # 详细文档
│   │   ├── demo_performance_modes.md
│   │   └── demo_full_pipeline.md
│   │
│   ├── demo_quickstart.py              # 快速入门
│   ├── demo_mock_data.py               # 模拟数据可视化
│   ├── demo_performance_modes.py       # 三种性能模式切换
│   ├── demo_gui_themes.py              # 深色/浅色主题切换
│   ├── demo_ros_publisher.py           # ROS 2话题发布演示
│   ├── demo_ros_subscriber.py          # ROS 2话题订阅演示
│   ├── demo_full_pipeline.sh           # 端到端完整流水线
│   │
│   └── launch/                          # 示例launch文件
│       ├── demo_complete.launch.py
│       └── demo_mock_with_gui.launch.py
```

## 演示场景详情

### 脚本化演示

| 演示文件 | 功能描述 | ROS 2依赖 | 文档类型 |
|---------|---------|----------|---------|
| `demo_quickstart.py` | 快速入门，展示基本GUI功能 | 否 | 内嵌docstring |
| `demo_mock_data.py` | 模拟BEV数据可视化 | 否 | 内嵌docstring |
| `demo_performance_modes.py` | 三种性能模式切换演示 | 否 | 单独文档 |
| `demo_gui_themes.py` | 深色/浅色主题切换 | 否 | 内嵌docstring |
| `demo_ros_publisher.py` | 发布模拟BEV数据到ROS 2 | 是 | 内嵌docstring |
| `demo_ros_subscriber.py` | 订阅并显示BEV数据 | 是 | 内嵌docstring |
| `demo_full_pipeline.sh` | 端到端完整流水线（需CARLA） | 是 | 单独文档 |

### ROS 2 Launch演示

| Launch文件 | 功能描述 |
|-----------|---------|
| `demo_complete.launch.py` | 完整ROS 2演示 |
| `demo_mock_with_gui.launch.py` | 模拟数据+GUI联合演示 |

## 文档组织

采用**混合方案**：

### 简单示例
- 详细的docstring
- `--help` 提供完整使用说明
- 代码内联注释

适用于：`demo_quickstart.py`, `demo_mock_data.py`, `demo_gui_themes.py`, `demo_ros_publisher.py`, `demo_ros_subscriber.py`

### 复杂示例
- 代码docstring + `--help`
- 单独详细文档：`examples/docs/demo_*.md`
- 包含使用截图、场景说明、输出解释

适用于：`demo_performance_modes.py`, `demo_full_pipeline.sh`

### 总览文档
- `examples/README.md`：所有示例索引、快速开始指南、依赖说明

## 实现要点

### 1. 模块路径处理
所有Python演示脚本需要正确处理模块导入路径：
```python
import sys
from pathlib import Path
project_root = Path(__file__).parent.parent
src_path = project_root / "src"
sys.path.insert(0, str(src_path))
```

### 2. 可选ROS 2依赖
ROS相关功能采用可选导入：
```python
try:
    import rclpy
    from rclpy.node import Node
    HAS_ROS = True
except ImportError:
    HAS_ROS = False
```

### 3. 模拟数据生成
复用现有的 `tests.mock_data` 模块：
```python
from tests.mock_data import BevPerceptionMockData
mock = BevPerceptionMockData()
output = mock.generate_output(num_objects=10, mode='balanced')
```

### 4. 文档标准
- docstring使用Google风格
- `--help` 使用argparse
- 单独文档包含：功能说明、使用步骤、输出示例、常见问题

## 验收标准

- [ ] 所有演示脚本可以独立运行（无ROS 2环境）
- [ ] 所有演示脚本提供 `--help`
- [ ] `examples/README.md` 包含完整索引和快速开始
- [ ] 复杂示例有单独的详细文档
- [ ] ROS 2 launch文件可以在ROS 2环境中运行
- [ ] 所有示例代码有充分注释

## 后续扩展

- 添加视频演示
- 添加CI自动测试示例
- 添加Jupyter Notebook版本教程
- 添加更多CARLA仿真场景示例
