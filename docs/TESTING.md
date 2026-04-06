# 测试指南

本文档说明如何编译、运行和测试本项目的各个模块。

## 前置条件

- ROS 2 Humble
- Python 3.12+
- CARLA 0.9.16+ (可选，用于完整测试)
- Autoware Universe (可选，用于完整测试)

## 快速测试（无需ROS）

### 快速核心模块测试

```bash
cd /path/to/autoware-carla-perception-sim
python3 scripts/test_core_modules.py
```

### 集成测试

```bash
cd /path/to/autoware-carla-perception-sim
python3 tests/test_integration.py
```

集成测试包含：
- 配置管理器数据流测试
- 数据处理器与模拟数据测试
- 变更检测逻辑测试
- GUI组件导入测试
- 端到端数据流测试

## 1. 编译项目

### 1.1 工作空间设置

将项目链接到Autoware工作空间或创建独立工作空间：

```bash
# 方式1: 在Autoware工作空间中编译
cd /home/ryan/autoware
colcon build --packages-select bev_perception_fusion carla_sensor_extension bev_perception_gui

# 方式2: 创建独立工作空间
mkdir -p ~/bev_ws/src
cd ~/bev_ws/src
ln -s /home/ryan/autoware-carla-perception-sim/src/* .
cd ~/bev_ws
colcon build
```

### 1.2 编译依赖安装

```bash
# ROS 2依赖
sudo apt update
sudo apt install -y \
  ros-humble-rclpy \
  ros-humble-std-msgs \
  ros-humble-sensor-msgs \
  ros-humble-geometry-msgs \
  ros-humble-ament-cmake-python

# Python依赖
pip3 install numpy pyyaml pyqt5
```

## 2. 单元测试

### 2.1 测试消息定义

```bash
# Source工作空间
source ~/autoware/install/setup.bash

# 检查消息是否正确生成
ros2 interface show bev_perception_fusion/msg/BevObject
ros2 interface show bev_perception_fusion/msg/BevPerceptionOutput
ros2 interface show bev_perception_gui/msg/GuiCommand
```

### 2.2 测试配置管理器

创建Python测试脚本：

```python
#!/usr/bin/env python3
from bev_perception_core import BevPerceptionConfig

# 测试配置加载
config = BevPerceptionConfig()
print(f"Default theme: {config.get('theme')}")
print(f"X range: {config.get('bev_view.x_range')}")

# 测试设置值
config.set('theme', 'light')
print(f"After set theme: {config.get('theme')}")
```

### 2.3 测试数据处理器

```python
#!/usr/bin/env python3
from bev_perception_core import BevDataProcessor
import numpy as np

# 测试BEV投影
points = np.random.rand(100, 3) * 100 - 50
bev_grid = BevDataProcessor.project_to_bev(points)
print(f"BEV grid shape: {bev_grid.shape}")
```

## 3. 集成测试

### 3.1 启动性能模式管理节点

```bash
# 终端1: 启动性能模式管理器
source ~/autoware/install/setup.bash
ros2 run bev_perception_fusion performance_mode_manager.py

# 终端2: 查看可用参数
ros2 param list /performance_mode_manager
ros2 param get /performance_mode_manager mode

# 终端2: 切换性能模式
ros2 param set /performance_mode_manager mode accuracy
ros2 param set /performance_mode_manager mode balanced
ros2 param set /performance_mode_manager mode speed
```

### 3.2 测试GUI（无ROS）

```bash
# 测试PyQt GUI（需要显示）
source ~/autoware/install/setup.bash
cd /path/to/autoware-carla-perception-sim/src/bev_perception_gui
python3 -c "
from PyQt5.QtWidgets import QApplication
from bev_perception_qt.widgets.bev_view_widget import BevViewWidget
from bev_perception_core import BevPerceptionConfig
import sys

app = QApplication(sys.argv)
config = BevPerceptionConfig()
view = BevViewWidget(config)
view.show()
# 关闭窗口后退出
sys.exit(app.exec_())
"
```

### 3.3 完整ROS 2测试流程

```bash
# 终端1: 启动核心节点
source ~/autoware/install/setup.bash
ros2 launch bev_perception_fusion bev_fusion_pipeline.launch.py

# 终端2: 发布测试数据（模拟检测结果）
source ~/autoware/install/setup.bash
ros2 topic pub /perception/object_recognition/output/autoware_objects \
  autoware_perception_msgs/msg/DetectedObjects \
  "{header: {stamp: {sec: 0, nanosec: 0}, frame_id: 'map'}, objects: []}"

# 终端3: 监听BEV输出
source ~/autoware/install/setup.bash
ros2 topic echo /perception/object_recognition/output/bev_objects
```

## 4. CARLA集成测试

### 4.1 启动CARLA（三种方式）

**方式1: 单机Docker**
```bash
cd /path/to/autoware-carla-perception-sim
./scripts/start_carla_remote.sh
```

**方式2: 宿主机CARLA**
```bash
cd /path/to/autoware-carla-perception-sim
./scripts/start_carla_host.sh
```

**方式3: 远程CARLA**
```bash
# 在远程机器启动CARLA
./CarlaUE4.sh -carla-world-port=2000

# 本机设置环境变量
export CARLA_HOST=192.168.1.100
export CARLA_PORT=2000
```

### 4.2 测试雷达数据

```bash
# 启动雷达发布节点
source ~/autoware/install/setup.bash
ros2 run carla_sensor_extension radar_publisher

# 检查雷达话题
ros2 topic list | grep radar
ros2 topic hz /sensing/radar/front/raw
```

## 5. GUI测试

### 5.1 启动PyQt GUI

```bash
# 方式1: 直接运行脚本
source ~/autoware/install/setup.bash
ros2 run bev_perception_gui run_gui.py

# 方式2: 使用launch文件
source ~/autoware/install/setup.bash
ros2 launch bev_perception_gui gui.launch.py
```

### 5.2 GUI功能测试清单

- [ ] BEV视图显示正常
- [ ] 鼠标滚轮缩放正常
- [ ] 鼠标拖拽平移正常
- [ ] 性能模式切换按钮工作
- [ ] 检测列表显示正常
- [ ] 点击检测项显示详情正常
- [ ] 菜单栏功能正常
- [ ] 状态栏信息更新正常

## 6. 调试技巧

### 6.1 ROS 2节点调试

```bash
# 查看节点日志
ros2 run rqt_console rqt_console

# 节点图可视化
ros2 run rqt_graph rqt_graph

# 话题监控
ros2 topic hz /perception/object_recognition/output/bev_objects
ros2 topic bw /perception/object_recognition/output/bev_objects
```

### 6.2 Python调试

在代码中添加：
```python
import pdb; pdb.set_trace()
```

或使用logging：
```python
import logging
logging.basicConfig(level=logging.DEBUG)
logger = logging.getLogger(__name__)
logger.debug("Debug message")
```

## 7. 常见问题

### Q1: 编译时找不到消息定义
**A**: 确保先编译消息包，再编译依赖包
```bash
colcon build --packages-select bev_perception_fusion
source install/setup.bash
colcon build --packages-select bev_perception_gui
```

### Q2: ImportError: No module named 'bev_perception_core'
**A**: 确保source了工作空间
```bash
source ~/autoware/install/setup.bash
```

### Q3: PyQt5无法显示
**A**: 检查X11显示设置
```bash
echo $DISPLAY
xhost +local:docker  # 如果在Docker中运行
```

## 8. 集成测试

### 8.1 运行集成测试

集成测试不需要ROS 2环境，可以直接运行：

```bash
cd /path/to/autoware-carla-perception-sim
python3 tests/test_integration.py
```

### 8.2 集成测试内容

| 测试项 | 说明 |
|--------|------|
| 配置管理器数据流 | 测试配置保存/重载/数据一致性 |
| 数据处理器与模拟数据 | 测试BEV投影、IoU计算与模拟数据 |
| 变更检测逻辑 | 验证变更检测逻辑的正确性 |
| GUI组件导入 | 验证所有GUI模块可正常导入 |
| 端到端数据流 | 完整测试从配置→数据生成→BEV投影的数据流 |

### 8.3 模拟数据生成器

项目包含一个模拟数据生成器，用于无ROS环境测试：

```python
from tests.mock_data import (
    MockDataGenerator,
    generate_mock_objects,
    generate_mock_output
)

# 生成模拟检测对象
objects = generate_mock_objects(10)

# 生成完整的模拟输出
output = generate_mock_output(num_objects=10, mode='balanced')

# 使用自定义种子
generator = MockDataGenerator(seed=42)
output = generator.generate_output(5, 'accuracy')
```

### 8.4 集成测试输出示例

```
╔==========================================================╗
║            BEV感知融合模块 - 集成测试                  ║
╚==========================================================╝

集成测试 1: 配置管理器数据流
✓ 配置创建成功
✓ 配置设置成功
✓ 配置验证成功
✓ 配置保存/重载成功
✓ 配置管理器数据流测试通过

...

集成测试总结
✓ 配置管理器数据流: 通过
✓ 数据处理器与模拟数据: 通过
✓ 变更检测逻辑: 通过
✓ GUI组件导入: 通过
✓ 端到端数据流: 通过

总计: 5 个测试
通过: 5
失败: 0
跳过: 0

✓ 所有集成测试通过！
```

