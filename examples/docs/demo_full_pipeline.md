# 完整流水线演示文档

## 概述

`demo_full_pipeline.sh` 提供端到端的BEV感知流水线演示，包括模拟数据发布、感知融合、性能模式管理和GUI可视化。

## 前置要求

- ROS 2 Humble
- Python 3.12+
- PyQt5
- 项目已编译并source

```bash
cd ~/autoware
colcon build --packages-select bev_perception_fusion bev_perception_gui
source install/setup.bash
```

## 使用方法

### 基本使用（模拟数据）

```bash
cd examples
./demo_full_pipeline.sh --no-carla
```

### 带精度优先模式

```bash
./demo_full_pipeline.sh --no-carla --mode accuracy
```

### 仅启动后台节点（无GUI）

```bash
./demo_full_pipeline.sh --no-carla --gui none
```

### 查看帮助

```bash
./demo_full_pipeline.sh --help
```

## 启动的节点

| 节点 | 功能 | 话题 |
|-----|------|------|
| `mock_bev_publisher` | 模拟数据发布 | `/perception/bev_objects` |
| `performance_mode_manager` | 性能模式管理 | 参数 `~mode` |
| `output_converter` | 输出格式转换 | `/perception/output` |
| `bev_perception_gui` | PyQt GUI可视化 | 订阅 `/perception/bev_objects` |

## 运行时操作

### 查看话题列表

```bash
ros2 topic list
```

### 查看BEV数据

```bash
ros2 topic echo /perception/bev_objects
```

### 动态切换性能模式

```bash
# 切换到速度优先
ros2 param set /performance_mode_manager mode speed

# 切换到精度优先
ros2 param set /performance_mode_manager mode accuracy

# 切换回平衡模式
ros2 param set /performance_mode_manager mode balanced
```

### 查看节点日志

演示脚本会在临时目录创建日志文件，路径在启动时显示：

```bash
# 查看发布者日志
tail -f /tmp/bev-demo-XXXXXX/publisher.log

# 查看所有日志
tail -f /tmp/bev-demo-XXXXXX/*.log
```

## 使用ROS 2 Launch文件

### 模拟数据演示

```bash
cd examples
ros2 launch launch/demo_mock_with_gui.launch.py mode:=balanced
```

### 完整演示

```bash
ros2 launch launch/demo_complete.launch.py mode:=accuracy
```

## 与CARLA集成

注意：CARLA集成需要额外设置。

### 启动CARLA

```bash
# 在单独终端启动CARLA
cd ~/carla
./CarlaUE4.sh
```

### 启动传感器扩展

```bash
ros2 launch carla_sensor_extension carla_sensors.launch.py
```

### 启动BEV流水线

```bash
./demo_full_pipeline.sh --mode balanced
```

## 故障排除

### 问题：找不到ROS包

**解决方案：** 确保source了工作空间

```bash
source ~/autoware/install/setup.bash
```

### 问题：Python导入错误

**解决方案：** 确保在正确目录运行

```bash
cd examples
./demo_full_pipeline.sh
```

### 问题：GUI不显示

**解决方案：** 检查PyQt5安装

```bash
pip install PyQt5 --break-system-packages
```

### 问题：节点启动失败

**解决方案：** 查看日志文件

```bash
# 日志路径在启动时显示
tail -f /tmp/bev-demo-XXXXXX/*.log
```

## 示例流程

### 完整测试流程

```bash
# 终端1: 启动流水线
cd examples
./demo_full_pipeline.sh --no-carla --mode balanced

# 终端2: 查看话题
source ~/autoware/install/setup.bash
ros2 topic list
ros2 topic hz /perception/bev_objects

# 终端3: 切换模式
source ~/autoware/install/setup.bash
ros2 param set /performance_mode_manager mode speed
ros2 param set /performance_mode_manager mode accuracy

# 回到终端1: 按 Ctrl+C 停止
```

## 下一步

- 查看 [性能模式演示文档](demo_performance_modes.md)
- 运行独立演示脚本
- 阅读项目主README
