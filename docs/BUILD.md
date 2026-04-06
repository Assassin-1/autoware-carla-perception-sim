# 编译指南

本文档说明如何编译BEV多传感器融合感知模块。

## 前置条件

- ROS 2 Humble (或更高版本)
- Python 3.12+
- colcon构建工具
- Autoware Universe (可选，用于完整功能)

## 方式1: 在Autoware工作空间中编译（推荐）

### 1.1 链接包到Autoware工作空间

```bash
cd ~/autoware/src

# 创建符号链接
ln -sf /path/to/autoware-carla-perception-sim/src/bev_perception_fusion .
ln -sf /path/to/autoware-carla-perception-sim/src/carla_sensor_extension .
ln -sf /path/to/autoware-carla-perception-sim/src/bev_perception_gui .
```

### 1.2 安装依赖

```bash
cd ~/autoware

# 安装ROS依赖
rosdep install -y --from-paths src --ignore-src --rosdistro $ROS_DISTRO

# 安装Python依赖
pip3 install -r /path/to/autoware-carla-perception-sim/requirements.txt
```

### 1.3 编译

```bash
cd ~/autoware

# 只编译新增的包
colcon build --packages-select \
  bev_perception_fusion \
  carla_sensor_extension \
  bev_perception_gui

# 或者编译所有包
colcon build --symlink-install

# Source工作空间
source install/setup.bash
```

## 方式2: 创建独立工作空间

### 2.1 创建工作空间

```bash
# 创建工作空间
mkdir -p ~/bev_ws/src
cd ~/bev_ws/src

# 链接包
ln -sf /path/to/autoware-carla-perception-sim/src/* .
```

### 2.2 安装依赖

```bash
cd ~/bev_ws

# 安装ROS依赖
rosdep install -y --from-paths src --ignore-src --rosdistro humble

# 安装Python依赖
pip3 install -r /path/to/autoware-carla-perception-sim/requirements.txt
```

### 2.3 编译

```bash
cd ~/bev_ws

# 编译
colcon build --symlink-install

# Source工作空间
source install/setup.bash
```

## 验证编译

```bash
# 检查包是否可用
ros2 pkg list | grep bev_perception

# 检查消息定义
ros2 interface show bev_perception_fusion/msg/BevObject
ros2 interface show bev_perception_fusion/msg/BevPerceptionOutput
ros2 interface show bev_perception_gui/msg/GuiCommand
```

## 常见问题

### Q1: 找不到autoware_perception_msgs
**A**: 需要在Autoware工作空间中编译，或者单独安装该包：
```bash
sudo apt install ros-humble-autoware-perception-msgs
```

### Q2: 消息编译失败
**A**: 确保先编译消息包，再编译依赖包：
```bash
colcon build --packages-select bev_perception_fusion
source install/setup.bash
colcon build --packages-select bev_perception_gui
```

### Q3: Python导入错误
**A**: 确保source了工作空间：
```bash
source ~/autoware/install/setup.bash
# 或
source ~/bev_ws/install/setup.bash
```

## 编译选项

### 仅编译Python包（跳过C++）
```bash
colcon build --packages-select \
  bev_perception_fusion \
  bev_perception_gui
```

### 调试编译
```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Debug
```

### 并行编译
```bash
colcon build --parallel-workers 4
```
