# BEV多传感器融合感知模块

基于BEV（Bird's Eye View）空间的多传感器融合感知模块，支持相机+LiDAR+毫米波雷达三模态融合，与Autoware Universe和CARLA仿真环境集成。

## 功能特性

- **三模态传感器融合**：相机 + 64线LiDAR + 3个毫米波雷达
- **三种性能模式**：精度优先、平衡模式、速度优先，支持动态切换
- **双输出格式**：Autoware标准格式 + 自定义BEV格式
- **灵活部署**：单机Docker、宿主机CARLA、局域网远程CARLA
- **双GUI方案**：PyQt独立应用 + RViz2插件
- **深色/浅色主题**：GUI支持主题切换

## 项目结构

```
autoware-carla-perception-sim/
├── src/
│   ├── bev_perception_fusion/       # 核心融合包
│   │   ├── msg/                      # 自定义消息定义
│   │   ├── nodes/                    # ROS 2节点
│   │   ├── config/                   # 配置文件
│   │   └── launch/                   # Launch文件
│   │
│   ├── carla_sensor_extension/       # CARLA传感器扩展
│   │   ├── config/                   # 传感器标定配置
│   │   └── src/                      # C++节点
│   │
│   └── bev_perception_gui/          # GUI包
│       ├── bev_perception_core/      # 共享核心库
│       ├── bev_perception_qt/        # PyQt应用
│       ├── bev_perception_rviz/      # RViz2插件
│       ├── scripts/                  # 启动脚本
│       └── launch/                   # Launch文件
│
├── scripts/                           # 辅助脚本
│   ├── start_carla_remote.sh         # 远程CARLA启动
│   ├── start_carla_host.sh           # 宿主机CARLA启动
│   └── test_core_modules.py          # 核心模块测试
│
├── docs/                              # 文档
│   ├── BUILD.md                       # 编译指南
│   ├── TESTING.md                     # 测试指南
│   └── 2026-04-04-bev-perception-fusion-design.md
│
└── requirements.txt                   # Python依赖
```

## 快速开始

### 1. 安装依赖

```bash
# Python依赖
pip3 install -r requirements.txt

# ROS 2依赖（Ubuntu/Debian）
sudo apt install ros-humble-rclpy ros-humble-std-msgs \
  ros-humble-sensor-msgs ros-humble-geometry-msgs \
  ros-humble-ament-cmake-python
```

### 2. 编译项目

```bash
# 方式1: 在Autoware工作空间中编译（推荐）
cd ~/autoware/src
ln -sf ~/autoware-carla-perception-sim/src/bev_perception_fusion .
ln -sf ~/autoware-carla-perception-sim/src/carla_sensor_extension .
ln -sf ~/autoware-carla-perception-sim/src/bev_perception_gui .
cd ~/autoware
colcon build --packages-select bev_perception_fusion carla_sensor_extension bev_perception_gui
source install/setup.bash

# 方式2: 创建独立工作空间
mkdir -p ~/bev_ws/src
cd ~/bev_ws/src
ln -sf ~/autoware-carla-perception-sim/src/* .
cd ~/bev_ws
colcon build --symlink-install
source install/setup.bash
```

详细编译说明请参考 [docs/BUILD.md](docs/BUILD.md)。

### 3. 运行测试

```bash
# 快速测试核心模块
cd ~/autoware-carla-perception-sim
./scripts/test_core_modules.py
```

### 4. 启动PyQt GUI

```bash
# 方式1: 直接运行
ros2 run bev_perception_gui run_gui.py

# 方式2: 使用launch文件
ros2 launch bev_perception_gui gui.launch.py
```

### 5. 启动性能模式管理

```bash
# 启动性能模式管理器
ros2 run bev_perception_fusion performance_mode_manager.py

# 切换模式
ros2 param set /performance_mode_manager mode accuracy
ros2 param set /performance_mode_manager mode balanced
ros2 param set /performance_mode_manager mode speed
```

## 测试指南

详细测试说明请参考 [docs/TESTING.md](docs/TESTING.md)。

## 设计文档

完整设计方案请参考 [docs/2026-04-04-bev-perception-fusion-design.md](docs/2026-04-04-bev-perception-fusion-design.md)。

## Git提交记录

- `db1d137` - feat(gui): 添加PyQt独立应用前端
- `ec19e4b` - feat(gui): 添加GUI共享核心库
- `ca2930c` - feat: 添加CARLA传感器扩展包（雷达支持）
- `1cde6a6` - feat: 初始化BEV多传感器融合感知模块核心包

## 许可证

Apache-2.0
