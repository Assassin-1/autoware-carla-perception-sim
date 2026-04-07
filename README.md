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
├── examples/                          # 示例与演示
│   ├── demo_quickstart.py            # 快速入门演示
│   ├── demo_mock_data.py             # 模拟数据可视化
│   ├── demo_gui_themes.py            # 主题切换演示
│   ├── demo_performance_modes.py     # 性能模式切换
│   ├── demo_ros_publisher.py         # ROS 2话题发布
│   ├── demo_ros_subscriber.py        # ROS 2话题订阅
│   ├── demo_full_pipeline.sh         # 完整流水线脚本
│   ├── launch/                        # ROS 2 Launch文件
│   └── docs/                          # 示例文档
│
├── docs/                              # 文档
│   ├── BUILD.md                       # 编译指南
│   ├── TESTING.md                     # 测试指南
│   ├── docker-start-guide.md          # Docker启动指南
│   └── 2026-04-04-bev-perception-fusion-design.md
│
├── docker-compose.yml                 # Docker Compose配置
├── start-container.sh                 # Docker容器启动脚本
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
ln -sf /path/to/autoware-carla-perception-sim/src/bev_perception_fusion .
ln -sf /path/to/autoware-carla-perception-sim/src/carla_sensor_extension .
ln -sf /path/to/autoware-carla-perception-sim/src/bev_perception_gui .
cd ~/autoware
colcon build --packages-select bev_perception_fusion carla_sensor_extension bev_perception_gui
source install/setup.bash

# 方式2: 创建独立工作空间
mkdir -p ~/bev_ws/src
cd ~/bev_ws/src
ln -sf /path/to/autoware-carla-perception-sim/src/* .
cd ~/bev_ws
colcon build --symlink-install
source install/setup.bash
```

**注意**: 请将 `/path/to/autoware-carla-perception-sim` 替换为实际的项目路径。

详细编译说明请参考 [docs/BUILD.md](docs/BUILD.md)。

### 3. 运行测试

```bash
# 快速测试核心模块
cd /path/to/autoware-carla-perception-sim
./scripts/test_core_modules.py
```

### 4. 启动PyQt GUI

```bash
# 方式1: 直接运行
ros2 run bev_perception_gui run_gui.py

# 方式2: 使用launch文件
ros2 launch bev_perception_gui gui.launch.py
```

### 5. 运行示例程序（无需ROS）

```bash
cd /path/to/autoware-carla-perception-sim

# 快速入门
python examples/demo_quickstart.py

# 模拟数据可视化
python examples/demo_mock_data.py --num-objects 15 --mode balanced

# 性能模式切换
python examples/demo_performance_modes.py --initial-mode speed

# GUI主题切换
python examples/demo_gui_themes.py
```

### 6. 启动性能模式管理

```bash
# 启动性能模式管理器
ros2 run bev_perception_fusion performance_mode_manager.py

# 切换模式
ros2 param set /performance_mode_manager mode accuracy
ros2 param set /performance_mode_manager mode balanced
ros2 param set /performance_mode_manager mode speed
```

### 7. Docker容器运行

```bash
cd /path/to/autoware-carla-perception-sim

# 方式一：使用启动脚本
./start-container.sh

# 方式二：使用docker-compose
docker-compose up -d
docker-compose exec bev-perception-dev bash

# 在容器内运行示例
cd /workspace
python3 examples/demo_mock_data.py
```

详细Docker使用说明请参考 [docs/docker-start-guide.md](docs/docker-start-guide.md)。

## 测试指南

详细测试说明请参考 [docs/TESTING.md](docs/TESTING.md)。

## 模块概述

感知模块的基础介绍、作用、属性与使用方法请参考 [docs/MODULE_OVERVIEW.md](docs/MODULE_OVERVIEW.md)。

## CARLA与Autoware联合仿真

详细的CARLA与Autoware联合环境感知仿真指南请参考 [docs/CARLA_AUTOWARE_INTEGRATION.md](docs/CARLA_AUTOWARE_INTEGRATION.md)。

## Docker测试报告

Docker环境测试结果请参考 [docs/DOCKER_TEST_REPORT.md](docs/DOCKER_TEST_REPORT.md)。

## 部署指南

BEV感知模块部署到Autoware的详细步骤请参考 [docs/DEPLOYMENT_GUIDE.md](docs/DEPLOYMENT_GUIDE.md)。

快速启动命令：
```bash
# 启动Autoware Docker容器（含BEV模块挂载）
./scripts/start-autoware-with-bev.sh

# 容器内部署和编译
/autoware-carla-perception-sim/scripts/deploy-in-container.sh
```

## 设计文档

完整设计方案请参考 [docs/2026-04-04-bev-perception-fusion-design.md](docs/2026-04-04-bev-perception-fusion-design.md)。

## Git提交记录

- `797ff6f` - docs(cheatsheet): 添加快速参考卡片
- `d1399f3` - docs(summary): 添加项目完成总结文档
- `1e82900` - docs(readme): 更新主README添加示例和Docker说明
- `185a8b3` - docs(docker): 添加Docker容器启动配置和文档
- `3058e6a` - style(examples): 将demo_quickstart.py文字颜色改为黑色
- `2d39b5f` - fix(examples): 修复示例程序的结构和语法问题
- `fca0674` - feat(examples): 添加完整示例与演示
- `0cfafcf` - feat(examples): 添加demo_quickstart.py快速入门演示
- `db1d137` - feat(gui): 添加PyQt独立应用前端
- `ec19e4b` - feat(gui): 添加GUI共享核心库
- `ca2930c` - feat: 添加CARLA传感器扩展包（雷达支持）
- `1cde6a6` - feat: 初始化BEV多传感器融合感知模块核心包

## 许可证

Apache-2.0
