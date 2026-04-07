# BEV多传感器融合感知模块 - 模块概述

## 基础介绍

BEV（Bird's Eye View，鸟瞰图）多传感器融合感知模块是一个用于自动驾驶环境感知的核心组件。该模块将相机、LiDAR（激光雷达）和毫米波雷达三种传感器的数据在BEV空间中进行融合，实现对周围环境的全面感知。

### 核心概念

**BEV空间**：将3D世界投影到2D鸟瞰图平面，X轴表示向前，Y轴表示向左，原点位于自车位置。这种表示方式特别适合自动驾驶感知任务，因为：
- 直观显示物体的位置和相对关系
- 便于进行多目标跟踪和轨迹预测
- 符合人类驾驶员的观察习惯

**多传感器融合**：
- **相机**：提供丰富的纹理和颜色信息，适合分类识别
- **LiDAR**：提供精确的3D几何信息，测距准确
- **毫米波雷达**：在恶劣天气（雨、雾）下仍能工作，测速准确

## 模块作用

### 1. 环境感知
- 检测周围车辆、行人、非机动车等交通参与者
- 识别交通标志、信号灯
- 感知可行驶区域

### 2. 多模态数据融合
- 将相机、LiDAR、雷达数据在BEV空间中统一表示
- 利用各传感器的优势，互补不足
- 提高检测的鲁棒性和准确性

### 3. 性能优化
- 提供三种性能模式，适应不同硬件条件
- 支持动态切换，平衡精度和速度
- 优化资源使用，适应车载计算平台

### 4. 可视化与调试
- 提供BEV视角可视化界面
- 支持深色/浅色主题切换
- 集成到Autoware RViz2工具链

## 模块属性

### 硬件要求

| 属性 | 最低配置 | 推荐配置 |
|-----|---------|---------|
| CPU | 4核 | 8核+ |
| GPU | NVIDIA GTX 1060 | NVIDIA RTX 3060+ |
| 内存 | 16GB | 32GB+ |
| 磁盘 | 50GB | 100GB+ |

### 软件依赖

| 组件 | 版本要求 |
|-----|---------|
| ROS 2 | Humble (Ubuntu 22.04) |
| Python | 3.10+ |
| PyQt5 | 5.15+ |
| NumPy | 1.21+ |
| CARLA (可选) | 0.9.16+ |
| Autoware Universe (可选) | latest |

### 传感器配置

默认支持的传感器套件：

| 传感器 | 数量 | 规格 | 用途 |
|-------|------|------|------|
| 相机 | 6个 | RGB, 1920x1080 | 360°视觉覆盖 |
| LiDAR | 1个 | 64线 | 3D点云感知 |
| 毫米波雷达 | 3个 | 前/左后/右后 | 测速与全天候 |
| GNSS | 1个 | RTK | 定位 |
| IMU | 1个 | 6轴 | 姿态测量 |

### 性能模式

#### 精度优先模式 (accuracy)
- **目标帧率**: 5-10 FPS
- **适用场景**: 离线分析、高精度地图构建
- **特点**: 使用完整模型，检测精度最高

#### 平衡模式 (balanced) - 默认
- **目标帧率**: 15-20 FPS
- **适用场景**: 大多数自动驾驶场景
- **特点**: 平衡精度和速度

#### 速度优先模式 (speed)
- **目标帧率**: 25-30 FPS
- **适用场景**: 实时性要求高的场景
- **特点**: 轻量模型，延迟最低

### 输出格式

#### Autoware标准格式
- 话题: `/perception/object_recognition/detection/objects`
- 类型: `autoware_perception_msgs/DetectedObjects`
- 兼容Autoware完整感知栈

#### 自定义BEV格式
- 话题: `/perception/bev_objects`
- 类型: `bev_perception_fusion/BevPerceptionOutput`
- 包含BEV坐标、尺寸、朝向等信息

## 使用方法

### 方式一：独立运行（无ROS）

#### 快速入门演示
```bash
cd /path/to/autoware-carla-perception-sim
python3 examples/demo_quickstart.py
```

#### 模拟数据可视化
```bash
# 基本使用
python3 examples/demo_mock_data.py

# 指定参数
python3 examples/demo_mock_data.py \
    --num-objects 15 \
    --performance-mode balanced
```

#### 性能模式切换演示
```bash
python3 examples/demo_performance_modes.py
```

#### GUI主题切换演示
```bash
python3 examples/demo_gui_themes.py
```

### 方式二：ROS 2运行

#### 编译项目
```bash
# 在Autoware工作空间中
cd ~/autoware/src
ln -sf /path/to/autoware-carla-perception-sim/src/* .
cd ~/autoware
colcon build --packages-select \
    bev_perception_fusion \
    carla_sensor_extension \
    bev_perception_gui
source install/setup.bash
```

#### 启动性能模式管理器
```bash
# 终端1: 启动管理器
ros2 run bev_perception_fusion performance_mode_manager.py \
    --ros-args -p mode:=balanced

# 终端2: 切换模式
ros2 param set /performance_mode_manager mode accuracy
ros2 param set /performance_mode_manager mode balanced
ros2 param set /performance_mode_manager mode speed
```

#### 启动输出转换器
```bash
ros2 run bev_perception_fusion output_converter_node.py
```

#### 启动PyQt GUI
```bash
ros2 run bev_perception_gui run_gui.py
```

#### 使用Launch文件
```bash
# 启动模拟数据发布
ros2 launch bev_perception_fusion demo_mock_with_gui.launch.py

# 指定参数
ros2 launch bev_perception_fusion demo_mock_with_gui.launch.py \
    mode:=speed \
    rate:=10.0
```

### 方式三：Docker容器运行

#### 启动容器
```bash
cd /path/to/autoware-carla-perception-sim

# 方式一：使用项目启动脚本（含Autoware）
./scripts/start-autoware-with-bev.sh

# 方式二：使用项目独立开发容器
./start-container.sh

# 方式三：使用docker-compose
docker-compose up -d
docker-compose exec bev-perception-dev bash
```

#### 容器内运行示例
```bash
# 独立容器中
cd /workspace
python3 examples/demo_mock_data.py

# Autoware容器中部署BEV模块
/autoware-carla-perception-sim/scripts/deploy-in-container.sh
```

### 方式四：CARLA + Autoware联合仿真

详细步骤请参考 [CARLA_AUTOWARE_INTEGRATION.md](./CARLA_AUTOWARE_INTEGRATION.md)
部署指南请参考 [DEPLOYMENT_GUIDE.md](./DEPLOYMENT_GUIDE.md)

#### 快速启动流程
```bash
# 终端1: 启动CARLA（宿主机）
cd ~/Carla_0.9.16
bash ./CarlaUE4.sh \
    -prefernvidia \
    -quality-level=Low \
    -RenderOffScreen \
    -carla-rpc-host=127.0.0.1 \
    -carla-stream-host=127.0.0.1

# 终端2: 启动Autoware Docker（宿主机，使用项目脚本）
cd /home/ryan/autoware-carla-perception-sim
./scripts/start-autoware-with-bev.sh

# 终端2（容器内）: 部署BEV感知模块
/autoware-carla-perception-sim/scripts/deploy-in-container.sh

# 终端2（容器内）: 启动仿真
cd /workspace
source install/setup.bash
ros2 launch autoware_launch e2e_simulator.launch.xml \
    map_path:=autoware_map/Town01 \
    vehicle_model:=sample_vehicle \
    sensor_model:=carla_sensor_kit \
    simulator_type:=carla \
    use_e2e_planning:=true \
    host:=127.0.0.1 \
    port:=2000
```

## GUI使用说明

### BEV视图操作
- **鼠标滚轮**: 缩放视图
- **鼠标拖拽**: 平移视图
- **双击**: 重置视图到默认位置

### 性能模式切换
点击工具栏中的模式按钮：
- 🏆 精度优先
- ⚖️ 平衡模式
- ⚡ 速度优先

### 主题切换
菜单栏: `视图` → `主题` → `深色` / `浅色`

### 检测列表
- 显示所有检测到的物体
- 点击列表项高亮显示对应物体
- 显示物体ID、类型、距离、速度

## 配置说明

### 配置文件位置
- BEV视图配置: `src/bev_perception_gui/bev_perception_core/config/bev_view.yaml`
- GUI配置: `src/bev_perception_gui/bev_perception_core/config/gui.yaml`

### 主要配置项

```yaml
# BEV视图配置
bev_view:
  x_range: [-50.0, 50.0]      # 前后范围 (米)
  y_range: [-50.0, 50.0]      # 左右范围 (米)
  resolution: 0.1               # 网格分辨率 (米/像素)
  show_grid: true               # 显示网格
  show_axes: true               # 显示坐标轴

# GUI配置
gui:
  theme: dark                   # 默认主题: dark/light
  window_width: 1280            # 窗口宽度
  window_height: 720            # 窗口高度
  show_status_bar: true         # 显示状态栏
```

## 测试与验证

### 快速测试（无ROS）
```bash
cd /path/to/autoware-carla-perception-sim
python3 scripts/test_core_modules.py
```

### 集成测试
```bash
python3 tests/test_integration.py
```

### ROS 2测试
```bash
# 检查话题
ros2 topic list

# 检查话题频率
ros2 topic hz /perception/bev_objects

# 查看消息内容
ros2 topic echo /perception/bev_objects
```

## 常见问题

### Q: 如何选择性能模式？
A: 
- 硬件配置较低 → 速度优先
- 需要高精度 → 精度优先
- 一般场景 → 平衡模式（默认）

### Q: 支持哪些传感器？
A: 默认支持相机、64线LiDAR、3个毫米波雷达、GNSS、IMU。可通过配置扩展。

### Q: 可以只使用部分传感器吗？
A: 可以。模块支持任意传感器组合，数据缺失时会自动降级使用可用传感器。

### Q: 如何集成到现有Autoware项目？
A: 将三个ROS包链接到Autoware工作空间的src目录，编译后即可使用。

### Q: 中文显示为方块怎么办？
A: Docker环境中已配置字体挂载，或安装中文字体：`sudo apt install fonts-noto-cjk`

## 技术支持

- 项目主页: https://github.com/yourusername/autoware-carla-perception-sim
- 问题反馈: GitHub Issues
- 设计文档: [2026-04-04-bev-perception-fusion-design.md](./2026-04-04-bev-perception-fusion-design.md)

---

**更新日期**: 2026-04-06
