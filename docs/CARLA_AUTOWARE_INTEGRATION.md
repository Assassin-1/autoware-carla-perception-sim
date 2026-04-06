# CARLA与Autoware联合自动驾驶环境感知仿真指南

本指南说明如何实现CARLA仿真器与Autoware Universe的联合环境感知仿真。

## 系统架构

### 组件概览

```
┌─────────────────┐         ┌─────────────────────┐         ┌─────────────────────┐
│   CARLA仿真器    │         │ autoware_carla_     │         │  Autoware Universe  │
│                 │◄───────►│ interface          │◄───────►│  感知栈          │
│  - 车辆/行人    │  ROS 2  │  - 传感器数据桥接  │  ROS 2  │  - BEV融合检测    │
│  - 传感器数据   │  话题   │  - 控制指令转发    │  话题   │  - 多目标跟踪    │
│  - 世界环境     │         │  - 时间同步       │         │  - 轨迹预测      │
└─────────────────┘         └─────────────────────┘         └─────────────────────┘
```

### 数据流向

```
CARLA传感器数据 → autoware_carla_interface → Autoware感知话题 → BEV融合 → 检测/跟踪结果
                                                    ↑
                                                 可选：使用本项目的bev_perception_fusion模块
```

---

## 前置要求

### 软件版本

| 组件 | 版本要求 |
|-----|---------|
| CARLA | 0.9.16+ |
| ROS 2 | Humble (Ubuntu 22.04) |
| Autoware Universe | latest |
| Python | 3.10+ |

### 硬件要求

- **CPU**: 8核+
- **GPU**: NVIDIA GPU (推荐RTX 3060+)
- **内存**: 32GB+
- **磁盘**: 100GB+ (CARLA + Autoware)

---

## 安装步骤

### 1. 安装CARLA

```bash
# 方式1: 使用预编译版本
cd ~
wget https://carla-releases.s3.eu-west-3.amazonaws.com/Linux/CARLA_0.9.16.tar.gz
tar -xzf CARLA_0.9.16.tar.gz
mv CARLA_0.9.16 carla
cd carla

# 方式2: 使用Docker
docker pull carlasim/carla:0.9.16
```

### 2. 安装Autoware Universe

```bash
# 参考Autoware官方文档安装
cd ~
git clone https://github.com/autowarefoundation/autoware.git
cd autoware
mkdir src
vcs import src < autoware.repos

# 安装依赖
./setup-dev-env.sh

# 编译
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 3. 部署本项目的感知模块

```bash
cd ~/autoware/src
ln -sf /path/to/autoware-carla-perception-sim/src/bev_perception_fusion .
ln -sf /path/to/autoware-carla-perception-sim/src/carla_sensor_extension .
ln -sf /path/to/autoware-carla-perception-sim/src/bev_perception_gui .

cd ~/autoware
colcon build --packages-select bev_perception_fusion carla_sensor_extension bev_perception_gui
source install/setup.bash
```

---

## 配置CARLA传感器

### 1. 配置传感器套件

Autoware的carla_sensor_kit默认支持：
- 6个RGB摄像头（360度覆盖）
- 1个64线LiDAR
- GNSS + IMU

### 2. 添加毫米波雷达支持（可选）

参考项目中的设计文档，修改以下文件：

1. `carla_sensor_kit_description/config/sensor_kit_calibration.yaml`
   - 添加3个毫米波雷达的外参标定

2. `autoware_carla_interface/config/sensor_mapping.yaml`
   - 添加雷达传感器映射配置

---

## 启动步骤

### 方式一：宿主机模式（CARLA和Autoware都在宿主机）

#### 终端1: 启动CARLA

```bash
cd ~/carla
./CarlaUE4.sh -carla-rpc-port=2000 -quality-level=Epic
```

#### 终端2: 启动Autoware-CARLA接口

```bash
cd ~/autoware
source install/setup.bash

# 启动传感器桥接
ros2 launch autoware_carla_interface autoware_carla_interface.launch.xml
```

#### 终端3: 启动Autoware感知栈

```bash
cd ~/autoware
source install/setup.bash

# 启动完整感知pipeline（或使用本项目的模块）
ros2 launch autoware_launch perception.launch.xml
```

#### 终端4: 启动可视化（可选）

```bash
cd ~/autoware
source install/setup.bash

# 方式1: RViz2
ros2 launch autoware_launch rviz.launch.xml

# 方式2: 本项目的PyQt GUI
ros2 run bev_perception_gui run_gui.py
```

### 方式二：混合模式（CARLA在宿主机，Autoware在Docker）

#### 终端1: 启动CARLA

```bash
cd ~/carla
./CarlaUE4.sh -carla-rpc-port=2000 -quality-level=Epic
```

#### 终端2: 启动Autoware Docker

```bash
cd ~/autoware
./docker/run.sh --net=host

# 在Docker内
source install/setup.bash
ros2 launch autoware_carla_interface autoware_carla_interface.launch.xml
```

---

## 使用本项目的BEV感知模块

### 1. 配置性能模式

```bash
# 启动性能模式管理器
ros2 run bev_perception_fusion performance_mode_manager.py --ros-args -p mode:=balanced

# 切换模式
ros2 param set /performance_mode_manager mode accuracy
ros2 param set /performance_mode_manager mode balanced
ros2 param set /performance_mode_manager mode speed
```

### 2. 启动输出转换器

```bash
ros2 run bev_perception_fusion output_converter_node.py
```

### 3. 使用Launch文件一键启动

```bash
cd ~/autoware
source install/setup.bash

# 启动完整的BEV感知pipeline
ros2 launch bev_perception_fusion bev_fusion_pipeline.launch.py mode:=balanced
```

---

## 传感器数据话题

### 输入话题（来自CARLA）

| 话题 | 类型 | 频率 |
|-----|------|------|
| `/sensing/camera/*/image_raw` | `sensor_msgs/Image` | 11Hz |
| `/sensing/lidar/top/pointcloud_before_sync` | `sensor_msgs/PointCloud2` | 11Hz |
| `/sensing/radar/*/raw` | `sensor_msgs/PointCloud2` | 10Hz |
| `/sensing/gnss/pose` | `geometry_msgs/PoseWithCovarianceStamped` | 10Hz |
| `/sensing/imu/imu_raw` | `sensor_msgs/Imu` | 100Hz |

### 输出话题（感知结果）

| 话题 | 类型 | 说明 |
|-----|------|------|
| `/perception/object_recognition/detection/objects` | `autoware_perception_msgs/DetectedObjects` | 检测结果 |
| `/perception/object_recognition/tracking/objects` | `autoware_perception_msgs/TrackedObjects` | 跟踪结果 |
| `/perception/object_recognition/prediction/objects` | `autoware_perception_msgs/PredictedObjects` | 预测结果 |

### 本项目自定义话题

| 话题 | 类型 | 说明 |
|-----|------|------|
| `/perception/bev_objects` | `bev_perception_fusion/BevPerceptionOutput` | BEV格式输出 |

---

## 可视化与调试

### RViz2可视化配置

在RViz2中添加以下显示：

1. **PointCloud2**: 显示LiDAR点云
   - Topic: `/sensing/lidar/top/pointcloud_before_sync`
   - Color: AxisColor

2. **Image**: 显示摄像头图像
   - Topic: `/sensing/camera/traffic_light/image_raw`

3. **DetectedObjects**: 显示检测结果
   - Topic: `/perception/object_recognition/detection/objects`
   - Color: ClassColor

4. **TF**: 显示坐标系变换

5. **Grid**: 显示地面网格

### 使用本项目的PyQt GUI

```bash
ros2 run bev_perception_gui run_gui.py
```

功能：
- BEV视角可视化
- 性能模式切换
- 深色/浅色主题
- 检测列表显示

---

## 性能调优

### CARLA性能优化

```bash
# 降低图形质量以提升性能
./CarlaUE4.sh -carla-rpc-port=2000 -quality-level=Low

# 减少车辆数量
./CarlaUE4.sh -carla-rpc-port=2000 -quality-level=Low -carla-world-port=2001
```

### Autoware感知性能优化

1. **使用TensorRT加速BEVFusion**
   ```bash
   # 确保CUDA和TensorRT已安装
   # 重新编译autoware_bevfusion
   colcon build --packages-select autoware_bevfusion --cmake-args -DCMAKE_BUILD_TYPE=Release
   ```

2. **调整检测频率**
   - 修改配置文件中的目标FPS
   - 平衡检测质量和延迟

3. **使用性能模式（本项目）**
   - `accuracy`: 最高精度，高延迟
   - `balanced`: 平衡模式（推荐）
   - `speed`: 最低延迟，精度稍低

---

## 测试与验证

### 功能测试

```bash
# 1. 检查话题是否正常发布
ros2 topic list

# 2. 查看传感器数据
ros2 topic echo /sensing/lidar/top/pointcloud_before_sync

# 3. 查看检测结果
ros2 topic echo /perception/object_recognition/detection/objects

# 4. 查看话题频率
ros2 topic hz /perception/object_recognition/detection/objects
```

### 场景测试

1. **基本检测测试**
   - 在CARLA中生成车辆、行人
   - 验证是否被正确检测

2. **多目标跟踪测试**
   - 生成多个移动目标
   - 验证跟踪ID的连续性

3. **极端情况测试**
   - 远距离目标（>80m）
   - 遮挡目标
   - 恶劣天气（雨、雾）

---

## 常见问题

### CARLA无法启动

```bash
# 检查显卡驱动
nvidia-smi

# 检查Vulkan
vulkaninfo

# 使用无头模式（无显示）
./CarlaUE4.sh -RenderOffScreen
```

### 传感器数据延迟

```bash
# 检查网络延迟
ping localhost

# 使用更大的QoS buffer
# 修改autoware_carla_interface的QoS配置
```

### 检测性能差

```bash
# 检查是否使用GPU
nvidia-smi

# 确保模型文件完整
ls ~/autoware/src/universe/autoware_universe/perception/autoware_bevfusion/data/

# 重新下载模型
```

---

## 参考资料

- [CARLA官方文档](https://carla.readthedocs.io/)
- [Autoware Universe文档](https://autowarefoundation.github.io/autoware-documentation/)
- [Autoware CARLA接口](https://github.com/tier4/autoware_carla_interface)
- 本项目设计文档: [2026-04-04-bev-perception-fusion-design.md](./2026-04-04-bev-perception-fusion-design.md)

---

**完成日期**: 2026-04-06
