# PointPainting感知模块

基于PointPainting算法的相机-LiDAR融合感知模块，与Autoware Universe和CARLA仿真环境集成。

## 算法说明

PointPainting是一种相机-LiDAR融合方法：
1. 将图像分割结果"绘制"到点云上
2. 为每个点添加语义类别信息
3. 使用增强后的点云进行3D目标检测

## 传感器配置

| 传感器 | 数量 | 规格 |
|-------|------|------|
| RGB相机 | 6个 | 1920x1080 |
| LiDAR | 1个 | 64线 |
| 毫米波雷达 | 3个 | 前/左前/右前 |
| GNSS | 1个 | RTK |
| IMU | 1个 | 6轴 |

## 项目结构

```
autoware-carla-perception-sim/
├── src/
│   ├── pointpainting_fusion/       # PointPainting融合包
│   │   ├── msg/                      # 自定义消息定义
│   │   ├── nodes/                    # ROS 2节点
│   │   ├── config/                   # 配置文件
│   │   └── launch/                   # Launch文件
│   │
│   └── carla_sensor_extension/       # CARLA传感器扩展
│       ├── config/                   # 传感器标定配置
│       └── src/                      # C++雷达发布节点
│
├── scripts/                           # 辅助脚本
│   ├── deploy-in-container.sh         # 容器内部署
│   ├── deploy-all.sh                  # 一键部署所有数据
│   ├── deploy-lidar-centerpoint.sh    # 部署LiDAR模型
│   └── start-autoware-simple.sh      # 简化启动脚本
│
├── tests/                             # 测试文件
├── docker-compose.yml                 # Docker配置
├── start-container.sh                 # 容器启动脚本
└── requirements.txt                   # Python依赖
```

## 快速开始

### 1. 部署数据文件

```bash
cd /home/ryan/autoware-carla-perception-sim
./scripts/deploy-all.sh
```

### 2. 启动CARLA

```bash
cd ~/Carla_0.9.16
./CarlaUE4.sh -world-port=2000 -prefernvidia -quality-level=Low -RenderOffScreen
```

### 3. 启动Autoware容器

```bash
cd /home/ryan/autoware-project001
./start-autoware.sh
```

### 4. 容器内创建符号链接

```bash
# 在容器内执行
ln -sf /autoware_data /root/autoware_data
source /opt/autoware/setup.bash
git config --global --add safe.directory /workspace
```

### 5. 链接并编译PointPainting模块

```bash
# 在容器内执行
cd /workspace/src
rm -f pointpainting_fusion carla_sensor_extension
ln -sf /autoware-carla-perception-sim/src/pointpainting_fusion .
ln -sf /autoware-carla-perception-sim/src/carla_sensor_extension .

cd /workspace
colcon build --packages-select pointpainting_fusion carla_sensor_extension \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 6. 启动Autoware E2E仿真

```bash
# 在容器内执行
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/fastdds.xml
ros2 launch autoware_launch e2e_simulator.launch.xml \
  map_path:=/autoware_map/Town01 \
  vehicle_model:=sample_vehicle \
  sensor_model:=carla_sensor_kit \
  simulator_type:=carla \
  use_e2e_planning:=true
```

### 7. 启动PointPainting感知Pipeline

```bash
# 在新容器终端中执行
source /opt/autoware/setup.bash
source /workspace/install/setup.bash
ros2 launch pointpainting_fusion pointpainting_pipeline.launch.py
```

## 性能模式

| 模式 | 说明 |
|------|------|
| accuracy | 精度优先，使用ResNet101 |
| balanced | 平衡模式，使用ResNet50（默认） |
| speed | 速度优先，使用MobileNetV2 |

## 输出话题

- `/perception/object_recognition/detection/objects` - Autoware标准DetectedObjects格式
- `/perception/pointpainting/objects` - 自定义BEV格式

## 常见问题

### RViz 2D Pose/Goal Pose 设置后车辆不移动

**症状**：设置初始位姿和目标点后，车辆不移动，提示 `velocity control (steering not converged)`。

**原因**：PID纵向控制器设置了 `enable_keep_stopped_until_steer_convergence: true`，在转向角度收敛到目标值（默认0.1 rad）之前不会发送速度指令。仿真中转向延迟（0.24s）和时间常数（0.27s）较大，导致收敛缓慢或震荡无法收敛。

**修复**：修改 `~/autoware/src/` 下的三个配置文件：

| 文件路径 | 参数 | 原值 | 修改为 |
|---------|------|------|--------|
| `universe/autoware_universe/control/autoware_trajectory_follower_node/param/longitudinal/pid.param.yaml` | `enable_keep_stopped_until_steer_convergence` | `true` | `false` |
| `universe/autoware_universe/control/autoware_trajectory_follower_node/param/lateral/mpc.param.yaml` | `converged_steer_rad` | `0.1` | `0.3` |
| `core/autoware_core/description/autoware_sample_vehicle_description/config/simulator_model.param.yaml` | `steer_time_delay` / `steer_time_constant` | `0.24` / `0.27` | `0.05` / `0.1` |

修改后重新编译或重启容器生效。

## 许可证

Apache-2.0
