# 基于BEV空间的多传感器融合感知模块设计方案

## 1. 项目概述

本文档描述了如何在Autoware Universe与CARLA仿真环境中实现一个基于BEV（Bird's Eye View）空间的多传感器融合感知模块，该模块能够接收前视立体相机、32线固态激光雷达及毫米波雷达的原始数据，并实时输出面向自动驾驶下游任务的BEV空间目标检测、跟踪、速度估计结果。

## 2. 现有架构分析

### 2.1 Autoware Universe感知栈

Autoware Universe已经提供了完整的BEV感知解决方案：

- **`autoware_bevfusion`**：支持相机+LiDAR融合的BEV感知模块
  - 位置：`/home/ryan/autoware/src/universe/autoware_universe/perception/autoware_bevfusion/`
  - 功能：使用TensorRT加速的BEV融合检测
  - 支持：点云、图像输入，输出检测到的物体（类别、位置、尺寸、朝向、速度）

- **`autoware_radar_fusion_to_detected_object`**：雷达数据转换模块
  - 功能：将雷达原始数据（Cluster）转换为检测到的物体
  - 位置：`/home/ryan/autoware/src/universe/autoware_universe/perception/autoware_radar_fusion_to_detected_object/`

- **`autoware_multi_object_tracker`**：多目标跟踪模块
  - 功能：基于检测结果进行多目标跟踪
  - 输出：包含速度和朝向信息的跟踪物体

### 2.2 Autoware-CARLA接口

- **`autoware_carla_interface`**：Python实现的通信桥梁
  - 位置：`/home/ryan/autoware/src/universe/autoware_universe/simulator/autoware_carla_interface/`
  - 功能：在Autoware和CARLA之间传输传感器数据和控制指令

### 2.3 传感器套件配置

- **`carla_sensor_kit_description`**：传感器布局定义
  - 位置：`/home/ryan/autoware/src/launcher/autoware_launch/sensor_kit/carla_sensor_kit_launch/carla_sensor_kit_description/`
  - 配置文件：`sensor_kit_calibration.yaml`

- **`sensor_mapping.yaml`**：传感器参数映射
  - 位置：`/home/ryan/autoware/src/universe/autoware_universe/simulator/autoware_carla_interface/config/`
  - 功能：将Autoware传感器名称映射到CARLA传感器类型和参数

## 3. 毫米波雷达支持

### 3.1 需求分析

目前carla_sensor_kit支持以下传感器：
- 6个RGB摄像头（360度覆盖）
- 1个64线LiDAR
- GNSS + IMU

缺少：**毫米波雷达**！需要添加支持以实现完整的多传感器融合。

### 3.2 传感器选型

选择CARLA支持的毫米波雷达：
- **传感器类型**：`sensor.other.radar`
- **参数**：
  - 探测范围：100m
  - 水平FOV：90度
  - 垂直FOV：25度
  - 角分辨率：1度
  - 频率：10Hz
  - 点云分辨率：10000点/秒

### 3.3 配置添加

#### 3.3.1 修改sensor_kit_calibration.yaml

在`/home/ryan/autoware/src/launcher/autoware_launch/sensor_kit/carla_sensor_kit_launch/carla_sensor_kit_description/config/sensor_kit_calibration.yaml`中添加：

```yaml
  # Radar sensors (2 front radar for better coverage)
  RADAR_FRONT/camera_link:
    x: 2.200
    y: 0.000
    z: 1.200
    roll: 0.000
    pitch: 0.000
    yaw: 0.000

  RADAR_FRONT_LEFT/camera_link:
    x: 2.000
    y: -0.400
    z: 1.200
    roll: 0.000
    pitch: 0.000
    yaw: -0.349 # -20 deg

  RADAR_FRONT_RIGHT/camera_link:
    x: 2.000
    y: 0.400
    z: 1.200
    roll: 0.000
    pitch: 0.000
    yaw: 0.349 # +20 deg
```

#### 3.3.2 修改sensor_mapping.yaml

在`/home/ryan/autoware/src/universe/autoware_universe/simulator/autoware_carla_interface/config/sensor_mapping.yaml`中添加：

```yaml
  # Radar sensors
  RADAR_FRONT/camera_link:
    carla_type: sensor.other.radar
    id: RADAR_FRONT
    ros_config:
      frame_id: RADAR_FRONT
      topic: /sensing/radar/front/raw
      frequency_hz: 10
      qos_profile: reliable
    parameters:
      range: 100.0
      horizontal_fov: 90.0
      vertical_fov: 25.0
      points_per_second: 10000
      rotation_frequency: 10.0
      radar_frequency: 77.0
      noise_stddev: 0.0

  RADAR_FRONT_LEFT/camera_link:
    carla_type: sensor.other.radar
    id: RADAR_FRONT_LEFT
    ros_config:
      frame_id: RADAR_FRONT_LEFT
      topic: /sensing/radar/front_left/raw
      frequency_hz: 10
      qos_profile: reliable
    parameters:
      range: 80.0
      horizontal_fov: 70.0
      vertical_fov: 25.0
      points_per_second: 8000
      rotation_frequency: 10.0
      radar_frequency: 77.0
      noise_stddev: 0.0

  RADAR_FRONT_RIGHT/camera_link:
    carla_type: sensor.other.radar
    id: RADAR_FRONT_RIGHT
    ros_config:
      frame_id: RADAR_FRONT_RIGHT
      topic: /sensing/radar/front_right/raw
      frequency_hz: 10
      qos_profile: reliable
    parameters:
      range: 80.0
      horizontal_fov: 70.0
      vertical_fov: 25.0
      points_per_second: 8000
      rotation_frequency: 10.0
      radar_frequency: 77.0
      noise_stddev: 0.0
```

同时在`enabled_sensors`部分添加：

```yaml
  # Radar sensors
  - RADAR_FRONT/camera_link
  - RADAR_FRONT_LEFT/camera_link
  - RADAR_FRONT_RIGHT/camera_link
```

## 4. autoware_carla_interface修改

### 4.1 雷达数据处理

需要修改`/home/ryan/autoware/src/universe/autoware_universe/simulator/autoware_carla_interface/src/autoware_carla_interface/modules/ros_publisher_manager.py`以支持雷达数据的发布。

雷达数据结构（CARLA → ROS）：
- CARLA雷达数据：包含检测到的物体列表（距离、速度、方位角等）
- ROS消息类型：`sensor_msgs/PointCloud2` 或 `autoware_perception_msgs/msg/RadarTrackedObject`

### 4.2 修改要点

在`ros_publisher_manager.py`中需要：

1. 导入雷达相关的ROS消息类型
2. 添加雷达传感器订阅回调函数
3. 实现雷达数据转换（CARLA → ROS）
4. 配置雷达数据发布器

## 5. 雷达数据集成到感知栈

### 5.1 使用autoware_radar_fusion_to_detected_object

该模块位于`/home/ryan/autoware/src/universe/autoware_universe/perception/autoware_radar_fusion_to_detected_object/`，需要配置：

1. 输入雷达原始数据：`/sensing/radar/*/raw`
2. 输出检测到的物体：`/perception/object_recognition/detection/radar_objects`

### 5.2 配置修改

修改配置文件`/home/ryan/autoware/src/universe/autoware_universe/perception/autoware_radar_fusion_to_detected_object/config/radar_fusion.param.yaml`。

### 5.3 节点启动

在CARLA仿真启动中，需要确保该节点被启动。

## 6. BEV融合配置

### 6.1 autoware_bevfusion支持

`autoware_bevfusion`支持以下输入：
- LiDAR点云（`/sensing/lidar/top/pointcloud_before_sync`）
- 图像（`/sensing/camera/*/image_raw`）
- 雷达数据（通过融合输入）

### 6.2 配置修改

修改`/home/ryan/autoware/src/universe/autoware_universe/perception/autoware_bevfusion/config/bevfusion_camera_lidar.param.yaml`以添加雷达支持。

### 6.3 融合策略

- **早期融合**：在特征级别融合LiDAR和图像特征
- **雷达辅助**：雷达提供的距离和速度信息用于验证和增强检测结果
- **跟踪增强**：雷达的高帧率数据（10Hz）用于改善多目标跟踪的稳定性

## 7. 完整Pipeline配置

### 7.1 传感器同步

使用`message_filters`或Autoware的`sensor_data_synchronizer`进行传感器数据同步：

- 输入：LiDAR（11Hz）、相机（11Hz）、雷达（10Hz）
- 输出：同步后的传感器数据，用于BEV融合

### 7.2 感知节点启动顺序

```
1. carla_ros_bridge → publish sensor raw data
2. sensor_data_synchronizer → sync data
3. autoware_bevfusion → BEV detection
4. autoware_radar_fusion_to_detected_object → radar detection
5. autoware_simple_object_merger → merge detections
6. autoware_multi_object_tracker → tracking
7. autoware_map_based_prediction → trajectory prediction
```

### 7.3 输出接口

输出到规划模块的检测结果格式：
```
Topic: /perception/object_recognition/tracking/objects
Type: autoware_perception_msgs/msg/DetectedObjects
Fields:
  - id: object tracking ID
  - classification: type (car, pedestrian, bicycle)
  - shape: dimensions (length, width, height)
  - pose: 3D position and orientation
  - kinematics: velocity and acceleration
```

## 8. 测试方案

### 8.1 传感器数据接收测试

1. 启动CARLA和Autoware
2. 检查雷达数据是否正常发布：`ros2 topic echo /sensing/radar/front/raw`
3. 验证雷达检测：`ros2 topic echo /perception/object_recognition/detection/radar_objects`

### 8.2 检测和跟踪测试

1. 在CARLA中生成行人、车辆、自行车
2. 观察BEV融合检测：`ros2 topic echo /perception/object_recognition/detection/objects`
3. 验证多目标跟踪：`ros2 topic echo /perception/object_recognition/tracking/objects`

### 8.3 融合效果评估

1. 比较不同传感器组合的检测性能：
   - LiDAR only
   - Camera + LiDAR
   - Camera + LiDAR + Radar
2. 评估指标：
   - 检测率（DR）
   - 误报率（FPR）
   - 跟踪精度（MOTA）
   - 推理延迟

### 8.4 可视化

在RViz中可视化：
1. LiDAR点云（绿色）
2. 相机图像（左侧）
3. 雷达点云（蓝色）
4. BEV检测框（彩色）
5. 跟踪轨迹（黄色）

## 9. 优化和调优

### 9.1 传感器参数调优

- **雷达水平FOV**：增加到120度以改善横向覆盖
- **雷达垂直FOV**：增加到30度以覆盖更多高度范围
- **雷达频率**：提高到20Hz以改善跟踪性能
- **噪声模型**：添加雷达噪声模拟以提高真实性

### 9.2 融合算法优化

- **雷达置信度加权**：根据雷达检测距离调整权重
- **传感器延迟补偿**：考虑不同传感器的延迟差异
- **动态融合阈值**：根据场景复杂度调整融合决策阈值

### 9.3 性能优化

- **减少雷达点云密度**：每帧处理点云从10000减少到5000
- **降低雷达频率**：10Hz → 5Hz（如果跟踪稳定）
- **模型轻量化**：使用TensorRT进行模型加速

## 10. 总结

通过以上设计方案，我们将实现一个完整的基于BEV空间的多传感器融合感知模块，该模块支持：

1. **传感器数据获取**：从CARLA接收6个摄像头、1个LiDAR、3个雷达的数据
2. **传感器同步**：精确同步多源传感器数据
3. **BEV检测**：基于FusionNet的多模态BEV检测
4. **多目标跟踪**：使用雷达和LiDAR数据提高跟踪稳定性
5. **雷达融合**：在检测和跟踪阶段融合雷达信息
6. **性能优化**：使用TensorRT加速和传感器参数调优

该方案将为自动驾驶下游任务（预测、规划、控制）提供高质量的BEV空间目标感知结果。
