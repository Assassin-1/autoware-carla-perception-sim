# BEV多传感器融合感知模块设计方案

**日期:** 2026-04-04
**版本:** v1.1 (新增GUI设计)

## 1. 项目概述

本项目设计并实现一个基于BEV（Bird's Eye View）空间的多传感器融合感知模块，能够接收CARLA仿真环境中各种传感器的原始数据，实时输出面向自动驾驶下游任务（预测/规划）的BEV空间目标检测结果。

### 1.1 核心需求

- **传感器支持:** 相机 + LiDAR + 毫米波雷达三模态融合
- **实现方式:** 基于Autoware Universe现有模块，最小化自定义开发
- **算法方案:** 使用Autoware默认的BEV融合实现
- **性能模式:** 支持精度优先、平衡、速度优先三种模式，可动态切换
- **输出格式:** 同时支持Autoware标准格式和自定义BEV格式
- **部署灵活:** 支持单机Docker、宿主机CARLA、局域网远程CARLA三种部署方式
- **图形界面:** 同时提供PyQt独立应用和RViz2插件两种GUI方案

---

## 2. 整体架构

### 2.1 Phase 1: Autoware原生分层融合（当前实现）

```
┌─────────────────────────────────────────────────────────────────┐
│                         CARLA 仿真环境                           │
│  ┌─────────┐  ┌─────────┐  ┌─────────┐  ┌─────────┐          │
│  │ 相机×6  │→ │ LiDAR   │→ │ 雷达×3  │→ │ GNSS+IMU│          │
│  └────┬────┘  └────┬────┘  └────┬────┘  └────┬────┘          │
└───────┼────────────┼────────────┼────────────┼─────────────────┘
        │            │            │            │
        ▼            ▼            ▼            ▼
┌─────────────────────────────────────────────────────────────────┐
│                  autoware_carla_interface                        │
│              (ROS 2 ↔ CARLA 数据桥接)                            │
└─────────────────────────────────────────────────────────────────┘
        │            │            │
        ▼            ▼            ▼
  /sensing/camera  /sensing/lidar  /sensing/radar
   /*/image_raw     /top/pointcloud  /*/raw
        │            │            │
        └────────────┼────────────┘
                     ▼
        ┌─────────────────────────┐
        │  传感器数据同步模块       │
        └────────────┬────────────┘
                     │
         ┌───────────┴───────────┐
         ▼                       ▼
┌──────────────────┐    ┌──────────────────────────┐
│ autoware_bevfusion│    │autoware_radar_fusion_to_ │
│ (相机+LiDAR融合)  │    │ detected_object (雷达处理)│
└────────┬─────────┘    └────────────┬─────────────┘
         │                             │
         ▼                             ▼
  /perception/object_recognition  /perception/object_recognition
  /detection/objects               /detection/radar_objects
         │                             │
         └──────────────┬──────────────┘
                        ▼
              ┌─────────────────┐
              │ 目标合并模块      │◄─── 性能模式配置
              │ (可配置策略)      │    (精度/平衡/速度)
              └────────┬────────┘
                       ▼
              ┌──────────────────┐
              │ 多目标跟踪模块    │
              └────────┬─────────┘
                       ▼
        ┌───────────────────────────────┐
        │  输出格式转换 (双格式支持)     │
        └───────┬───────────────────┬───┘
                ▼                   ▼
    Autoware标准格式         自定义BEV格式
    DetectedObjects          BevPerceptionOutput
```

### 2.2 Phase 2: 混合双路融合（后续演进）

在Phase 1稳定运行后，可演进为：
- 新增雷达BEV特征编码模块
- 在BEV特征空间融合三模态
- 保持向后兼容，通过配置切换

---

## 3. 目录结构与核心组件

### 3.1 项目目录结构

```
autoware-carla-perception-sim/
├── docs/
│   └── superpowers/specs/
│       └── 2026-04-04-bev-perception-fusion-design.md
├── src/
│   ├── bev_perception_fusion/              # 主模块
│   │   ├── config/
│   │   │   ├── performance_mode/           # 性能模式配置
│   │   │   │   ├── accuracy_mode.yaml
│   │   │   │   ├── balanced_mode.yaml
│   │   │   │   └── speed_mode.yaml
│   │   │   ├── carla_deployment.yaml       # CARLA部署配置
│   │   │   └── sensor_config.yaml
│   │   ├── launch/
│   │   │   ├── bev_fusion_pipeline.launch.py
│   │   │   └── radar_sensors.launch.py
│   │   ├── nodes/
│   │   │   ├── output_converter/           # 双格式输出转换
│   │   │   │   ├── output_converter_node.py
│   │   │   │   └── output_converter_node.hpp
│   │   │   └── performance_mode_manager/   # 性能模式管理
│   │   │       └── performance_mode_manager.py
│   │   ├── msg/
│   │   │   ├── BevObject.msg
│   │   │   └── BevPerceptionOutput.msg
│   │   └── CMakeLists.txt
│   │
│   ├── carla_sensor_extension/             # CARLA传感器扩展
│   │   ├── config/
│   │   │   ├── sensor_kit_calibration.yaml # 雷达标定
│   │   │   └── sensor_mapping.yaml         # 传感器映射
│   │   └── src/
│   │       └── radar_publisher.cpp
│   │
│   └── bev_perception_gui/                 # 【新增】GUI主包
│       ├── bev_perception_core/            # 共享核心库
│       │   ├── ros2_interface.py           # ROS 2接口
│       │   ├── data_processor.py           # 数据处理
│       │   ├── config_manager.py           # 配置管理
│       │   └── __init__.py
│       │
│       ├── bev_perception_qt/              # PyQt前端
│       │   ├── main_window.py              # 主窗口
│       │   ├── widgets/
│       │   │   ├── bev_view_widget.py      # BEV视图
│       │   │   ├── sensor_panel.py         # 传感器面板
│       │   │   ├── config_panel.py         # 配置面板
│       │   │   └── detection_list.py       # 检测列表
│       │   ├── dialogs/
│       │   │   └── bag_playback_dialog.py # Bag回放对话框
│       │   └── resources/
│       │       └── styles.qss              # Qt样式表
│       │
│       ├── bev_perception_rviz/            # RViz2插件
│       │   ├── include/
│       │   │   └── bev_perception_rviz/
│       │   │       ├── bev_panel.hpp
│       │   │       └── detection_table.hpp
│       │   ├── src/
│       │   │   ├── bev_panel.cpp
│       │   │   ├── detection_table.cpp
│       │   │   └── plugin.cpp
│       │   └── CMakeLists.txt
│       │
│       ├── launch/
│       │   └── gui.launch.py               # GUI启动文件
│       │
│       ├── msg/
│       │   └── GuiCommand.msg              # GUI控制消息
│       │
│       ├── config/
│       │   ├── gui_config.yaml             # GUI配置
│       │   └── themes/
│       │       ├── dark_theme.yaml
│       │       └── light_theme.yaml
│       │
│       ├── scripts/
│       │   ├── run_gui.py                  # PyQt启动脚本
│       │   └── install_rviz_plugin.sh      # RViz插件安装脚本
│       │
│       └── CMakeLists.txt
│
├── scripts/
│   ├── start_carla_remote.sh               # 远程CARLA启动
│   ├── start_carla_host.sh                 # 宿主机CARLA启动
│   ├── setup_carla_sensors.sh              # 传感器配置脚本
│   └── visualize_bev.py                     # BEV可视化工具
└── README.md
```

### 3.2 核心组件说明

| 组件 | 功能 | 技术选型 |
|------|------|----------|
| autoware_bevfusion | 相机+LiDAR BEV检测 | Autoware原生 + TensorRT |
| autoware_radar_fusion_to_detected_object | 雷达数据处理 | Autoware原生 |
| autoware_simple_object_merger | 检测结果融合 | Autoware原生 |
| autoware_multi_object_tracker | 多目标跟踪 | Autoware原生 |
| output_converter_node | 双格式输出转换 | 自定义(Python/C++) |
| performance_mode_manager | 性能模式切换 | 自定义(Python) |
| bev_perception_core | GUI共享核心库 | Python |
| bev_perception_qt | PyQt独立应用 | Python + PyQt5/6 |
| bev_perception_rviz | RViz2插件 | C++/Python |

---

## 4. 数据流程与接口定义

### 4.1 输入数据（来自CARLA）

| 数据类型 | Topic | 频率 | 格式 |
|---------|-------|------|------|
| 相机图像 | `/sensing/camera/{front,rear,left,right,...}/image_raw` | 11Hz | `sensor_msgs/Image` |
| LiDAR点云 | `/sensing/lidar/top/pointcloud_before_sync` | 11Hz | `sensor_msgs/PointCloud2` |
| 雷达数据 | `/sensing/radar/{front,front_left,front_right}/raw` | 10Hz | `sensor_msgs/PointCloud2` |

### 4.2 中间数据

| 数据 | Topic | 来源 |
|------|-------|------|
| BEV检测结果 | `/perception/object_recognition/detection/objects` | autoware_bevfusion |
| 雷达检测结果 | `/perception/object_recognition/detection/radar_objects` | autoware_radar_fusion_to_detected_object |
| 融合检测结果 | `/perception/object_recognition/detection/fused_objects` | autoware_simple_object_merger |
| 跟踪结果 | `/perception/object_recognition/tracking/objects` | autoware_multi_object_tracker |

### 4.3 输出数据（双格式）

**格式1：Autoware标准格式**
```
Topic: /perception/object_recognition/output/autoware_objects
Type: autoware_perception_msgs/msg/DetectedObjects
```

**格式2：自定义BEV格式**
```
Topic: /perception/object_recognition/output/bev_objects
Type: bev_perception_fusion/msg/BevPerceptionOutput
```

### 4.4 自定义BEV消息定义

`bev_perception_fusion/msg/BevObject.msg`:
```
int32 id
string classification_label  # car, pedestrian, bicycle, etc.
float32 confidence

# BEV空间位置 (x:前, y:左, 单位:米)
float32 x
float32 y
float32 z

# 尺寸 (单位:米)
float32 length
float32 width
float32 height

# 朝向 (弧度, 相对于x轴正方向)
float32 yaw

# 速度 (BEV平面)
float32 velocity_x
float32 velocity_y
```

`bev_perception_fusion/msg/BevPerceptionOutput.msg`:
```
std_msgs/Header header
BevObject[] objects
string performance_mode  # accuracy, balanced, speed
```

### 4.5 性能模式切换接口

通过动态参数切换：
```bash
# 切换到精度模式
ros2 param set /perception/performance_mode_manager mode accuracy

# 切换到平衡模式
ros2 param set /perception/performance_mode_manager mode balanced

# 切换到速度模式
ros2 param set /perception/performance_mode_manager mode speed
```

---

## 5. 性能模式配置

### 5.1 精度模式 (accuracy_mode.yaml)

```yaml
object_merger:
  iou_threshold: 0.3
  use_lidar_confidence: true
  use_radar_confidence: true
  confidence_weight:
    lidar: 0.6
    camera: 0.3
    radar: 0.1

bevfusion:
  model: resnet50
  nms_threshold: 0.2
  use_flip: true
  use_tta: true

tracker:
  tracking_frequency: 10Hz
  max_missed: 5
  min_hits: 2
```

### 5.2 平衡模式 (balanced_mode.yaml)

```yaml
object_merger:
  iou_threshold: 0.5
  use_lidar_confidence: true
  use_radar_confidence: true
  confidence_weight:
    lidar: 0.5
    camera: 0.3
    radar: 0.2

bevfusion:
  model: resnet34
  nms_threshold: 0.3
  use_flip: false
  use_tta: false

tracker:
  tracking_frequency: 10Hz
  max_missed: 3
  min_hits: 3
```

### 5.3 速度模式 (speed_mode.yaml)

```yaml
object_merger:
  iou_threshold: 0.6
  use_lidar_confidence: true
  use_radar_confidence: false
  confidence_weight:
    lidar: 0.7
    camera: 0.3
    radar: 0.0

bevfusion:
  model: resnet18
  nms_threshold: 0.4
  use_flip: false
  use_tta: false
  skip_low_confidence: true

tracker:
  tracking_frequency: 5Hz
  max_missed: 2
  min_hits: 5
  use_simple_matching: true
```

---

## 6. 技术栈与开发环境

### 6.1 技术栈详情

| 层级 | 技术/库 | 版本 | 说明 |
|------|---------|------|------|
| **操作系统** | Ubuntu | 22.04 | ROS 2 Humble 推荐 |
| **ROS 2** | Humble Hawksbill | - | Autoware Universe 基础 |
| **Autoware** | Autoware Universe | main | 完整感知栈 |
| **CARLA** | CARLA Simulator | 0.9.16 | 仿真环境 |
| **深度学习** | PyTorch | 2.0+ | 模型推理 |
| **加速库** | TensorRT | 8.6+ | BEVFusion 模型加速 |
| **CUDA** | CUDA Toolkit | 11.8+ | GPU 加速 |
| **消息** | ROS 2 IDL | - | 自定义消息定义 |
| **可视化** | RViz2 | - | 在线可视化 |
|  | Matplotlib | - | 离线分析 |
| **GUI - Qt** | PyQt5/6 | 5.15+ | PyQt独立应用 |
| **GUI - RViz** | rviz_common | - | RViz2插件 |

---

## 7. 部署方案

### 7.1 三种部署方式

| 部署模式 | CARLA位置 | Autoware位置 | 适用场景 |
|---------|----------|-------------|---------|
| local_docker | Docker容器 | Docker容器 | 单机开发 |
| host | 宿主机 | Docker容器 | 单机高性能 |
| remote | 局域网机器A | 本机Docker | 性能分离 |

### 7.2 推荐方案：局域网远程部署

```
┌─────────────────────────────────────────────────────────────────┐
│  机器 A: CARLA 仿真机 (局域网 IP: 192.168.1.100)               │
│  (高性能 GPU 机器，运行 CARLA 0.9.16)                            │
│                                                                   │
│  ┌─────────────────────────────────────────────────────────┐   │
│  │  CARLA 0.9.16                                             │   │
│  │  - RPC 端口: 2000                                         │   │
│  │  - 流式端口: 2001, 2002                                   │   │
│  │  - 监听地址: 0.0.0.0 (允许局域网连接)                     │   │
│  └───────────────────────────┬─────────────────────────────┘   │
└───────────────────────────────┼─────────────────────────────────┘
                                │
                                │ 局域网 (192.168.1.x)
                                │
┌───────────────────────────────┼─────────────────────────────────┐
│  机器 B: Autoware 开发机 (本机 IP: 192.168.1.200)             │
│                                                                   │
│  ┌─────────────────────────────────────────────────────────┐   │
│  │  Docker Container: autoware-universe                     │   │
│  │  (网络模式: host)                                         │   │
│  │                                                           │   │
│  │  ┌──────────────────────────────────────────────────┐  │   │
│  │  │ autoware_carla_interface                           │  │   │
│  │  │ - 连接: 192.168.1.100:2000                        │  │   │
│  │  │ - ROS 2 话题发布                                    │  │   │
│  │  └──────────────────────────────────────────────────┘  │   │
│  └─────────────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────────────┘
```

### 7.3 机器 A (CARLA 仿真机) 配置

#### 启动脚本 `scripts/start_carla_remote.sh`

```bash
#!/bin/bash
# 机器 A: 远程 CARLA 仿真机启动脚本

CARLA_PATH=/opt/carla-0.9.16

if [ ! -d "$CARLA_PATH" ]; then
    echo "错误: CARLA 0.9.16 未安装在 $CARLA_PATH"
    exit 1
fi

cd $CARLA_PATH

LOCAL_IP=$(hostname -I | awk '{print $1}')

echo "=========================================="
echo "CARLA 远程仿真模式"
echo "本机局域网 IP: $LOCAL_IP"
echo "监听端口: 2000 (RPC), 2001-2002 (流式)"
echo "=========================================="

./CarlaUE4.sh \
  -carla-rpc-port=2000 \
  -carla-streaming-port=2001 \
  -quality-level=Epic
```

#### 防火墙配置

```bash
sudo ufw allow 2000/tcp
sudo ufw allow 2001/tcp
sudo ufw allow 2002/tcp
```

### 7.4 机器 B (Autoware 开发机) 配置

#### Docker Compose 配置

```yaml
version: '3.8'
services:
  autoware:
    image: autoware-universe:humble-cuda
    container_name: autoware_dev
    network_mode: host
    ipc: host
    privileged: true
    environment:
      - DISPLAY=$DISPLAY
      - NVIDIA_DRIVER_CAPABILITIES=all
      - ROS_DOMAIN_ID=42
      - CARLA_HOST=192.168.1.100
      - CARLA_PORT=2000
      - QT_X11_NO_MITSHM=1
    volumes:
      - /tmp/.X11-unix:/tmp/.X11-unix:rw
      - /home/ryan/autoware:/home/ryan/autoware
      - /home/ryan/autoware-carla-perception-sim:/home/ryan/autoware-carla-perception-sim
      - /dev:/dev
    working_dir: /home/ryan/autoware
    command: tail -f /dev/null
    deploy:
      resources:
        reservations:
          devices:
            - driver: nvidia
              count: all
              capabilities: [gpu]
```

#### 部署配置文件

```yaml
deployment:
  mode: remote  # local_docker, host, remote

  remote:
    host: 192.168.1.100
    port: 2000
    timeout: 10.0

  host:
    host: localhost
    port: 2000
    timeout: 5.0

  local_docker:
    host: carla
    port: 2000
    timeout: 5.0
```

---

## 8. GUI架构设计

### 8.1 GUI整体架构

```
┌─────────────────────────────────────────────────────────────────┐
│                         用户界面层                                │
├─────────────────────────────────────────────────────────────────┤
│  ┌──────────────────────┐      ┌──────────────────────────┐   │
│  │   RViz2 插件         │      │    PyQt 独立应用         │   │
│  │  (C++/Python)        │      │    (Python + PyQt5/6)   │   │
│  │  - BEV视图面板       │      │    - 主窗口              │   │
│  │  - 检测列表          │      │    - BEV可视化区域       │   │
│  │  - 参数调整          │      │    - 传感器数据面板      │   │
│  └───────────┬──────────┘      └───────────┬──────────────┘   │
└──────────────┼───────────────────────────────┼──────────────────┘
               │                               │
               └──────────────┬────────────────┘
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│                    共享核心库 (Python)                           │
├─────────────────────────────────────────────────────────────────┤
│  ┌─────────────────┐  ┌─────────────────┐  ┌───────────────┐ │
│  │ ROS 2 接口层    │  │ 数据处理层       │  │ 配置管理层     │ │
│  │ - 话题订阅      │  │ - BEV坐标转换    │  │ - 参数读写     │ │
│  │ - 服务调用      │  │ - 检测框聚合     │  │ - 模式切换     │ │
│  │ - 参数服务器    │  │ - 轨迹绘制       │  │ - 配置持久化   │ │
│  └────────┬────────┘  └────────┬────────┘  └───────┬───────┘ │
└───────────┼──────────────────────┼──────────────────────┼─────────┘
            │                      │                      │
            └──────────────────────┴──────────────────────┘
                                   ▼
                    ┌─────────────────────────┐
                    │   ROS 2 (Autoware)      │
                    └─────────────────────────┘
```

### 8.2 共享核心库设计

#### ROS 2 接口层 (`ros2_interface.py`)

```python
class BevPerceptionRosInterface:
    """ROS 2通信接口，供PyQt和RViz2插件共享"""

    def __init__(self, node_name="bev_perception_gui"):
        self.node = rclpy.create_node(node_name)

        # 订阅的话题
        self.bev_objects_sub = self.node.create_subscription(
            BevPerceptionOutput,
            '/perception/object_recognition/output/bev_objects',
            self._on_bev_objects,
            10
        )
        self.autoware_objects_sub = self.node.create_subscription(
            DetectedObjects,
            '/perception/object_recognition/output/autoware_objects',
            self._on_autoware_objects,
            10
        )
        self.lidar_sub = self.node.create_subscription(
            PointCloud2,
            '/sensing/lidar/top/pointcloud_before_sync',
            self._on_lidar,
            10
        )
        self.camera_subs = {}  # 多个相机订阅

        # 发布的话题
        self.gui_command_pub = self.node.create_publisher(
            GuiCommand,
            '/perception/gui/command',
            10
        )

        # 服务客户端
        self.mode_change_client = self.node.create_client(
            SetMode,
            '/perception/performance_mode_manager/set_mode'
        )

        # 回调信号（用于Qt）
        self.bev_objects_signal = pyqtSignal(object)
        self.autoware_objects_signal = pyqtSignal(object)
        self.lidar_signal = pyqtSignal(object)
        self.camera_signal = pyqtSignal(str, object)

    def set_performance_mode(self, mode: str) -> bool:
        """切换性能模式"""
        pass

    def get_current_mode(self) -> str:
        """获取当前模式"""
        pass
```

#### 数据处理层 (`data_processor.py`)

```python
class BevDataProcessor:
    """BEV数据处理工具"""

    @staticmethod
    def project_to_bev(points: np.ndarray,
                      x_range: Tuple[float, float] = (-50, 50),
                      y_range: Tuple[float, float] = (-50, 50),
                      resolution: float = 0.1) -> np.ndarray:
        """将点云投影到BEV网格"""
        pass

    @staticmethod
    def detection_to_bbox(detection: BevObject) -> Tuple[float, float, float, float, float]:
        """将检测转换为BEV边界框 (x, y, length, width, yaw)"""
        pass

    @staticmethod
    def merge_overlapping_detections(detections: List[BevObject],
                                      iou_threshold: float = 0.5) -> List[BevObject]:
        """合并重叠检测"""
        pass
```

#### 配置管理层 (`config_manager.py`)

```python
class BevPerceptionConfig:
    """配置管理"""

    def __init__(self, config_path: str = None):
        self.config = self._load_default_config()
        if config_path:
            self._load_from_file(config_path)

    def _load_default_config(self) -> dict:
        return {
            'bev_view': {
                'x_range': [-50, 50],
                'y_range': [-50, 50],
                'resolution': 0.1,
                'show_grid': True,
                'show_ego_vehicle': True
            },
            'detection': {
                'show_labels': True,
                'show_confidence': True,
                'show_velocity': True,
                'color_by_class': True
            },
            'sensors': {
                'show_lidar': True,
                'show_radar': True,
                'show_cameras': ['front']
            },
            'theme': 'dark',
            'window': {
                'geometry': None,
                'splitter_sizes': None
            }
        }

    def save(self, config_path: str):
        """保存配置到文件"""
        pass
```

### 8.3 PyQt独立应用设计

#### 主窗口布局

```
┌─────────────────────────────────────────────────────────────────┐
│  BEV Perception GUI                          [_][□][X]          │
├─────────────────────────────────────────────────────────────────┤
│  [File] [View] [Config] [Tools] [Help]                         │
├─────────────────────────────────────────────────────────────────┤
│ ┌──────────────────┬──────────────────────────────────────────┐ │
│ │   侧边栏         │            主显示区域                      │ │
│ │                  │                                          │ │
│ │ ┌──────────────┐ │  ┌────────────────────────────────────┐ │ │
│ │ │ 性能模式     │ │  │                                    │ │ │
│ │ │ ● 精度       │ │  │        BEV 视图                    │ │ │
│ │ │ ○ 平衡       │ │  │  (鸟瞰图 + 检测框 + 轨迹)         │ │ │
│ │ │ ○ 速度       │ │  │                                    │ │ │
│ │ └──────────────┘ │  └────────────────────────────────────┘ │ │
│ │                  │                                          │ │
│ │ ┌──────────────┐ │  ┌────────────────────────────────────┐ │ │
│ │ │ 传感器状态   │ │  │                                    │ │ │
│ │ │ ✓ LiDAR      │ │  │        相机视图 (可选)             │ │ │
│ │ │ ✓ 雷达×3     │ │  │        (多标签切换相机)            │ │ │
│ │ │ ✓ 相机×6     │ │  │                                    │ │ │
│ │ └──────────────┘ │  └────────────────────────────────────┘ │ │
│ │                  │                                          │ │
│ │ ┌──────────────┐ │  ┌────────────────────────────────────┐ │ │
│ │ │ 检测列表     │ │  │                                    │ │ │
│ │ │ ID  类型    │ │  │        检测详情面板                 │ │ │
│ │ │ 1   Car     │ │  │  选中对象的详细信息                 │ │ │
│ │ │ 2   Ped     │ │  │  - 位置、尺寸、朝向                 │ │ │
│ │ │ 3   Bike    │ │  │  - 速度、置信度                     │ │ │
│ │ │ ...          │ │  │  - 跟踪轨迹                        │ │ │
│ │ └──────────────┘ │  └────────────────────────────────────┘ │ │
│ └──────────────────┴──────────────────────────────────────────┘ │
├─────────────────────────────────────────────────────────────────┤
│  状态栏: 模式: 精度 | FPS: 15.2 | 检测数: 8 | 已连接        │
└─────────────────────────────────────────────────────────────────┘
```

#### BEV视图组件 (`bev_view_widget.py`)

```python
class BevViewWidget(QWidget):
    """BEV视图显示组件"""

    def __init__(self, config: BevPerceptionConfig, parent=None):
        super().__init__(parent)
        self.config = config
        self.detections = []
        self.lidar_points = None
        self.radar_points = None
        self.setMinimumSize(400, 400)

    def paintEvent(self, event):
        """绘制BEV视图"""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        # 1. 绘制背景和网格
        self._draw_background(painter)
        self._draw_grid(painter)

        # 2. 绘制自车
        self._draw_ego_vehicle(painter)

        # 3. 绘制LiDAR点云
        if self.lidar_points is not None and self.config['sensors']['show_lidar']:
            self._draw_lidar_points(painter)

        # 4. 绘制雷达点
        if self.radar_points is not None and self.config['sensors']['show_radar']:
            self._draw_radar_points(painter)

        # 5. 绘制检测框
        self._draw_detections(painter)

    def update_detections(self, detections: List[BevObject]):
        self.detections = detections
        self.update()

    def wheelEvent(self, event):
        """缩放视图"""
        pass

    def mousePressEvent(self, event):
        """点击选择检测对象"""
        pass
```

### 8.4 RViz2插件设计

#### 主面板 (`bev_panel.hpp`)

```cpp
#ifndef BEV_PERCEPTION_RVIZ_BEV_PANEL_HPP
#define BEV_PERCEPTION_RVIZ_BEV_PANEL_HPP

#include <rviz_common/panel.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/editable_combo_box_property.hpp>
#include <QPushButton>
#include <QTableWidget>
#include <QLabel>

namespace bev_perception_rviz
{

class BevPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit BevPanel(QWidget * parent = nullptr);
  virtual ~BevPanel();

  virtual void onInitialize() override;
  virtual void load(const rviz_common::Config & config) override;
  virtual void save(rviz_common::Config config) const override;

protected Q_SLOTS:
  void onModeChanged(const QString & mode);
  void onTopicChanged();
  void onRefreshClicked();

private:
  void createUI();
  void connectROS();
  void updateDetectionTable();

  // ROS 2 节点
  rclcpp::Node::SharedPtr node_;

  // 订阅者
  rclcpp::Subscription<bev_perception_fusion::msg::BevPerceptionOutput>::SharedPtr bev_sub_;

  // 发布者
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;

  // UI 组件
  rviz_common::properties::EditableComboBoxProperty * mode_property_;
  rviz_common::properties::StringProperty * bev_topic_property_;
  QPushButton * refresh_button_;
  QTableWidget * detection_table_;
  QLabel * status_label_;

  // 存储的检测数据
  std::vector<bev_perception_fusion::msg::BevObject> current_detections_;
};

}  // namespace bev_perception_rviz

#endif  // BEV_PERCEPTION_RVIZ_BEV_PANEL_HPP
```

### 8.5 GUI多模式部署支持

#### 部署模式1：与Autoware同容器

```bash
# 进入容器
docker exec -it autoware_dev bash

# 运行PyQt GUI
ros2 run bev_perception_gui run_gui.py

# 或使用launch文件
ros2 launch bev_perception_gui gui.launch.py
```

#### 部署模式2：在宿主机运行

```bash
# 宿主机安装依赖
pip install PyQt5 numpy rclpy

# 设置ROS_DOMAIN_ID与容器一致
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0

# 运行GUI
cd /home/ryan/autoware-carla-perception-sim
python3 src/bev_perception_gui/bev_perception_qt/scripts/run_gui.py
```

#### 部署模式3：局域网任意机器

```bash
# 远程机器配置
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

# 运行GUI
python3 run_gui.py
```

---

## 9. 编译与调试方案

### 9.1 工作空间设置

```bash
# 进入 Docker 容器
docker exec -it autoware_dev bash

# 链接本项目到 Autoware 工作空间
cd /home/ryan/autoware/src
ln -s /home/ryan/autoware-carla-perception-sim/src/bev_perception_fusion .
ln -s /home/ryan/autoware-carla-perception-sim/src/carla_sensor_extension .
ln -s /home/ryan/autoware-carla-perception-sim/src/bev_perception_gui .
```

### 9.2 编译命令

```bash
# 完整编译
cd /home/ryan/autoware
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --packages-select bev_perception_fusion carla_sensor_extension bev_perception_gui \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash

# 增量编译
colcon build --symlink-install \
  --packages-select bev_perception_gui \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug
```

### 9.3 调试方法

#### ROS 2 日志调试

```bash
export RCUTILS_LOGGING_SEVERITY_THRESHOLD=DEBUG
ros2 launch bev_perception_fusion bev_fusion_pipeline.launch.py \
  --ros-args --log-level debug
```

#### GDB 调试 C++ 节点

```bash
colcon build --symlink-install \
  --packages-select bev_perception_fusion \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug

gdb --args ros2 run bev_perception_fusion output_converter_node
```

#### ROS 2 Bag 记录与回放

```bash
# 记录
ros2 bag record -o perception_data \
  /sensing/camera/front/image_raw \
  /sensing/lidar/top/pointcloud_before_sync \
  /sensing/radar/front/raw \
  /perception/object_recognition/output/bev_objects

# 回放
ros2 bag play perception_data --clock
```

---

## 10. 测试与验证方案

### 10.1 测试层级

| 层级 | 测试内容 |
|------|---------|
| 单元测试 | output_converter格式转换、performance_mode_manager参数加载、GUI核心库 |
| 集成测试 | 传感器数据接收、完整pipeline端到端测试、GUI数据绑定 |
| 场景测试 | 直道跟车、交叉路口、行人横穿、雨天/夜晚、多车拥堵 |

### 10.2 评估指标

| 指标 | 说明 | 目标 |
|------|------|------|
| mAP | 检测精度 | >70% (精度模式) |
| MOTA | 跟踪精度 | >60% |
| 延迟 | 端到端延迟 | <100ms (速度模式) |
| 帧率 | 处理帧率 | >10Hz (平衡模式) |
| GUI响应 | 界面刷新延迟 | <50ms |

### 10.3 完整启动流程

```bash
# ========== 机器 A (CARLA仿真机) ==========
cd /home/ryan/autoware-carla-perception-sim/scripts
./start_carla_remote.sh

# ========== 机器 B (Autoware开发机) ==========
# 1. 启动Docker容器
cd /home/ryan/autoware
docker-compose up -d

# 2. 启动Autoware感知pipeline
docker exec -it autoware_dev bash
ros2 launch bev_perception_fusion bev_fusion_pipeline.launch.py

# ========== 机器 C (GUI机器，可与B同一台) ==========
# 选项A: 运行PyQt独立应用
ros2 launch bev_perception_gui gui.launch.py

# 选项B: 运行RViz2并加载插件
rviz2 -d config/bev_perception.rviz
```

---

## 11. 总结

本设计方案实现了：

1. **三模态传感器融合**：相机 + LiDAR + 毫米波雷达
2. **灵活的部署方式**：支持本地Docker、宿主机、局域网远程三种部署
3. **可配置的性能模式**：精度优先、平衡、速度优先三种模式可动态切换
4. **双输出格式**：同时支持Autoware标准格式和自定义BEV格式
5. **基于Autoware现有模块**：最小化自定义开发，充分复用成熟组件
6. **双GUI方案**：PyQt独立应用 + RViz2插件，用户可自由选择
7. **共享核心库**：GUI前后端分离，避免重复开发
8. **多模式GUI部署**：支持容器内、宿主机、局域网任意机器运行GUI

该方案将为自动驾驶下游任务（预测、规划、控制）提供高质量的BEV空间目标感知结果，并配备完善的图形界面用于实时监控、参数配置和离线分析。
