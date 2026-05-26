# 跳过 E2E 的完整仿真流程

> E2E 的 `carla_interface` 在同步模式下调用 `load_world()` 会导致 CARLA 段错误崩溃。
> Pipeline 独立运行完全绕过——`semantic_segmentation_node` 单个节点生成全部传感器。

## 现可导出（跳过E2E）

| 数据 | 数量 | 文件 | 传感器 |
|------|------|------|--------|
| 语义分割图 | 6路 | `seg_{ts}.png` | sem相机 (sensor.camera.semantic_segmentation) |
| 原始相机图 | 6路 | `cam_{ts}.png` | RGB相机 (sensor.camera.rgb) |
| LiDAR点云 | 1路 | `pcd_{ts}.pcd` | LiDAR (sensor.lidar.ray_cast, 64线) |
| 雷达点云 | 3路 | `radar_*.pcd` | radar (sensor.other.radar) |
| 目标距离LOG | 6方向 | `distances_{ts}.txt` | CARLA API查询 + 检测话题 |
| 检测叠加 | 6路 | `overlay_{ts}.png` | detection_overlay_node (需检测数据时) |

## 流程图

```
宿主机 CARLA（Town01默认地图）
        │
容器（ROS_LOCALHOST_ONLY, /workspace:rw）
        │
   start-pipeline.sh
        │
   semantic_segmentation_node（单节点生成全部传感器）
        │
   ┌────┼────┬─────┬─────┬──────┐
   │    │    │     │     │      │
  sem×6 RGB×6 LiDAR radar×3  TF+camera_info
   │
   ├── 无ego？→ 自动生成 tesla.model3 测试车
   ├── 所有传感器挂载到ego车辆
   └── 发布21个话题
        │
   spawn_traffic.py（NPC近距生成，可选）
        │
   save_by_direction.py
        │
   ┌────┴────┐
   │ 按Enter  │
   └────┬────┘
        │
   ~/synced_output/
   ├── radar/                          ← 毫米波雷达 (front/front_left/front_right)
   ├── 前视_FRONT/
   │   ├── cam_{ts}.png                ← 原始相机 (bgr8)
   │   ├── seg_{ts}.png                ← 语义分割图 (CityScapes)
   │   ├── pcd_{ts}.pcd                ← LiDAR点云
   │   ├── overlay_{ts}.png            ← 检测叠加（有检测时）
   │   └── distances_{ts}.txt          ← 目标距离日志
   └── ...（6方向各一份）
```

## 详细步骤

### 1. 宿主机：启动 CARLA

```bash
cd ~/Carla_0.9.16
./CarlaUE4.sh -world-port=2000 -prefernvidia -quality-level=Low -RenderOffScreen &
```

### 2. 宿主机：启动容器

```bash
docker run -it --rm --net=host --gpus all \
  -e ROS_LOCALHOST_ONLY=1 \
  -v ~/autoware:/workspace:rw \
  -v ~/autoware_map:/autoware_map:ro \
  -v ~/autoware_data:/autoware_data:rw \
  -v ~/autoware-carla-perception-sim:/autoware-carla-perception-sim:rw \
  autoware-carla:universe-devel-cuda /bin/bash
```

### 3. 容器内：环境配置 + 启动 Pipeline

```bash
source /opt/autoware/setup.bash
cd /workspace/src
ln -sf /autoware-carla-perception-sim/src/pointpainting_fusion .
bash /workspace/scripts/start-pipeline.sh
```

### 4. 验证所有传感器就绪

```bash
source /opt/ros/humble/setup.bash && source /opt/autoware/setup.bash

# 确认12相机 + 3雷达 + 1LiDAR
ros2 topic hz /perception/semantic_segmentation/FRONT/image  # sem
ros2 topic hz /sensing/camera/CAM_FRONT/image_raw            # cam
ros2 topic hz /sensing/lidar/top/pointcloud_before_sync       # lidar
ros2 topic hz /sensing/radar/front/raw                        # radar
```

### 5. 生成 NPC（可选）

```bash
docker exec -it $(docker ps -q) bash
source /opt/autoware/setup.bash
python3 /autoware-carla-perception-sim/scripts/spawn_traffic.py \
    --cars 10 --walkers 15 --clean --near-ego
```

### 6. 导出全部数据

```bash
docker exec -it $(docker ps -q) bash
source /opt/autoware/setup.bash
python3 /autoware-carla-perception-sim/scripts/save_by_direction.py
# 按 Enter → 保存当前帧（21个传感器数据）
# 按 q+Enter → 退出
```

### 7. 拷贝到宿主机

```bash
cp -r ~/synced_output /autoware-carla-perception-sim/
ls ~/autoware-carla-perception-sim/synced_output/前视_FRONT/
```

## 传感器清单

| 传感器 | 数量 | 位置/参数 | 话题 |
|--------|------|----------|------|
| sem相机 | 6 | 与RGB同位置同FOV | `/perception/semantic_segmentation/{DIR}/image` |
| RGB相机 | 6 | 与sem同位置同FOV | `/sensing/camera/CAM_{DIR}/image_raw` |
| LiDAR | 1 | 车顶(x=1.0,z=2.0), 64线, 100m | `/sensing/lidar/top/pointcloud_before_sync` |
| radar前 | 1 | 前(x=3.5), 30°HFOV, 100m | `/sensing/radar/front/raw` |
| radar左前 | 1 | 左前(x=2.5,y=-0.8, yaw=-20°) | `/sensing/radar/front_left/raw` |
| radar右前 | 1 | 右前(x=2.5,y=0.8, yaw=20°) | `/sensing/radar/front_right/raw` |

## 输出文件说明

| 文件 | 内容 | 缺失时行为 |
|------|------|-----------|
| `seg_{ts}.png` | 语义分割 CityScapes 彩色图 | 写入 `.txt` 说明缺失 |
| `cam_{ts}.png` | 原始相机 BGR 图像 | 跳过（不用 sem 冒充） |
| `pcd_{ts}.pcd` | LiDAR 64线点云 | 跳过 |
| `radar_*.pcd` | 毫米波雷达检测点 | 跳过 |
| `overlay_{ts}.png` | 检测框叠加（含距离） | 跳过 |
| `distances_{ts}.txt` | 目标距离（类别+距离+坐标） | 跳过 |

## 与 E2E 流程对比

| | E2E 流程 | Pipeline 独立流程 |
|---|---|---|
| CARLA 崩溃风险 | 高（load_world / param init） | 低（仅连接，不重载） |
| 数据来源 | carla_interface + bridge | semantic_segmentation_node 单节点 |
| ego 车辆 | carla_interface 生成 | Pipeline 自动生成 |
| 内存占用 | ~12GB | ~8GB |
| 传感器数量 | 由 carla_interface 配置 | 固定 16 个(12cam+3radar+1lidar) |
| 启动步骤 | E2E launch + Pipeline | Pipeline 一步 |
