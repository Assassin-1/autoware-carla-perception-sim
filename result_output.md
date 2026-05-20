# 感知数据存储格式与导出方案

## 1. 数据存储格式

| 数据类型 | ROS话题类型 | 文件格式 | 说明 |
|---------|-----------|---------|------|
| **原始LiDAR点云** | `sensor_msgs/PointCloud2` | `.pcd` (Point Cloud Data) | 二进制或ASCII，存储xyz坐标、反射强度、时间戳 |
| **感知处理后检测框** | `autoware_perception_msgs/DetectedObjects` | 无独立文件格式 | ROS消息，包含3D框位置/尺寸/朝向/类别 |
| **相机图像（原始）** | `sensor_msgs/Image` | `.png` / `.jpg` | CV2读取的原始像素数据 |
| **PointPainting处理后点云** | `pointpainting_fusion/PointPaintingOutput` | 自定义ROS消息 | 包含语义增强后的检测目标列表 |
| **所有话题统一存档** | — | `.db3` (sqlite3) 或 `.mcap` | rosbag2录制格式 |

## 2. 导出方案

### 方案一：录制rosbag2再导出（推荐）

```bash
# 第一步：容器内录制所有感知话题
ros2 bag record -o perception_data \
  /sensing/lidar/concatenated/pointcloud \
  /sensing/camera/CAM_FRONT/image_raw \
  /sensing/camera/CAM_FRONT_LEFT/image_raw \
  /perception/object_recognition/detection/objects \
  /perception/object_recognition/output/autoware_objects

# 第二步：导出点云为PCD
pip3 install rosbags open3d
```

```python
# extract_pcd.py — 从bag导出PCD
from rosbags.highlevel import AnyReader
from pathlib import Path
import open3d as o3d
import numpy as np

with AnyReader([Path('perception_data')]) as reader:
    for conn, ts, raw in reader.messages():
        if conn.topic == '/sensing/lidar/concatenated/pointcloud':
            msg = reader.deserialize(raw, conn.msgtype)
            # 转换PointCloud2 → numpy → open3d → PCD
            points = np.frombuffer(msg.data, dtype=np.float32).reshape(-1, msg.point_step//4)
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(points[:, :3])
            o3d.io.write_point_cloud(f"pcd/{ts}.pcd", pcd)
```

```bash
# 第三步：导出图像为PNG
ros2 run cras_bag_tools extract_images perception_data output/ /sensing/camera:png

# 或使用ros2_unbag（支持GUI）
pip3 install ros2_unbag
ros2 unbag perception_data --output-dir output --export /sensing/camera/camera0/image_raw:image/png
```

### 方案二：在线直接保存（无需rosbag）

```bash
# 容器内，订阅话题直接写文件

# 保存单帧点云
ros2 topic echo --once /sensing/lidar/concatenated/pointcloud > pointcloud_raw.txt

# 保存单帧图像
ros2 run image_view extract_images --ros-args -r image:=/sensing/camera/CAM_FRONT/image_raw
# 图像保存到 ~/.ros/frame*.jpg
```

### 方案三：使用rviz2导出

在RViz中，右键点击 PointCloud2 显示 → **Save as PCD** 即可导出当前帧点云。

## 3. 项目内置导出工具

无需rosbag，直接订阅话题导出同步帧：

```bash
# 容器内 — 6方向分文件夹导出
python3 /workspace/scripts/save_by_direction.py

# 容器内 — 单方向简版（仅FRONT）
python3 /workspace/scripts/save_synced_triple.py
```

详见项目根目录 `导出.txt`。

## 4. 推荐工具对比

| 工具 | 适用场景 | 安装 |
|------|---------|------|
| `ros2 bag record` | 录制全部数据再离线处理 | 内置 |
| `ros2_bag_exporter` | 批量导出PCD/图像 | `apt install ros-humble-ros2-bag-exporter` |
| `ros2_unbag` | 可视化选择导出（有GUI） | `pip3 install ros2_unbag` |
| `rosbags` Python库 | 自定义导出逻辑 | `pip3 install rosbags` |
| `rviz2` Save as PCD | 快速导出当前帧 | 内置 |

## 参考资料

- [ros2_bag_exporter](https://github.com/Geekgineer/ros2_bag_exporter)
- [ros2_unbag](https://github.com/ika-rwth-aachen/ros2_unbag)
- [ros2bag_to_pcd](https://github.com/enescingoz/ros2bag_to_pcd)
- [cras_bag_tools](https://index.ros.org/p/cras_bag_tools/)
