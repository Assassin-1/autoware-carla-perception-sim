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
├── docs/                              # 文档
│   └── VERIFICATION.md                  # 验证方法与原理说明
│
├── scripts/                           # 辅助脚本
│   ├── verify-all.sh                    # 一键验证（时间对齐+检测器+评估+语义）
│   ├── verify-centerpoint.sh            # CenterPoint 5步检查
│   ├── deploy-in-container.sh         # 容器内部署
│   ├── deploy-all.sh                  # 一键部署所有数据
│   ├── deploy-lidar-centerpoint.sh    # 部署LiDAR模型
│   ├── start-autoware-simple.sh      # 简化启动脚本
│   ├── spawn_semantic_camera_ros.py  # 6路语义相机ROS发布版
│   ├── spawn_ego_and_cameras.py       # ego车辆+6路语义相机（纯存盘）
│   ├── spawn_traffic.py               # NPC交通参与者生成
│   ├── save_by_direction.py           # 6方向同步帧导出
│   ├── panorama_360.py                # 6路相机360度全景拼接
│   ├── pcd_to_png.py                  # PCD点云转PNG鸟瞰图
│   └── spawn_semantic_camera.py       # 单路语义相机（旧版）
│
├── docs/                              # 详细文档
│   └── VERIFICATION.md                  # 验证方法与原理说明
├── 组件介绍/                           # 各组件详细说明文档
├── 导出.txt                            # 数据导出方法
├── 环境部署.txt                        # Docker部署环境章节
├── 毕设介绍.txt                        # 毕业论文主体内容
├── tests/                             # 测试文件
├── docker-compose.yml                 # Docker配置
├── start-container.sh                 # 容器启动脚本
└── requirements.txt                   # Python依赖
```

## 快速开始

### 1. 部署数据文件

1）按照autoware官方文档部署docker环境（https://autowarefoundation.github.io/autoware-documentation/main/installation/autoware/docker-installation/）或者参考仓库“内国内部署详解.md”
2）在宿主机内下载并解压Carla 0.9.16
3)按照autoware官方文档部署Autoware Interface
4）先尝试启动，确保环境无误,之后进行部署本感知模块

### 2. 启动CARLA

```bash
cd ~/Carla_0.9.16
./CarlaUE4.sh -world-port=2000 -prefernvidia -quality-level=Low -RenderOffScreen
```

### 3. 启动 Autoware 容器

使用 `~/autoware-project001` 中的启动脚本：

```bash
cd ~/autoware-project001
./start-autoware.sh
```
或者
```bash
docker run -it --rm --net=host --gpus all \
  -e ROS_LOCALHOST_ONLY=1 \
  -v ~/autoware:/workspace:rw \
  -v ~/autoware_map:/autoware_map:ro \
  -v ~/autoware_data:/autoware_data:rw \
  -v ~/autoware-carla-perception-sim:/autoware-carla-perception-sim:rw \
  autoware-carla:universe-devel-cuda /bin/bash
```
容器启动后占用当前终端（前台运行）。以下步骤需在**另一个终端**中进入容器执行。

### 4. 容器内创建符号链接

```bash
# 在容器内执行
sudo ln -sf /autoware_data /root/autoware_data
source /opt/autoware/setup.bash
git config --global --add safe.directory /workspace
```

### 5. 链接并编译PointPainting模块

```bash
# 在容器内执行
cd /workspace/src
sudo rm -rf pointpainting_fusion carla_sensor_extension
ln -sf /autoware-carla-perception-sim/src/pointpainting_fusion .
ln -sf /autoware-carla-perception-sim/src/carla_sensor_extension .

cd /workspace
colcon build --packages-select pointpainting_fusion carla_sensor_extension \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 6. 启动Autoware E2E仿真

```bash
# （可选）安装 RViz 主题插件，改善可视化界面的配色和样式
ansible-galaxy collection install -f -r "ansible-galaxy-requirements.yaml" && ansible-playbook autoware.dev_env.install_rviz_theme

# 在容器内执行
cd /workspace && source /opt/autoware/setup.bash && source install/setup.bash
ros2 launch autoware_launch e2e_simulator.launch.xml \
  map_path:=/autoware_map/Town01 \
  vehicle_model:=sample_vehicle \
  sensor_model:=carla_sensor_kit \
  simulator_type:=carla
```

### 6.1 进入容器

E2E 启动后占用终端。以下操作（运行脚本、验证、评估等）需另开终端，进入同一容器执行：

```bash
# 仅一个容器运行时
docker exec -it $(docker ps -q) bash

# 多个容器运行时（取第一个）
docker exec -it $(docker ps -q | head -1) bash
```

> **说明**：`start-autoware.sh` 未指定 `--name`，容器名由 Docker 随机分配（如 `nervous_yonath`）。`$(docker ps -q)` 自动获取运行中容器的 ID，无需手动查找名称。

### 7. 启动PointPainting感知Pipeline（含语义分割相机）

有两种启动方案可选：

**方案A：稳定启动脚本（推荐）**——逐节点启动、话题就绪等待、崩溃自动重启：

```bash
# 在容器内执行（E2E仿真启动后）
cd /workspace && source /opt/autoware/setup.bash && source install/setup.bash

# 默认balanced模式
bash /workspace/scripts/start-pipeline.sh

# 或指定性能模式
bash /workspace/scripts/start-pipeline.sh speed
bash /workspace/scripts/start-pipeline.sh accuracy
```

4阶段启动：独立节点(2) → 语义相机 → 融合节点 → 验证+可视化，每阶段等待上游话题就绪后再启动下游。

**方案B：ros2 launch（单命令）**——若需指定CARLA地址等额外参数：

```bash
# 在新容器终端中执行（E2E仿真启动后，等待ego车辆生成）
source /opt/autoware/setup.bash && source install/setup.bash

# 一键启动全部6个节点
ros2 launch pointpainting_fusion pointpainting_pipeline.launch.py

# 多机部署时指定CARLA地址
ros2 launch pointpainting_fusion pointpainting_pipeline.launch.py carla_host:=192.168.0.2
```

注意：`ros2 launch` 下4个节点可能因初始化时序依赖循环崩溃，方案A更稳定。

启动后自动发布话题：
- `/perception/pointpainting/painted_pointcloud` — 语义增强点云（融合核心输出）
- `/perception/object_recognition/detection/painted_objects` — 置信度调整后的检测
- `/perception/semantic_segmentation/{FRONT,FRONT_LEFT,...}/image` — 6路语义分割图
- `/perception/detection_overlay/image` — 带3D检测框的图像

## 性能模式

| 模式 | 分割模型 | 置信度阈值 | 点云半径 | 体素尺寸 | 适用场景 |
|------|---------|-----------|---------|---------|---------|
| accuracy | ResNet101 | 0.3 | 0.05m | 0.05m | 离线标注、精度极限测试 |
| balanced | ResNet50 | 0.5 | 0.10m | 0.10m | 常规在线部署（默认） |
| speed | MobileNetV2 | 0.7 | 0.15m | 0.20m | 边缘计算、实时推理 |

### 切换方式

**启动时指定**（推荐）：

```bash
# 方案A：start-pipeline.sh
bash /workspace/scripts/start-pipeline.sh accuracy
bash /workspace/scripts/start-pipeline.sh speed
bash /workspace/scripts/start-pipeline.sh balanced

# 方案B：ros2 launch
ros2 launch pointpainting_fusion pointpainting_pipeline.launch.py mode:=accuracy
ros2 launch pointpainting_fusion pointpainting_pipeline.launch.py mode:=speed
ros2 launch pointpainting_fusion pointpainting_pipeline.launch.py mode:=balanced
```

**运行时动态切换**（无需重启）：

```bash
# 查看当前模式
ros2 param get /performance_mode_manager mode

# 切换
ros2 param set /performance_mode_manager mode accuracy
ros2 param set /performance_mode_manager mode speed
ros2 param set /performance_mode_manager mode balanced

# 验证切换结果
ros2 topic echo --once /perception/performance_mode/current
```

## 输出话题

| 话题 | 格式 | 说明 |
|------|------|------|
| `/perception/pointpainting/painted_pointcloud` | PointCloud2+semantic | 语义增强点云（融合核心输出） |
| `/perception/object_recognition/detection/painted_objects` | DetectedObjects | 语义一致性调整后的检测结果 |
| `/perception/object_recognition/output/pointpainting_objects` | PointPaintingOutput | PointPainting自定义格式 |
| `/perception/semantic_segmentation/image` | Image | 语义分割彩色图 |
| `/perception/detection_overlay/image` | Image | 带3D检测框的图像 |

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

### E2E仿真话题名与README不一致

CARLA-Autoware桥接使用实际传感器命名（如`CAM_FRONT`而非`camera0`），常见话题：

| 类别 | 话题 |
|------|------|
| 前视相机 | `/sensing/camera/CAM_FRONT/image_raw` |
| LiDAR点云 | `/sensing/lidar/concatenated/pointcloud` |
| 毫米波雷达 | `/sensing/radar/front/raw` |

### 连续仿真FPS降低（Ctrl+C后再次仿真卡顿）

**症状**：Ctrl+C结束E2E仿真后，不重启电脑直接启动下一次仿真，CARLA帧率显著降低。

**原因**：上一次仿真残留的actors（车辆、传感器、行人、控制器）及GPU显存碎片未完全清理。

**修复**：每次Ctrl+C结束仿真后，在宿主机终端执行以下命令清理CARLA再重启：

```bash
# 强制终止所有CARLA进程并释放端口
pkill -9 -f CarlaUE4
sleep 3

# 重新启动CARLA
cd ~/Carla_0.9.16
./CarlaUE4.sh -world-port=2000 -prefernvidia -quality-level=Low -RenderOffScreen &
```

`pkill -9` 直接终止进程树，残留actors随进程销毁自动清理，比Python脚本逐actor销毁更快更彻底。

### CARLA 残留 actors 导致 Pipeline 异常

**症状**：Pipeline 启动后语义相机无法生成、或检测到多余 ego 车辆、或检测框位置异常偏移。

**原因**：多次 E2E 仿真重启后，CARLA 中残留上一轮的 ego 车辆和传感器 actors。Pipeline 的语义分割节点查找 ego 车辆时可能挂载到错误的残留车辆上，导致相机位姿偏移或话题数据异常。

**修复**：

```bash
# 宿主机终端：彻底清理 CARLA 残留（含 GPU 显存碎片）
pkill -9 -f CarlaUE4
sleep 5
# 清理共享内存中的残留 GPU 上下文（可选，若 GPU 显存异常偏高）
# rm -rf /dev/shm/*

# 重新启动 CARLA
cd ~/Carla_0.9.16
./CarlaUE4.sh -world-port=2000 -prefernvidia -quality-level=Low -RenderOffScreen &

# 容器内：确认 CARLA 中无多余车辆后再启动 Pipeline
python3 -c "import carla; c=carla.Client('localhost',2000); c.set_timeout(5.0); \
  actors=[a for a in c.get_world().get_actors() if 'vehicle' in a.type_id]; \
  print(f'Vehicles: {len(actors)}')"
# 预期输出：Vehicles: 0（E2E 启动后会生成 1 辆 ego）
```

## 辅助功能

### 生成NPC（车辆+行人）

在CARLA场景中填充交通参与者以供感知测试：

```bash
# 在容器内执行
source /opt/autoware/setup.bash

# 生成20辆车 + 30个行人（先清空旧NPC）
python3 /workspace/scripts/spawn_traffic.py --cars 20 --walkers 30 --clean

# 更多NPC
python3 /workspace/scripts/spawn_traffic.py --cars 50 --walkers 100 --clean

# 按 Ctrl+C 清空所有NPC
```

车辆随机型号，自动开启自动驾驶；行人AI随机行走并定期更换目标。

### 6路语义分割相机

有两种脚本可选：

**A. ROS发布版**（推荐——发布6路ROS话题，供Pipeline和导出脚本使用）：

```bash
# 在容器内执行（E2E仿真运行中，需先确认ego车辆存在）
source /opt/autoware/setup.bash
python3 /workspace/scripts/spawn_semantic_camera_ros.py --fps 10
```

**B. 纯磁盘保存版**（不依赖ROS，不发布话题，仅保存PNG到 `~/semantic_output/`）：

```bash
python3 /workspace/scripts/spawn_ego_and_cameras.py --fps 10
```

#### 相机位置与原生RGB完全一致

语义分割相机与CARLA原生RGB相机使用相同的标定参数（`carla_sensor_kit_description/config/sensor_kit_calibration.yaml`），通过 `x_carla = x_base_link - wheelbase/2 (1.425m)` 转换到CARLA车辆中心坐标系：

| 方向 | carla x(m) | y(m) | z(m) | yaw | FOV | 对应原生相机 |
|------|-----------|------|------|-----|-----|-------------|
| FRONT | 0.800 | 0.000 | 1.600 | 0° | 70° | CAM_FRONT |
| FRONT_LEFT | 0.270 | -0.550 | 1.600 | -55° | 70° | CAM_FRONT_LEFT |
| FRONT_RIGHT | 0.270 | 0.550 | 1.600 | 55° | 70° | CAM_FRONT_RIGHT |
| BACK | -2.000 | 0.000 | 1.600 | 180° | 110° | CAM_BACK |
| BACK_LEFT | -0.320 | -0.550 | 1.600 | -110° | 70° | CAM_BACK_LEFT |
| BACK_RIGHT | -0.320 | 0.550 | 1.600 | 110° | 70° | CAM_BACK_RIGHT |

相机通过 `attach_to=ego_vehicle` 挂载到车辆，车辆移动时语义相机与原生相机同步位移。

#### 发布话题（仅ROS版）

| 方向 | 话题 |
|------|------|
| FRONT | `/perception/semantic_segmentation/FRONT/image` |
| FRONT_LEFT | `/perception/semantic_segmentation/FRONT_LEFT/image` |
| FRONT_RIGHT | `/perception/semantic_segmentation/FRONT_RIGHT/image` |
| BACK | `/perception/semantic_segmentation/BACK/image` |
| BACK_LEFT | `/perception/semantic_segmentation/BACK_LEFT/image` |
| BACK_RIGHT | `/perception/semantic_segmentation/BACK_RIGHT/image` |

不存盘参数：`--no-save`

#### 故障排查：语义相机未找到E2E车辆

如果脚本输出 `已生成测试车辆`（而非 `复用E2E ego车辆`），说明未找到E2E车辆，原因通常是：

1. **CARLA同步模式**：E2E的 `autoware_carla_interface` 将CARLA设为同步模式，导致外部Python客户端的 `get_actors()` 返回空。脚本已内置自动退出同步模式查找车辆后恢复的逻辑。

2. **E2E车辆不存在**：E2E仿真可能未生成ego车辆，需重启E2E仿真。

3. **端口不同**：确认脚本连接的 `--host` 和 `--port` 与E2E CARLA的配置一致（默认 `127.0.0.1:2000`）。

### 导出同步帧数据

一键导出6路相机图像 + 6路语义分割图 + LiDAR点云（同一帧）。

```bash
# 终端1：启动6路语义分割相机
python3 /workspace/scripts/spawn_semantic_camera_ros.py

# 终端2：运行导出脚本
python3 /workspace/scripts/save_by_direction.py
# 按 Enter 保存当前帧 → ~/synced_output/
# 按 q+Enter 退出
```

输出目录结构：
```
~/synced_output/
├── 前视_FRONT/       ← cam_*.png + seg_*.png + overlay_*.png + pcd_*.pcd
├── 左前_FRONT_LEFT/
├── 右前_FRONT_RIGHT/
├── 后视_BACK/
├── 左后_BACK_LEFT/
└── 右后_BACK_RIGHT/
```

保存到持久化目录以免退出容器后丢失：

```bash
# 容器内：拷贝到挂载目录（容器退出后仍保留）
cp -r ~/synced_output /workspace/                      # 宿主机 ~/autoware/synced_output/
cp -r ~/synced_output /autoware-carla-perception-sim/  # 宿主机 项目目录/synced_output/

# 宿主机：从容器拉取到本地
docker cp $(docker ps -q):/root/synced_output ~/synced_output
docker cp $(docker ps -q):/root/semantic_output ~/semantic_output

# 修复权限（容器内root创建，宿主机用户无写权限）
sudo chown -R $(id -un):$(id -gn) ~/"cp目标文件夹"/synced_output/
```

### 多传感器时间对齐验证

CARLA异步仿真模式下，不同传感器数据到达ROS 2话题的时间不同步。`save_by_direction.py` 内置帧间时间差测量，每次保存帧时自动输出各话题时间戳差异：

```bash
# 容器内运行导出工具，观察日志中的时间差输出
source /opt/autoware/setup.bash
python3 /workspace/scripts/save_by_direction.py
# 每次按 Enter 保存帧时，日志会输出类似：
#   时间差: seg<4.2ms, pcd<8.7ms, cam间<3.1ms
#   (cam_FRONT_LEFT_vs_FRONT=1.2ms, cam_BACK_vs_FRONT=2.3ms,
#    pcd_vs_cam_FRONT=7.8ms, seg_FRONT_vs_cam=3.5ms, ...)
```

#### 测量指标

| 对比维度 | 典型时间差 | 说明 |
|---------|----------|------|
| 语义分割 vs 同方向相机 | **<5ms** | `seg_{方向}_vs_cam`，6路语义分割帧与对应相机帧时间差 |
| LiDAR点云 vs 参考相机 | **<10ms** | `pcd_vs_cam_FRONT`，LiDAR点云与FRONT相机帧时间差 |
| 6路相机间 | **<5ms** | `cam_{方向}_vs_FRONT`，其余5路相机与FRONT相机帧时间差 |

#### 时间对齐方法

基于上述测量结果（传感器帧间误差<10ms），PointPainting融合节点采用 **ROS 2 消息时间戳软同步**（`header.stamp`）：

1. **语义节点**（`semantic_segmentation_node.py`）：使用 CARLA 仿真时间戳 `image.timestamp` 填充 `header.stamp`
2. **融合节点**（`point_painting_fusion_node.py`）：滑动缓冲窗口（30帧）+ 最近邻时间戳匹配（max_diff=50ms）
3. 每帧点云到达时，在缓冲区内查找与其时间戳最接近的语义帧进行投影融合

```
CARLA仿真时钟
  ├── image.timestamp → semantic_segmentation_node → header.stamp → /perception/semantic_segmentation/raw
  └── snapshot.timestamp → carla_interface → header.stamp → /sensing/lidar/concatenated/pointcloud
                                    ↓
          point_painting_fusion_node: _find_closest_semantic(pcd_ts)
              → 缓冲窗口30帧内最近邻匹配 → 时间差<50ms: 融合; >50ms: 跳过
```

时间差异常告警阈值：20ms（debug日志）、50ms（warn日志+跳过融合）。

### PCD点云转PNG图像

将LiDAR PCD文件（ASCII格式）转为BEV鸟瞰图PNG：

```bash
# 单文件转换
python3 /workspace/scripts/pcd_to_png.py ~/synced_output/前视_FRONT/pcd_40_000000596.pcd

# 批量转换所有PCD
for f in ~/synced_output/*/pcd_*.pcd; do
    python3 /workspace/scripts/pcd_to_png.py "$f" -o "${f%.pcd}.png"
done
```

输出BEV俯视图，上方为前方，颜色按高度（蓝=地面 → 红=高物体）。

### 360度全景拼接

将6路相机/语义分割图像拼接为360°全景图（宽度=6×原图宽度）：

```bash
# RGB全景图
python3 /workspace/scripts/panorama_360.py ~/synced_output --type cam --ts 40_000000596 -o /workspace/panorama_360_cam.png

# 语义分割全景图
python3 /workspace/scripts/panorama_360.py ~/synced_output --type seg --ts 40_000000596 -o /workspace/panorama_360_seg.png
```

拼接方法：`geo`（默认，基于标定FOV/yaw精确映射，论文推荐）或 `stitch`（OpenCV特征匹配）。

### 3D目标检测精度评估

与CARLA真值对比，计算Precision/Recall/F1/IoU：

```bash
# 1. 生成交通参与者（评估目标）
python3 /workspace/scripts/spawn_traffic.py --cars 15 --walkers 10 --clean

# 2. 运行评估（30-60秒）
source /opt/autoware/setup.bash
python3 /workspace/scripts/eval_detection.py --duration 30 --iou 0.3 --output /workspace/eval_report.json

# 3. 查看报告
cat /workspace/eval_report.json
```

评估报告包含：
- 按类别统计：TP/FP/FN → Precision/Recall/F1
- 诊断信息：每帧平均检测数、检测标签分布
- 总体质量评级：F1≥0.7良好、0.5-0.7一般、<0.5较差

无shapely库时使用中心点距离近似IoU，安装 `pip3 install shapely` 可获得精确多边形IoU。

### 系统验证

一键运行全部验证：

```bash
bash /workspace/scripts/verify-all.sh
```

最新验证结果见 `verification_report.md`（自动生成）。
验证内容和原理详见 `docs/VERIFICATION.md`，覆盖：
- 多传感器时间对齐（帧间时间差<10ms）
- CenterPoint 检测器升级（5步自动检查）
- 3D 检测精度评估（Precision/Recall/F1/IoU）
- PointPainting 语义增强（距离分层 boost 统计）

## 许可证

Apache-2.0

  
