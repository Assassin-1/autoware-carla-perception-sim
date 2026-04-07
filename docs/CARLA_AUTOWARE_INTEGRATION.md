# CARLA与Autoware联合自动驾驶环境感知仿真指南（Docker版）

本指南说明如何使用Docker实现CARLA仿真器与Autoware Universe的联合环境感知仿真。

---

## 系统架构

```
┌─────────────────┐         ┌─────────────────────┐
│   CARLA仿真器    │         │  Autoware Docker容器  │
│  (宿主机)       │◄───────►│  (包含完整Autoware)  │
│                 │ 网络通信  │                     │
│  - 车辆/行人    │         │  - autoware_carla_   │
│  - 传感器数据   │         │    interface         │
│  - 世界环境     │         │  - 感知栈           │
└─────────────────┘         │  - 本项目BEV模块    │
                            └─────────────────────┘
```

**优势**: 避免ROS 2话题塞满宿主机网络带宽

---

## 前置准备

### 1. 安装Docker

```bash
# 确保已安装Docker和NVIDIA Docker
docker --version
nvidia-docker --version
```

### 2. 下载Autoware Docker镜像（仅首次）

```bash
# 克隆Autoware仓库
cd ~
git clone https://github.com/autowarefoundation/autoware.git
cd autoware

# 安装skopeo
sudo apt update && sudo apt install -y skopeo

# 从镜像源下载Autoware镜像（使用国内镜像加速）
skopeo copy \
    docker://ghcr.nju.edu.cn/autowarefoundation/autoware:universe-devel-cuda \
    docker-archive:autoware-universe-devel-cuda.tar

# 加载Docker镜像（可能需要较长时间，请耐心等待）
sudo docker load -i autoware-universe-devel-cuda.tar
```

---

## 启动CARLA（宿主机）

### 准备CARLA

确保CARLA 0.9.16已安装在宿主机：

```bash
cd ~/Carla_0.9.16  # 根据实际CARLA目录修改
```

### 启动CARLA

```bash
cd ~/Carla_0.9.16

bash ./CarlaUE4.sh \
    -prefernvidia \
    -quality-level=Low \
    -RenderOffScreen \
    -carla-rpc-host=127.0.0.1 \
    -carla-stream-host=127.0.0.1
```

参数说明：
- `-prefernvidia`: 优先使用NVIDIA GPU
- `-quality-level=Low`: 低质量（提升性能）
- `-RenderOffScreen`: 无头模式（不显示窗口）
- `-carla-rpc-host=127.0.0.1`: RPC端口绑定本地
- `-carla-stream-host=127.0.0.1`: 数据流绑定本地

---

## 启动Autoware Docker容器

### 方式一：使用Autoware官方脚本（有时会有挂载问题）

```bash
cd ~/autoware

sudo ./docker/run.sh --devel \
    --workspace ~/autoware \
    --map-path ~/autoware_map/Town01 \
    --data-path ~/autoware_data
```

### 方式二：使用docker run命令（推荐，更稳定）

```bash
sudo docker run -it --rm --net=host --gpus all \
    -e LOCAL_UID=0 -e LOCAL_GID=0 -e LOCAL_USER=root -e LOCAL_GROUP=root \
    -e DISPLAY=:1 -v /tmp/.X11-unix/:/tmp/.X11-unix \
    -e XAUTHORITY=/run/user/1000/gdm/Xauthority -e XDG_RUNTIME_DIR= \
    -e NVIDIA_DRIVER_CAPABILITIES=all -e TZ=Asia/Shanghai \
    -v /home/ryan/autoware:/workspace \
    -v /home/ryan/autoware_map/Town01:/autoware_map:ro \
    -v /home/ryan/autoware_data:/autoware_data:rw \
    -v /home/ryan/autoware-carla-perception-sim:/autoware-carla-perception-sim:rw \
    -v /usr/share/fonts:/usr/share/fonts:ro \
    -v /usr/local/share/fonts:/usr/local/share/fonts:ro \
    ghcr.io/autowarefoundation/autoware:universe-devel-cuda /bin/bash
```

### 方式三：使用项目提供的启动脚本（最简单）

```bash
cd /home/ryan/autoware-carla-perception-sim
./scripts/start-autoware-with-bev.sh
```

参数说明：
- `--net=host`: 使用宿主机网络（与CARLA通信）
- `--gpus all`: 启用所有GPU
- `-v ...`: 挂载工作空间、地图、数据目录
- `--rm`: 退出后自动删除容器

---

## 容器内操作

### 首次启动配置（仅第一次需要执行）

进入Docker容器后，按以下步骤操作：

```bash
# 1. 安装RViz2插件
apt update && apt install ros-humble-rviz-2d-overlay-plugins

# 2. 进入工作空间
cd /workspace

# 3. 配置git安全目录
git config --global --add safe.directory /workspace

# 4. (可选) 拉取最新代码
# git pull

# 5. (可选) 创建src目录并导入代码
# mkdir -p src
# vcs import src < repositories/autoware.repos

# 6. (可选) 编译Autoware（首次需要，内存/CPU不足时使用sequential）
# colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
# 或（防止内存/CPU占用过多）
# MAKEFLAGS="-j1" colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --executor sequential

# 7. 加载环境
source install/setup.bash

# 8. 安装Python依赖
pip3 install carla==0.9.16 ansible

# 9. 安装Ansible集合
ansible-galaxy collection install -f -r "ansible-galaxy-requirements.yaml"

# 10. 安装RViz主题（需要输入密码）
ansible-playbook autoware.dev_env.install_rviz_theme --ask-become-pass

# 11. 创建数据目录链接
sudo ln -s /autoware_data /root/autoware_data
```

---

## 部署本项目的BEV感知模块

### 方式一：使用一键部署脚本（推荐）

如果使用方式三启动容器（项目脚本），在容器内直接执行：

```bash
/autoware-carla-perception-sim/scripts/deploy-in-container.sh
```

### 方式二：手动部署

```bash
cd /workspace/src

# 删除旧链接（如果存在）
rm -f bev_perception_fusion bev_perception_gui carla_sensor_extension bev_perception_rviz

# 创建新链接（项目已挂载到 /autoware-carla-perception-sim）
ln -sf /autoware-carla-perception-sim/src/bev_perception_fusion .
ln -sf /autoware-carla-perception-sim/src/bev_perception_gui .
ln -sf /autoware-carla-perception-sim/src/carla_sensor_extension .
ln -sf /autoware-carla-perception-sim/src/bev_perception_rviz .

# 验证链接
ls -la

# 编译本项目模块
cd /workspace
colcon build --packages-select \
    bev_perception_fusion \
    carla_sensor_extension \
    bev_perception_gui \
    bev_perception_rviz \
    --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

# 如果内存/CPU不足，使用顺序编译
# MAKEFLAGS="-j1" colcon build --packages-select \
#     bev_perception_fusion \
#     carla_sensor_extension \
#     bev_perception_gui \
#     bev_perception_rviz \
#     --symlink-install \
#     --cmake-args -DCMAKE_BUILD_TYPE=Release \
#     --executor sequential

# 重新加载环境
source install/setup.bash
```

---

## 启动端到端仿真

### 启动完整仿真Pipeline

在Autoware Docker容器内执行：

```bash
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

### 参数说明

| 参数 | 说明 |
|-----|------|
| `map_path` | 地图路径（Town01, Town02等） |
| `vehicle_model` | 车辆模型（sample_vehicle） |
| `sensor_model` | 传感器模型（carla_sensor_kit） |
| `simulator_type` | 仿真器类型（carla） |
| `use_e2e_planning` | 使用端到端规划（true） |
| `host` | CARLA主机地址（127.0.0.1） |
| `port` | CARLA RPC端口（2000） |

---

## 传感器数据话题

### CARLA输入话题

| 话题 | 类型 | 频率 |
|-----|------|------|
| `/sensing/camera/*/image_raw` | `sensor_msgs/Image` | 11Hz |
| `/sensing/lidar/top/pointcloud_before_sync` | `sensor_msgs/PointCloud2` | 11Hz |
| `/sensing/radar/*/raw` | `sensor_msgs/PointCloud2` | 10Hz |
| `/sensing/gnss/pose` | `geometry_msgs/PoseWithCovarianceStamped` | 10Hz |
| `/sensing/imu/imu_raw` | `sensor_msgs/Imu` | 100Hz |

### Autoware感知输出话题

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

## 使用本项目的BEV感知模块

### 1. 启动性能模式管理器

在Autoware Docker容器内：

```bash
cd /workspace
source install/setup.bash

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

### 3. 启动PyQt GUI

```bash
ros2 run bev_perception_gui run_gui.py
```

---

## 可视化与调试

### 方式一：RViz2

```bash
# 在Autoware Docker容器内（需要DISPLAY环境变量正确配置）
ros2 launch autoware_launch rviz.launch.xml
```

RViz2显示配置：
1. PointCloud2 - LiDAR点云
2. Image - 摄像头图像
3. DetectedObjects - 检测结果
4. TF - 坐标系
5. Grid - 地面网格

### 方式二：本项目的PyQt GUI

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

已在启动参数中配置：
- `-quality-level=Low`: 低图形质量
- `-RenderOffScreen`: 无头渲染

### Autoware性能优化

1. **使用性能模式（本项目）**
   ```bash
   # 速度优先（最低延迟）
   ros2 param set /performance_mode_manager mode speed

   # 平衡模式（推荐）
   ros2 param set /performance_mode_manager mode balanced

   # 精度优先（最高精度）
   ros2 param set /performance_mode_manager mode accuracy
   ```

2. **编译优化**
   ```bash
   # 使用Release模式编译
   colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

   # 内存不足时使用顺序编译
   MAKEFLAGS="-j1" colcon build --executor sequential
   ```

---

## 测试与验证

### 功能检查

```bash
# 在Autoware Docker容器内执行

# 1. 检查话题列表
ros2 topic list

# 2. 检查传感器数据
ros2 topic echo /sensing/lidar/top/pointcloud_before_sync

# 3. 检查检测结果
ros2 topic echo /perception/object_recognition/detection/objects

# 4. 检查话题频率
ros2 topic hz /perception/object_recognition/detection/objects
```

### 场景测试

1. **基本检测**
   - CARLA中生成车辆、行人
   - 验证是否被正确检测

2. **多目标跟踪**
   - 生成多个移动目标
   - 验证跟踪ID连续性

3. **端到端仿真**
   - 使用`use_e2e_planning:=true`启动
   - 验证规划、控制完整链路

---

## 常见问题

### Docker容器无法启动

```bash
# 检查Docker服务
sudo systemctl status docker

# 检查NVIDIA Docker
docker run --rm --gpus all nvidia/cuda:11.0-base nvidia-smi
```

### CARLA连接失败

```bash
# 确认CARLA正在运行
ps aux | grep CarlaUE4

# 确认端口2000可访问
telnet 127.0.0.1 2000

# 检查防火墙
sudo ufw status
```

### RViz2无法显示

```bash
# 确认DISPLAY环境变量
echo $DISPLAY

# 确认X11授权
xhost +local:docker

# 在容器外运行RViz2（推荐）
# 在宿主机安装Autoware并运行rviz
```

### 感知性能差

```bash
# 确认使用GPU
nvidia-smi

# 切换到速度优先模式
ros2 param set /performance_mode_manager mode speed

# 检查是否有错误日志
ros2 node list
ros2 node info /perception_node
```

---

## 完整启动流程总结

### 终端1: 启动CARLA（宿主机）

```bash
cd ~/Carla_0.9.16
bash ./CarlaUE4.sh -prefernvidia -quality-level=Low -RenderOffScreen -carla-rpc-host=127.0.0.1 -carla-stream-host=127.0.0.1
```

### 终端2: 启动Autoware Docker（宿主机）

```bash
cd ~/autoware
sudo docker run -it --rm --net=host --gpus all \
    -e LOCAL_UID=0 -e LOCAL_GID=0 -e LOCAL_USER=root -e LOCAL_GROUP=root \
    -e DISPLAY=:1 -v /tmp/.X11-unix/:/tmp/.X11-unix \
    -e XAUTHORITY=/run/user/1000/gdm/Xauthority -e XDG_RUNTIME_DIR= \
    -e NVIDIA_DRIVER_CAPABILITIES=all -e TZ=Asia/Shanghai \
    -v /home/ryan/autoware:/workspace \
    -v /home/ryan/autoware_map/Town01:/autoware_map:ro \
    -v /home/ryan/autoware_data:/autoware_data:rw \
    ghcr.io/autowarefoundation/autoware:universe-devel-cuda /bin/bash
```

### 终端2（容器内）: 启动Autoware仿真

```bash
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

### 终端3（容器内）: 启动本项目模块（可选）

```bash
cd /workspace
source install/setup.bash

ros2 run bev_perception_fusion performance_mode_manager.py --ros-args -p mode:=balanced
```

---

## 参考资料

- [CARLA官方文档](https://carla.readthedocs.io/)
- [Autoware Universe文档](https://autowarefoundation.github.io/autoware-documentation/)
- 本项目设计文档: [2026-04-04-bev-perception-fusion-design.md](./2026-04-04-bev-perception-fusion-design.md)
- 原始参考文档: `/home/ryan/毕设/docer版联合仿真.txt`

---

**更新日期**: 2026-04-06
**重点**: Autoware使用Docker运行，避免网络带宽问题
