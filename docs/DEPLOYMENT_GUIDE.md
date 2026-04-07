# BEV感知模块部署指南

本指南说明如何将BEV感知模块部署到Autoware工作空间。

---

## 前置条件

- ✅ Autoware Docker镜像已加载 (`ghcr.io/autowarefoundation/autoware:universe-devel-cuda` 或 `autoware-carla:universe-devel-cuda`)
- ✅ Autoware工作空间位于 `~/autoware`
- ✅ 本项目位于 `/home/ryan/autoware-carla-perception-sim`

---

## 部署步骤

### 步骤1: 启动Autoware Docker容器

在**宿主机**新开终端执行：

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
    -v /home/ryan/autoware-carla-perception-sim:/autoware-carla-perception-sim:rw \
    ghcr.io/autowarefoundation/autoware:universe-devel-cuda /bin/bash
```

---

### 步骤2: 容器内初始配置（仅首次）

进入Docker容器后执行：

```bash
# 1. 安装RViz2插件
apt update && apt install -y ros-humble-rviz-2d-overlay-plugins

# 2. 进入工作空间
cd /workspace

# 3. 配置git安全目录
git config --global --add safe.directory /workspace

# 4. 加载Autoware环境
source install/setup.bash

# 5. 安装Python依赖
pip3 install carla==0.9.16 ansible

# 6. 安装Ansible集合
ansible-galaxy collection install -f -r "ansible-galaxy-requirements.yaml"

# 7. 创建数据目录链接
ln -s /autoware_data /root/autoware_data
```

---

### 步骤3: 链接BEV感知模块

在Docker容器内执行：

```bash
cd /workspace/src

# 删除旧链接（如果存在）
rm -f bev_perception_fusion bev_perception_gui carla_sensor_extension bev_perception_rviz

# 创建新链接
ln -sf /autoware-carla-perception-sim/src/bev_perception_fusion .
ln -sf /autoware-carla-perception-sim/src/bev_perception_gui .
ln -sf /autoware-carla-perception-sim/src/carla_sensor_extension .
ln -sf /autoware-carla-perception-sim/src/bev_perception_rviz .

# 验证链接
ls -la
```

应该看到类似输出：
```
bev_perception_fusion -> /autoware-carla-perception-sim/src/bev_perception_fusion
bev_perception_gui -> /autoware-carla-perception-sim/src/bev_perception_gui
bev_perception_rviz -> /autoware-carla-perception-sim/src/bev_perception_rviz
carla_sensor_extension -> /autoware-carla-perception-sim/src/carla_sensor_extension
```

---

### 步骤4: 编译BEV感知模块

**⚠️ 重要提示**: 
- C++包 (carla_sensor_extension, bev_perception_rviz) 可能遇到CMake问题
- 推荐使用 `--python-only` 模式部署，包含所有核心功能
- 详细排查指南请参考 [CMAKE_TROUBLESHOOTING.md](./CMAKE_TROUBLESHOOTING.md)

#### 方式A: 一键部署脚本（推荐）

```bash
# Python-only模式（推荐，跳过C++包）
/autoware-carla-perception-sim/scripts/deploy-in-container.sh --python-only

# 或完整编译
/autoware-carla-perception-sim/scripts/deploy-in-container.sh
```

#### 方式B: 手动编译

在Docker容器内执行：

在Docker容器内执行：

```bash
cd /workspace

# 首先确保Autoware环境已加载
source install/setup.bash

# 检查包是否被colcon识别
colcon list | grep bev_

# 编译BEV感知模块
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
```

编译成功后，重新加载环境：

```bash
source install/setup.bash
```

---

### 步骤5: 验证部署

在Docker容器内执行：

```bash
# 1. 检查ROS 2包是否可识别
ros2 pkg list | grep bev_

# 应该看到：
#   bev_perception_fusion
#   bev_perception_gui
#   bev_perception_rviz
#   carla_sensor_extension

# 2. 检查可执行文件
ros2 pkg executables bev_perception_fusion
ros2 pkg executables bev_perception_gui

# 3. 检查消息类型
ros2 interface list | grep bev_

# 4. 测试启动性能模式管理器（可选）
ros2 run bev_perception_fusion performance_mode_manager.py --ros-args -p mode:=balanced &
# 按Ctrl+C停止
```

---

## 使用BEV感知模块

### 启动性能模式管理器

```bash
# 终端1: 启动管理器
ros2 run bev_perception_fusion performance_mode_manager.py --ros-args -p mode:=balanced

# 终端2: 切换模式
ros2 param set /performance_mode_manager mode accuracy
ros2 param set /performance_mode_manager mode balanced
ros2 param set /performance_mode_manager mode speed
```

### 启动输出转换器

```bash
ros2 run bev_perception_fusion output_converter_node.py
```

### 启动PyQt GUI

```bash
ros2 run bev_perception_gui run_gui.py
```

### 使用Launch文件

```bash
# 启动模拟数据发布+GUI
ros2 launch bev_perception_fusion demo_mock_with_gui.launch.py
```

---

## 与CARLA联合仿真

详见 [CARLA_AUTOWARE_INTEGRATION.md](./CARLA_AUTOWARE_INTEGRATION.md)

快速启动流程：

```bash
# 终端1（宿主机）: 启动CARLA
cd ~/Carla_0.9.16
bash ./CarlaUE4.sh \
    -prefernvidia \
    -quality-level=Low \
    -RenderOffScreen \
    -carla-rpc-host=127.0.0.1 \
    -carla-stream-host=127.0.0.1

# 终端2: 启动Autoware Docker（见步骤1）

# 终端2（容器内）: 启动端到端仿真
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

# 终端3（容器内）: 启动BEV感知模块
cd /workspace
source install/setup.bash

ros2 run bev_perception_fusion performance_mode_manager.py --ros-args -p mode:=balanced
```

---

## 常见问题

### Q: colcon找不到包？

A: 确保：
1. 链接路径正确（在容器内是 `/autoware-carla-perception-sim/src/...`）
2. `package.xml` 文件存在
3. 执行了 `source install/setup.bash`

### Q: 编译失败？

A: 尝试：
1. 删除build目录：`rm -rf build/bev_perception_* install/bev_perception_* log/latest_build`
2. 使用顺序编译：`MAKEFLAGS="-j1" colcon build ... --executor sequential`
3. 检查依赖是否都安装：`rosdep install --from-paths src --ignore-src -r -y`

### Q: 导入Python模块失败？

A: 确保使用了 `--symlink-install` 编译，并且重新 `source install/setup.bash`

### Q: 如何在容器外访问GUI？

A: 确保启动容器时正确设置了 `DISPLAY` 和 `-v /tmp/.X11-unix:/tmp/.X11-unix`，并且在宿主机执行了 `xhost +local:docker`

---

## 快速参考

| 命令 | 说明 |
|------|------|
| `colcon list` | 列出所有可识别的包 |
| `colcon build --packages-select <pkg1> <pkg2>` | 编译指定包 |
| `ros2 pkg list` | 列出所有ROS 2包 |
| `ros2 pkg executables <pkg>` | 列出包的可执行文件 |
| `ros2 run <pkg> <executable>` | 运行节点 |
| `ros2 launch <pkg> <launch_file>` | 运行launch文件 |

---

**更新日期**: 2026-04-07
