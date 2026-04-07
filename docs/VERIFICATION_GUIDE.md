# 完整启动流程验证指南

本文档说明如何验证BEV感知模块的完整启动流程。

---

## 验证阶段概述

| 阶段 | 说明 | 预计时间 |
|------|------|---------|
| 1. 前置条件检查 | 验证环境是否就绪 | 1分钟 |
| 2. 启动Docker容器 | 启动Autoware Docker | 1分钟 |
| 3. 容器内配置 | 初始配置和链接 | 2分钟 |
| 4. 编译模块 | colcon编译 | 5-15分钟 |
| 5. 功能验证 | 验证ROS包和节点 | 2分钟 |
| 6. (可选) CARLA仿真 | 启动完整联合仿真 | 10分钟+ |

---

## 阶段1: 前置条件检查

在**宿主机**执行：

```bash
cd /home/ryan/autoware-carla-perception-sim

# 运行验证脚本
./scripts/verify-deployment.sh
```

**预期结果**: 所有5项检查都显示 ✓

---

## 阶段2: 启动Autoware Docker容器

在**宿主机**执行：

```bash
cd /home/ryan/autoware-carla-perception-sim

# 使用项目脚本启动
./scripts/start-autoware-with-bev.sh
```

**预期结果**: 成功进入Docker容器，提示符为 `root@<hostname>:/workspace#`

---

## 阶段3: 容器内配置和链接

在**Docker容器内**执行：

### 3.1 初始配置（仅首次）

```bash
# 1. 安装RViz2插件
apt update && apt install -y ros-humble-rviz-2d-overlay-plugins

# 2. 配置git
git config --global --add safe.directory /workspace

# 3. 创建数据链接
ln -s /autoware_data /root/autoware_data

# 4. 加载Autoware环境
source install/setup.bash
```

### 3.2 链接BEV模块

```bash
cd /workspace/src

# 删除旧链接（如果有）
rm -f bev_perception_fusion bev_perception_gui carla_sensor_extension bev_perception_rviz

# 创建新链接
ln -sf /autoware-carla-perception-sim/src/bev_perception_fusion .
ln -sf /autoware-carla-perception-sim/src/bev_perception_gui .
ln -sf /autoware-carla-perception-sim/src/carla_sensor_extension .
ln -sf /autoware-carla-perception-sim/src/bev_perception_rviz .

# 验证链接
ls -la bev_* carla_*
```

**预期结果**:
```
bev_perception_fusion -> /autoware-carla-perception-sim/src/bev_perception_fusion
bev_perception_gui -> /autoware-carla-perception-sim/src/bev_perception_gui
bev_perception_rviz -> /autoware-carla-perception-sim/src/bev_perception_rviz
carla_sensor_extension -> /autoware-carla-perception-sim/src/carla_sensor_extension
```

### 3.3 (可选) 使用一键部署脚本

以上步骤可以简化为：

```bash
/autoware-carla-perception-sim/scripts/deploy-in-container.sh
```

---

## 阶段4: 编译BEV感知模块

在**Docker容器内**执行：

```bash
cd /workspace

# 确保环境已加载
source install/setup.bash

# 检查colcon能否识别包
colcon list | grep -E "bev_|carla_sensor"

# 预期输出:
#   bev_perception_fusion    src/bev_perception_fusion
#   bev_perception_gui       src/bev_perception_gui
#   bev_perception_rviz      src/bev_perception_rviz
#   carla_sensor_extension   src/carla_sensor_extension
```

### 4.1 开始编译

```bash
# 标准编译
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

**预期结果**: 编译完成，显示 `Finished <<< 包名`

### 4.2 重新加载环境

```bash
source install/setup.bash
```

---

## 阶段5: 功能验证

在**Docker容器内**执行：

### 5.1 验证ROS 2包

```bash
# 检查包是否可识别
ros2 pkg list | grep bev_

# 预期输出:
#   bev_perception_fusion
#   bev_perception_gui
#   bev_perception_rviz
#   carla_sensor_extension
```

### 5.2 验证可执行文件

```bash
# 检查bev_perception_fusion的可执行文件
ros2 pkg executables bev_perception_fusion

# 预期输出:
#   bev_perception_fusion output_converter_node.py
#   bev_perception_fusion performance_mode_manager.py

# 检查bev_perception_gui的可执行文件
ros2 pkg executables bev_perception_gui

# 预期输出:
#   bev_perception_gui run_gui.py
```

### 5.3 验证消息类型

```bash
ros2 interface list | grep bev_

# 预期输出包含:
#   bev_perception_fusion/msg/BevObject
#   bev_perception_fusion/msg/BevPerceptionOutput
#   bev_perception_gui/msg/GuiCommand
```

### 5.4 (可选) 测试启动节点

```bash
# 测试性能模式管理器（后台运行）
ros2 run bev_perception_fusion performance_mode_manager.py --ros-args -p mode:=balanced &
NODE_PID=$!

# 给一点时间启动
sleep 2

# 检查节点是否运行
ros2 node list

# 预期输出包含: /performance_mode_manager

# 检查参数
ros2 param list /performance_mode_manager

# 切换模式
ros2 param set /performance_mode_manager mode speed

# 停止节点
kill $NODE_PID
```

---

## 阶段6: (可选) CARLA联合仿真

### 6.1 启动CARLA（宿主机，新终端）

```bash
cd ~/Carla_0.9.16

./CarlaUE4.sh \
    -prefernvidia \
    -quality-level=Low \
    -RenderOffScreen \
    -carla-rpc-host=127.0.0.1 \
    -carla-stream-host=127.0.0.1
```

### 6.2 启动Autoware仿真（Docker容器内）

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

### 6.3 启动BEV模块（Docker容器内，新终端）

```bash
# 首先重新进入容器
docker exec -it <container_name> bash

cd /workspace
source install/setup.bash

# 启动性能模式管理器
ros2 run bev_perception_fusion performance_mode_manager.py --ros-args -p mode:=balanced
```

---

## 快速验证命令汇总

```bash
# === 宿主机 ===
./scripts/verify-deployment.sh              # 检查环境
./scripts/start-autoware-with-bev.sh       # 启动Docker

# === Docker容器内 ===
/autoware-carla-perception-sim/scripts/deploy-in-container.sh  # 一键部署
source install/setup.bash                                   # 加载环境
ros2 pkg list | grep bev_                                   # 验证包
ros2 pkg executables bev_perception_fusion                  # 验证可执行文件
```

---

## 常见问题

### Q: colcon找不到包？

A: 确保：
1. 符号链接路径正确：`ls -la /workspace/src/`
2. `package.xml` 存在于每个包目录
3. 已执行 `source install/setup.bash`

### Q: 编译失败？

A: 尝试：
1. 删除build/install/log：`rm -rf build/bev_* install/bev_* log/`
2. 使用顺序编译：`MAKEFLAGS="-j1" colcon build ... --executor sequential`

### Q: 容器内无法看到项目目录？

A: 确保启动容器时添加了 `-v /home/ryan/autoware-carla-perception-sim:/autoware-carla-perception-sim:rw`

---

**更新日期**: 2026-04-07
