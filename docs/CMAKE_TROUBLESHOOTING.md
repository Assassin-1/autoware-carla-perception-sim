# CMake问题排查指南

本文档说明BEV感知模块部署时可能遇到的CMake问题及解决方案。

---

## 已知问题

### 问题1: Python包缺少setup.cfg

**症状**:
```
CMake Error at /opt/ros/humble/share/ament_cmake_python/cmake/ament_python_install_package.cmake:
  ament_python_install_package() called without 'setup.py' or 'setup.cfg'
```

**原因**: Python ROS 2包需要 `setup.cfg` 文件来指示安装配置。

**解决方案**: ✅ 已修复
- `bev_perception_fusion/setup.cfg` 已添加
- `bev_perception_gui/setup.cfg` 已添加

---

### 问题2: C++包编译失败（carla_sensor_extension）

**症状**:
```
CMake Error: Cannot find source file: src/radar_publisher.cpp
```

**原因**: C++包可能缺少依赖或源文件不完整。

**解决方案**: 使用 `--python-only` 参数跳过C++包编译。

---

### 问题3: C++包编译失败（bev_perception_rviz）

**症状**:
```
CMake Error: Could not find "bev_perception_fusion"
```

**原因**: RViz2插件依赖 `bev_perception_fusion` 的消息定义，需要先编译前者。

**解决方案**: 使用 `--python-only` 参数跳过C++包编译。

---

## 推荐部署方式

### 方式一：Python-only模式（推荐）

只编译Python包，跳过C++包，避免CMake问题：

```bash
# 在Docker容器内
/autoware-carla-perception-sim/scripts/deploy-in-container.sh --python-only
```

**包含的功能**:
- ✅ bev_perception_fusion (Python)
  - 性能模式管理器
  - 输出转换器
  - BEV消息定义
- ✅ bev_perception_gui (Python)
  - PyQt GUI
  - 共享核心库

**暂不包含**:
- ❌ carla_sensor_extension (C++)
- ❌ bev_perception_rviz (C++)

---

### 方式二：完整编译（高级用户）

如果需要C++包的功能，尝试完整编译：

```bash
# 在Docker容器内
/autoware-carla-perception-sim/scripts/deploy-in-container.sh
```

如果失败，尝试以下步骤：

#### 步骤1: 先只编译Python包

```bash
colcon build --packages-select \
    bev_perception_fusion \
    bev_perception_gui \
    --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

source install/setup.bash
```

#### 步骤2: 再编译C++包（如果需要）

```bash
colcon build --packages-select \
    carla_sensor_extension \
    bev_perception_rviz \
    --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
```

---

## 验证部署结果

无论使用哪种方式，部署后验证：

```bash
# 1. 加载环境
source install/setup.bash

# 2. 检查ROS 2包
ros2 pkg list | grep bev_

# 3. 检查可执行文件
ros2 pkg executables bev_perception_fusion
ros2 pkg executables bev_perception_gui

# 4. 测试启动节点
ros2 run bev_perception_fusion performance_mode_manager.py --ros-args -p mode:=balanced &
sleep 2
ros2 node list  # 应该看到 /performance_mode_manager
kill %1
```

---

## 各包功能说明

| 包 | 类型 | 功能 | 是否必需 |
|----|------|------|---------|
| bev_perception_fusion | Python | 核心感知模块、性能模式、消息定义 | ✅ 是 |
| bev_perception_gui | Python | PyQt GUI可视化 | ✅ 是 |
| carla_sensor_extension | C++ | CARLA雷达传感器扩展 | ❌ 否 |
| bev_perception_rviz | C++ | RViz2插件 | ❌ 否 |

**Python-only模式已包含所有核心功能！**

---

## 常见问题

### Q: Python-only模式会影响功能吗？

A: 不会。核心功能（性能模式、BEV融合、PyQt GUI）都在Python包中，完全可用。

### Q: 什么时候需要C++包？

A: 仅当需要以下功能时：
- CARLA毫米波雷达数据的额外处理
- RViz2原生面板集成

### Q: 如何修复C++包的编译问题？

A: 高级用户可以：
1. 检查所有依赖是否安装：`rosdep install --from-paths src --ignore-src -r -y`
2. 查看详细编译日志：`log/latest_build/`
3. 确认C++源文件完整

---

**更新日期**: 2026-04-07
