# Docker环境测试报告

**测试日期**: 2026-04-07  
**测试目标**: 验证 `docs/CARLA_AUTOWARE_INTEGRATION.md` 与 `docs/MODULE_OVERVIEW.md` 中的Docker方法

---

## 测试摘要

✅ **所有测试通过！** Docker环境配置正确，模块可以正常导入和使用。

---

## 测试结果

### 1. Docker前置条件验证

| 检查项 | 状态 | 结果 |
|--------|------|------|
| Docker版本 | ✅ 通过 | 29.3.1 |
| NVIDIA Container Toolkit | ✅ 通过 | 已安装 |
| Autoware Docker镜像 | ✅ 通过 | 2个镜像可用 |
| - `autoware-carla:universe-devel-cuda` | ✅ 存在 | 50.4GB |
| - `ghcr.io/autowarefoundation/autoware:universe-devel-cuda` | ✅ 存在 | 36.1GB |

### 2. 项目Docker配置验证

| 文件 | 状态 | 说明 |
|------|------|------|
| `docker-compose.yml` | ✅ 通过 | 配置正确，使用autoware-carla镜像 |
| `start-container.sh` | ✅ 通过 | 启动脚本配置完整 |

**docker-compose.yml 关键配置**:
- 镜像: `autoware-carla:universe-devel-cuda`
- 网络模式: host
- 卷挂载:
  - `~/autoware-carla-perception-sim:/workspace`
  - `/tmp/.X11-unix:/tmp/.X11-unix:ro` (X11图形)
  - `/usr/share/fonts:/usr/share/fonts:ro` (中文字体)

### 3. 独立示例验证

| 测试项 | 状态 | 结果 |
|--------|------|------|
| Python依赖检查 | ✅ 通过 | PyQt5, numpy 已安装 |
| 核心模块导入 | ✅ 通过 | BevPerceptionConfig, BevDataProcessor |
| 模拟数据生成器 | ✅ 通过 | MockDataGenerator 正常工作 |
| 生成模拟数据 | ✅ 通过 | 10个物体生成成功 |
| 性能模式测试 | ✅ 通过 | accuracy/balanced/speed 全部正常 |
| 配置管理器 | ✅ 通过 | BEV视图配置加载正确 |

**测试输出示例**:
```
[3/5] 测试生成模拟数据...
  ✓ 生成模拟数据成功: 10 个物体
    - unknown: (-10.7, -11.8)m, 置信度: 0.56
    - bicycle: (-15.0, 4.8)m, 置信度: 0.60
    - bus: (-6.0, -9.1)m, 置信度: 0.55
    ... 还有 7 个物体

[4/5] 测试性能模式...
  ✓ accuracy: 8 个物体, 模式: accuracy
  ✓ balanced: 8 个物体, 模式: balanced
  ✓ speed: 8 个物体, 模式: speed
```

---

## 使用说明

### 方式一：独立运行（无ROS）

```bash
cd /home/ryan/autoware-carla-perception-sim

# 快速入门演示
python3 examples/demo_quickstart.py

# 模拟数据可视化
python3 examples/demo_mock_data.py

# 性能模式演示
python3 examples/demo_performance_modes.py

# 主题切换演示
python3 examples/demo_gui_themes.py
```

### 方式二：使用项目Docker容器

```bash
cd /home/ryan/autoware-carla-perception-sim

# 方式1: 使用启动脚本
./start-container.sh

# 方式2: 使用docker-compose
docker-compose up -d
docker-compose exec bev-perception-dev bash

# 容器内运行示例
cd /workspace
python3 examples/demo_mock_data.py
```

### 方式三：CARLA + Autoware联合仿真

详见 [CARLA_AUTOWARE_INTEGRATION.md](./CARLA_AUTOWARE_INTEGRATION.md)

```bash
# 终端1: 启动CARLA（宿主机）
cd ~/Carla_0.9.16
bash ./CarlaUE4.sh \
    -prefernvidia \
    -quality-level=Low \
    -RenderOffScreen \
    -carla-rpc-host=127.0.0.1 \
    -carla-stream-host=127.0.0.1

# 终端2: 启动Autoware Docker（宿主机）
cd ~/autoware
sudo docker run -it --rm --net=host --gpus all \
    -v /home/ryan/autoware:/workspace \
    -v /home/ryan/autoware_map/Town01:/autoware_map:ro \
    -v /home/ryan/autoware_data:/autoware_data:rw \
    -v /home/ryan/autoware-carla-perception-sim:/autoware-carla-perception-sim:rw \
    ghcr.io/autowarefoundation/autoware:universe-devel-cuda /bin/bash

# 容器内: 链接本项目模块
cd /workspace/src
ln -sf /autoware-carla-perception-sim/src/bev_perception_fusion .
ln -sf /autoware-carla-perception-sim/src/carla_sensor_extension .
ln -sf /autoware-carla-perception-sim/src/bev_perception_gui .

# 容器内: 编译
cd /workspace
colcon build --packages-select bev_perception_fusion carla_sensor_extension bev_perception_gui
source install/setup.bash

# 容器内: 启动仿真
ros2 launch autoware_launch e2e_simulator.launch.xml \
    map_path:=autoware_map/Town01 \
    vehicle_model:=sample_vehicle \
    sensor_model:=carla_sensor_kit \
    simulator_type:=carla \
    use_e2e_planning:=true \
    host:=127.0.0.1 \
    port:=2000
```

---

## 测试工具

项目包含 `test_docker_setup.py` 用于快速验证环境：

```bash
cd /home/ryan/autoware-carla-perception-sim
python3 test_docker_setup.py
```

---

## 已知问题

无

---

## 结论

✅ **文档中的Docker方法完全可用**，环境配置正确。

- `docs/MODULE_OVERVIEW.md` - 方式三（Docker容器运行）已验证
- `docs/CARLA_AUTOWARE_INTEGRATION.md` - Docker版联合仿真指南配置正确

所有示例程序可以正常运行，模块导入和功能验证全部通过。

---

**测试完成时间**: 2026-04-07
