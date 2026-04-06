# BEV感知融合模块 - 快速参考卡

## 快速开始

### 无需ROS - 运行示例
```bash
cd /path/to/autoware-carla-perception-sim

# 快速入门
python examples/demo_quickstart.py

# 模拟数据可视化
python examples/demo_mock_data.py --num-objects 15 --mode balanced

# 性能模式切换
python examples/demo_performance_modes.py --initial-mode speed

# 主题切换
python examples/demo_gui_themes.py
```

### Docker容器运行
```bash
# 方式一：启动脚本
./start-container.sh

# 方式二：docker-compose
docker-compose up -d
docker-compose exec bev-perception-dev bash

# 在容器内
cd /workspace
python3 examples/demo_mock_data.py
```

### ROS 2节点运行
```bash
cd ~/autoware
source install/setup.bash

# 性能模式管理器
ros2 run bev_perception_fusion performance_mode_manager.py

# 切换模式
ros2 param set /performance_mode_manager mode accuracy
ros2 param set /performance_mode_manager mode balanced
ros2 param set /performance_mode_manager mode speed

# PyQt GUI
ros2 run bev_perception_gui run_gui.py
```

---

## 示例程序清单

| 示例 | 描述 | 命令 |
|-----|------|------|
| `demo_quickstart.py` | 快速入门 | `python examples/demo_quickstart.py` |
| `demo_mock_data.py` | 模拟数据可视化 | `python examples/demo_mock_data.py --num-objects 20` |
| `demo_gui_themes.py` | 主题切换 | `python examples/demo_gui_themes.py` |
| `demo_performance_modes.py` | 性能模式切换 | `python examples/demo_performance_modes.py --initial-mode speed` |
| `demo_ros_publisher.py` | ROS发布者 | `python examples/demo_ros_publisher.py --rate 10` |
| `demo_ros_subscriber.py` | ROS订阅者 | `python examples/demo_ros_subscriber.py --topic /perception/bev_objects` |

---

## 常用参数

### demo_mock_data.py
```bash
--num-objects N    # 物体数量 (默认: 10)
--mode MODE        # 性能模式: accuracy/balanced/speed
```

### demo_performance_modes.py
```bash
--initial-mode MODE  # 初始模式: accuracy/balanced/speed
```

### demo_ros_publisher.py
```bash
--topic TOPIC      # ROS话题 (默认: /perception/bev_objects)
--rate RATE        # 发布频率Hz (默认: 5.0)
--mode MODE        # 性能模式
```

---

## 性能模式对比

| 模式 | 延迟 | 检测质量 | 适用场景 |
|-----|------|---------|---------|
| `accuracy` | 150ms | 100% | 高精度要求 |
| `balanced` | 80ms | 80% | 平衡模式（默认） |
| `speed` | 30ms | 60% | 实时性要求高 |

---

## 项目结构速查

```
autoware-carla-perception-sim/
├── examples/              # 示例与演示
├── src/
│   ├── bev_perception_fusion/    # 核心融合包
│   ├── carla_sensor_extension/   # CARLA传感器扩展
│   └── bev_perception_gui/       # GUI包
├── docs/                  # 文档
├── scripts/               # 辅助脚本
├── tests/                 # 测试
├── docker-compose.yml     # Docker配置
├── start-container.sh     # Docker启动脚本
└── README.md              # 主文档
```

---

## Docker命令速查

```bash
# 启动容器（后台）
docker-compose up -d

# 进入容器
docker-compose exec bev-perception-dev bash

# 停止容器
docker-compose down

# 查看运行状态
docker-compose ps

# 查看日志
docker-compose logs -f
```

---

## ROS 2常用命令

```bash
# 查看话题列表
ros2 topic list

# 查看话题数据
ros2 topic echo /perception/bev_objects

# 查看话题频率
ros2 topic hz /perception/bev_objects

# 查看节点列表
ros2 node list

# 查看参数列表
ros2 param list

# 设置参数
ros2 param set /node_name param_name value
```

---

## 文档索引

| 文档 | 说明 |
|-----|------|
| `README.md` | 项目主文档 |
| `docs/PROJECT_SUMMARY.md` | 项目总结 |
| `docs/docker-start-guide.md` | Docker启动指南 |
| `docs/BUILD.md` | 编译指南 |
| `docs/TESTING.md` | 测试指南 |
| `examples/README.md` | 示例文档 |

---

## Git提交速查

```bash
# 查看状态
git status

# 查看最近提交
git log --oneline -10

# 添加文件
git add <file>

# 提交
git commit -m "type(scope): message"

# 提交类型: feat/fix/docs/style/refactor/test
```

---

**提示**: 按 `Ctrl+C` 退出正在运行的程序
