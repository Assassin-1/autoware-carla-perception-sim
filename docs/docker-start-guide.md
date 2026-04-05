# Docker容器启动指南

本指南说明如何在Docker容器中运行BEV感知融合模块。

## 前置要求

- Docker已安装并运行
- NVIDIA Docker（如需GPU支持）
- 镜像 `autoware-carla:universe-devel-cuda` 已拉取到本地

## 快速启动

### 方式一：使用启动脚本（推荐）

```bash
cd /home/ryan/autoware-carla-perception-sim

# 给脚本添加执行权限
chmod +x start-container.sh

# 启动容器
./start-container.sh
```

### 方式二：使用docker-compose

```bash
cd /home/ryan/autoware-carla-perception-sim

# 启动容器（后台运行）
docker-compose up -d

# 进入容器
docker-compose exec bev-perception-dev bash

# 停止容器
docker-compose down
```

### 方式三：使用docker run命令

```bash
cd /home/ryan/autoware-carla-perception-sim

# 授权X11（用于GUI显示）
xhost +local:docker

# 启动并进入容器
docker run -it --rm \
    --privileged \
    --net=host \
    --ipc=host \
    --pid=host \
    --gpus all \
    -e DISPLAY=$DISPLAY \
    -e TERM=xterm-256color \
    -e XAUTHORITY=$XAUTHORITY \
    -e XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR \
    -e NVIDIA_DRIVER_CAPABILITIES=all \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
    -v ~/autoware-carla-perception-sim:/workspace \
    autoware-carla:universe-devel-cuda \
    /bin/bash
```

## 在容器内运行示例

进入容器后：

```bash
# 进入工作目录
cd /workspace

# 安装Python依赖（如果需要）
pip install PyQt5

# 运行示例程序
python examples/demo_quickstart.py
python examples/demo_mock_data.py
python examples/demo_performance_modes.py
python examples/demo_gui_themes.py

# ROS 2相关示例（如容器内有ROS）
source /opt/ros/humble/setup.bash
python examples/demo_ros_publisher.py
python examples/demo_ros_subscriber.py
```

## 容器配置说明

### docker-compose.yml 配置项

| 配置项 | 说明 |
|-------|------|
| `image` | 使用的Docker镜像 |
| `container_name` | 容器名称 |
| `privileged` | 特权模式（访问硬件） |
| `network_mode: host` | 使用主机网络 |
| `ipc: host` | 使用主机IPC命名空间 |
| `pid: host` | 使用主机PID命名空间 |
| `volumes` | 挂载目录 |
| `environment` | 环境变量 |

### 挂载的目录

- `~/autoware-carla-perception-sim:/workspace` - 项目代码
- `/tmp/.X11-unix:/tmp/.X11-unix:ro` - X11图形界面（只读）

### 环境变量

- `DISPLAY` - X11显示
- `XAUTHORITY` - X11认证
- `XDG_RUNTIME_DIR` - 运行时目录
- `NVIDIA_DRIVER_CAPABILITIES` - NVIDIA驱动能力

## 常见问题

### GUI无法显示

```bash
# 在宿主机上运行
xhost +local:docker
```

### 找不到镜像

```bash
# 确认镜像存在
docker images | grep autoware-carla

# 如需要，拉取或加载镜像
```

### GPU不可用

确认安装了NVIDIA Docker，并在启动命令中添加 `--gpus all`

## 一键运行示例（不进入容器）

```bash
# 直接在容器内运行示例
docker exec -it bev-perception-dev bash -c "cd /workspace && python examples/demo_quickstart.py"
```
