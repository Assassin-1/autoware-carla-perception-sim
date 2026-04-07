#!/bin/bash
# 启动Autoware Docker容器并部署BEV感知模块
# 使用方法: ./scripts/start-autoware-with-bev.sh

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

echo "============================================================"
echo "BEV感知模块 - Autoware Docker启动脚本"
echo "============================================================"
echo ""
echo "项目目录: $PROJECT_ROOT"
echo "Autoware目录: $HOME/autoware"
echo ""

# 检查Autoware目录
if [ ! -d "$HOME/autoware" ]; then
    echo "❌ 错误: Autoware目录不存在: $HOME/autoware"
    exit 1
fi

# 检查项目目录
if [ ! -d "$PROJECT_ROOT" ]; then
    echo "❌ 错误: 项目目录不存在: $PROJECT_ROOT"
    exit 1
fi

# 设置X11授权
echo "设置X11图形授权..."
xhost +local:docker > /dev/null 2>&1

# 进入Autoware目录
cd "$HOME/autoware"

echo ""
echo "启动Autoware Docker容器..."
echo "============================================================"
echo ""

# 启动Docker容器
exec sudo docker run -it --rm \
    --privileged \
    --net=host \
    --ipc=host \
    --pid=host \
    --gpus all \
    -e LOCAL_UID=0 \
    -e LOCAL_GID=0 \
    -e LOCAL_USER=root \
    -e LOCAL_GROUP=root \
    -e DISPLAY="$DISPLAY" \
    -e TERM=xterm-256color \
    -e XAUTHORITY="$XAUTHORITY" \
    -e XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" \
    -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e TZ="Asia/Shanghai" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
    -v "$HOME/autoware:/workspace" \
    -v "$HOME/autoware_map/Town01:/autoware_map:ro" \
    -v "$HOME/autoware_data:/autoware_data:rw" \
    -v "$PROJECT_ROOT:/autoware-carla-perception-sim:rw" \
    -v "/usr/share/fonts:/usr/share/fonts:ro" \
    -v "/usr/local/share/fonts:/usr/local/share/fonts:ro" \
    ghcr.io/autowarefoundation/autoware:universe-devel-cuda \
    /bin/bash
