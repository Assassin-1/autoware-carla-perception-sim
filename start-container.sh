#!/bin/bash
# BEV感知融合模块 - Docker容器启动脚本
# 仿照Autoware项目启动方式

echo "-----------------------------------------------------------------"
echo "启动 BEV感知融合模块 开发容器"
echo "镜像: autoware-carla:universe-devel-cuda"
echo "工作空间: ~/autoware-carla-perception-sim -> /workspace"
echo "-----------------------------------------------------------------"

# 授权X11图形界面（必须，用于GUI显示）
xhost +local:docker > /dev/null 2>&1

# 核心启动命令
docker run -it --rm \
    --privileged \
    --net=host \
    --ipc=host \
    --pid=host \
    --gpus all \
    -e LOCAL_UID=$(id -u) \
    -e LOCAL_GID=$(id -g) \
    -e LOCAL_USER=$(id -un) \
    -e LOCAL_GROUP=$(id -gn) \
    -e DISPLAY=$DISPLAY \
    -e TERM=xterm-256color \
    -e XAUTHORITY=$XAUTHORITY \
    -e XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR \
    -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e TZ=$(cat /etc/timezone) \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
    -v ~/autoware-carla-perception-sim:/workspace \
    autoware-carla:universe-devel-cuda \
    /bin/bash

echo -e "\n✅ 容器已退出"
