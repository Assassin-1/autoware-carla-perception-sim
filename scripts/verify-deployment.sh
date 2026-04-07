#!/bin/bash
# BEV感知模块部署验证脚本
# 测试Docker容器启动和基本部署功能

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

echo "============================================================"
echo "BEV感知模块 - 部署验证脚本"
echo "============================================================"
echo ""

# 检查前置条件
echo "[检查1/5] 检查Docker..."
if ! command -v docker &> /dev/null; then
    echo "  ❌ Docker未安装"
    exit 1
fi
echo "  ✓ Docker已安装"

echo ""
echo "[检查2/5] 检查Autoware镜像..."
if ! docker images --format "{{.Repository}}" | grep -q "autoware"; then
    echo "  ❌ 未找到Autoware Docker镜像"
    exit 1
fi
echo "  ✓ Autoware镜像存在"
docker images --format "    {{.Repository}}:{{.Tag}} - {{.Size}}" | grep autoware

echo ""
echo "[检查3/5] 检查Autoware工作空间..."
if [ ! -d "$HOME/autoware" ]; then
    echo "  ❌ Autoware目录不存在: $HOME/autoware"
    exit 1
fi
echo "  ✓ Autoware目录存在"

echo ""
echo "[检查4/5] 检查项目目录..."
if [ ! -d "$PROJECT_ROOT" ]; then
    echo "  ❌ 项目目录不存在: $PROJECT_ROOT"
    exit 1
fi
echo "  ✓ 项目目录存在: $PROJECT_ROOT"

echo ""
echo "[检查5/5] 检查Autoware地图..."
if [ ! -d "$HOME/autoware_map/Town01" ]; then
    echo "  ⚠ Autoware地图目录不存在: $HOME/autoware_map/Town01"
    echo "    (仿真需要地图，但不影响部署验证)"
else
    echo "  ✓ Autoware地图存在"
fi

echo ""
echo "============================================================"
echo "✅ 前置条件检查通过！"
echo "============================================================"
echo ""
echo "接下来可以执行以下操作："
echo ""
echo "1. 启动Autoware Docker容器："
echo "   $PROJECT_ROOT/scripts/start-autoware-with-bev.sh"
echo ""
echo "2. 在容器内部署BEV模块："
echo "   /autoware-carla-perception-sim/scripts/deploy-in-container.sh"
echo ""
echo "3. (可选) 启动CARLA仿真器（需要大量资源）："
echo "   cd ~/Carla_0.9.16"
echo "   ./CarlaUE4.sh -prefernvidia -quality-level=Low -RenderOffScreen"
echo ""
echo "详细文档请参考："
echo "  - $PROJECT_ROOT/docs/DEPLOYMENT_GUIDE.md"
echo "  - $PROJECT_ROOT/docs/CARLA_AUTOWARE_INTEGRATION.md"
echo ""
