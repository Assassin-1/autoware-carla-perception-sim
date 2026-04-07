#!/bin/bash
# 在Autoware Docker容器内部署BEV感知模块
# 使用方法:
#   /autoware-carla-perception-sim/scripts/deploy-in-container.sh [--python-only]
#
# 参数:
#   --python-only    只编译Python包，跳过C++包（推荐首次部署）

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 解析参数
PYTHON_ONLY=false
while [[ $# -gt 0 ]]; do
    case $1 in
        --python-only)
            PYTHON_ONLY=true
            shift
            ;;
        *)
            echo "未知参数: $1"
            echo "使用方法: $0 [--python-only]"
            exit 1
            ;;
    esac
done

echo "============================================================"
echo "BEV感知模块 - 容器内部署脚本"
echo "============================================================"
if [ "$PYTHON_ONLY" = true ]; then
    echo "模式: Python-only (跳过C++包)"
else
    echo "模式: 完整编译 (包含C++包)"
fi
echo "============================================================"
echo ""

# 检查是否在/workspace目录
if [ ! -d "/workspace" ]; then
    echo "❌ 错误: 请在Autoware Docker容器内运行此脚本"
    exit 1
fi

# 检查项目目录
if [ ! -d "/autoware-carla-perception-sim" ]; then
    echo "❌ 错误: 项目目录不存在: /autoware-carla-perception-sim"
    echo "请确保启动容器时添加了 -v /home/ryan/autoware-carla-perception-sim:/autoware-carla-perception-sim:rw"
    exit 1
fi

cd /workspace

echo "[1/6] 加载Autoware环境..."
source install/setup.bash
echo "  ✓ 完成"

echo ""
echo "[2/6] 配置git安全目录..."
git config --global --add safe.directory /workspace 2>/dev/null || true
echo "  ✓ 完成"

echo ""
echo "[3/6] 链接BEV感知模块..."
cd /workspace/src

# 删除旧链接
rm -f bev_perception_fusion bev_perception_gui carla_sensor_extension bev_perception_rviz

# 创建新链接
ln -sf /autoware-carla-perception-sim/src/bev_perception_fusion .
ln -sf /autoware-carla-perception-sim/src/bev_perception_gui .
ln -sf /autoware-carla-perception-sim/src/carla_sensor_extension .
ln -sf /autoware-carla-perception-sim/src/bev_perception_rviz .

echo "  ✓ 链接创建成功:"
ls -la bev_* carla_*
echo ""

echo "[4/6] 检查colcon包..."
cd /workspace
echo "  找到以下包:"
colcon list | grep -E "bev_|carla_sensor" || true
echo "  ✓ 完成"

echo ""
echo "[5/6] 编译BEV感知模块..."
echo ""

if [ "$PYTHON_ONLY" = true ]; then
    echo "  模式: Python-only (只编译 bev_perception_fusion 和 bev_perception_gui)"
    echo "  正在编译，这可能需要几分钟..."
    echo ""

    colcon build --packages-select \
        bev_perception_fusion \
        bev_perception_gui \
        --symlink-install \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
else
    echo "  模式: 完整编译"
    echo "  注意: carla_sensor_extension 和 bev_perception_rviz 需要C++编译"
    echo "  如果遇到问题，请使用 --python-only 参数"
    echo ""
    echo "  正在编译，这可能需要几分钟..."
    echo ""

    colcon build --packages-select \
        bev_perception_fusion \
        carla_sensor_extension \
        bev_perception_gui \
        bev_perception_rviz \
        --symlink-install \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
fi

echo ""
echo "  ✓ 编译完成"

echo ""
echo "[6/6] 重新加载环境..."
source install/setup.bash
echo "  ✓ 完成"

echo ""
echo "============================================================"
echo "✅ BEV感知模块部署成功！"
echo "============================================================"
echo ""
echo "接下来可以运行以下命令验证:"
echo ""
echo "  # 检查ROS 2包"
echo "  ros2 pkg list | grep bev_"
echo ""
echo "  # 启动性能模式管理器"
echo "  ros2 run bev_perception_fusion performance_mode_manager.py --ros-args -p mode:=balanced"
echo ""
echo "  # 启动PyQt GUI"
echo "  ros2 run bev_perception_gui run_gui.py"
echo ""
if [ "$PYTHON_ONLY" = true ]; then
    echo "注意: 使用了--python-only模式，C++包(carla_sensor_extension, bev_perception_rviz)未编译"
    echo "如需完整功能，请重新运行不使用--python-only参数"
    echo ""
fi
echo "详细使用说明请参考: /autoware-carla-perception-sim/docs/DEPLOYMENT_GUIDE.md"
echo ""
