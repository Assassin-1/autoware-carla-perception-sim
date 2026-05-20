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

echo "[0/7] 安装Python依赖..."
pip3 install shapely 2>/dev/null && echo "  ✓ shapely已安装 (精确多边形IoU)" || echo "  ⚠ shapely安装跳过 (已安装或网络不可用)"
echo ""

echo "[1/7] 创建必要的符号链接..."
# 创建/root/autoware_data -> /autoware_data的符号链接
ln -sf /autoware_data /root/autoware_data
echo "  ✓ /root/autoware_data -> /autoware_data"

# 验证
echo "  验证autoware_data:"
ls -la /root/autoware_data/ 2>/dev/null || echo "    (autoware_data is empty)"
echo "  ✓ 完成"

echo ""
echo "[2/7] 加载Autoware环境..."
source install/setup.bash 2>/dev/null || echo "  (install/setup.bash not found yet)"
echo "  ✓ 完成"

echo ""
echo "[3/7] 配置git安全目录..."
git config --global --add safe.directory /workspace 2>/dev/null || true
echo "  ✓ 完成"

echo ""
echo "[4/7] 链接BEV感知模块..."
cd /workspace/src

# 删除旧链接
rm -f pointpainting_fusion carla_sensor_extension 2>/dev/null || true

# 创建新链接
ln -sf /autoware-carla-perception-sim/src/pointpainting_fusion .
ln -sf /autoware-carla-perception-sim/src/carla_sensor_extension .

echo "  ✓ 链接创建成功:"
ls -la pointpainting_* carla_* 2>/dev/null || true
echo ""

echo "[5/7] 检查colcon包..."
cd /workspace
echo "  找到以下包:"
colcon list | grep -E "pointpainting_|carla_sensor" 2>/dev/null || true
echo "  ✓ 完成"

echo ""
echo "[6/7] 编译BEV感知模块..."
echo ""

if [ "$PYTHON_ONLY" = true ]; then
    echo "  模式: Python-only (只编译 pointpainting_fusion)"
    echo "  正在编译，这可能需要几分钟..."
    echo ""

    colcon build --packages-select \
        pointpainting_fusion \
        --symlink-install \
        --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1
else
    echo "  模式: 完整编译"
    echo "  注意: carla_sensor_extension 需要C++编译"
    echo "  如果遇到问题，请使用 --python-only 参数"
    echo ""
    echo "  正在编译，这可能需要几分钟..."
    echo ""

    colcon build --packages-select \
        pointpainting_fusion \
        carla_sensor_extension \
        --symlink-install \
        --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1
fi

echo ""
echo "  ✓ 编译完成"

echo ""
echo "[7/7] 重新加载环境..."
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
echo "  ros2 pkg list | grep pointpainting_"
echo ""
echo "  # 验证autoware_data"
echo "  ls -la /root/autoware_data/"
echo "  ls -la /autoware_map/"
echo ""
echo "  # 启动性能模式管理器"
echo "  ros2 run pointpainting_fusion performance_mode_manager.py --ros-args -p mode:=balanced"
echo ""
if [ "$PYTHON_ONLY" = true ]; then
    echo "注意: 使用了--python-only模式，C++包(carla_sensor_extension)未编译"
    echo "如需完整功能，请重新运行不使用--python-only参数"
    echo ""
fi
echo "详细使用说明请参考: /autoware-carla-perception-sim/docs/DEPLOYMENT_GUIDE.md"
echo ""
