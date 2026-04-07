#!/bin/bash
# 轻量级Docker容器测试脚本
# 验证容器启动、项目挂载、链接创建等基本功能

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

echo "============================================================"
echo "BEV感知模块 - Docker容器轻量级测试"
echo "============================================================"
echo ""

# 设置X11授权
xhost +local:docker > /dev/null 2>&1

# 创建测试脚本
TEST_SCRIPT=$(mktemp /tmp/test-bev-deployment.XXXXXX.sh)
cat > "$TEST_SCRIPT" << 'EOF'
#!/bin/bash
echo "============================================================"
echo "容器内测试开始"
echo "============================================================"
echo ""

# 测试1: 检查项目挂载
echo "[测试1/5] 检查项目目录..."
if [ ! -d "/autoware-carla-perception-sim" ]; then
    echo "  ❌ 项目目录未挂载"
    exit 1
fi
echo "  ✓ 项目目录已挂载: /autoware-carla-perception-sim"
ls -la /autoware-carla-perception-sim/ | head -10

echo ""
echo "[测试2/5] 检查Autoware工作空间..."
if [ ! -d "/workspace/src" ]; then
    echo "  ❌ Autoware工作空间异常"
    exit 1
fi
echo "  ✓ Autoware工作空间正常"

echo ""
echo "[测试3/5] 创建符号链接..."
cd /workspace/src
rm -f bev_perception_fusion bev_perception_gui carla_sensor_extension bev_perception_rviz
ln -sf /autoware-carla-perception-sim/src/bev_perception_fusion .
ln -sf /autoware-carla-perception-sim/src/bev_perception_gui .
ln -sf /autoware-carla-perception-sim/src/carla_sensor_extension .
ln -sf /autoware-carla-perception-sim/src/bev_perception_rviz .
echo "  ✓ 符号链接创建成功"
ls -la bev_* carla_*

echo ""
echo "[测试4/5] 检查package.xml..."
for pkg in bev_perception_fusion bev_perception_gui carla_sensor_extension bev_perception_rviz; do
    if [ -f "/workspace/src/$pkg/package.xml" ]; then
        echo "  ✓ $pkg/package.xml 存在"
    else
        echo "  ❌ $pkg/package.xml 不存在"
        exit 1
    fi
done

echo ""
echo "[测试5/5] 检查colcon能否识别包..."
cd /workspace
source install/setup.bash 2>/dev/null || true
echo "  ✓ colcon环境已准备"
echo ""
echo "  可识别的包列表（包含bev_/carla_）:"
colcon list 2>/dev/null | grep -E "bev_|carla_sensor" || echo "    (首次编译前可能无法识别)"

echo ""
echo "============================================================"
echo "✅ 容器内测试全部通过！"
echo "============================================================"
echo ""
echo "下一步：执行完整编译和部署"
echo "  /autoware-carla-perception-sim/scripts/deploy-in-container.sh"
echo ""
EOF

chmod +x "$TEST_SCRIPT"

# 复制测试脚本到项目目录，方便容器内访问
cp "$TEST_SCRIPT" "$PROJECT_ROOT/test-in-container.sh"
chmod +x "$PROJECT_ROOT/test-in-container.sh"

echo "启动Docker容器进行测试..."
echo "============================================================"
echo ""

cd "$HOME/autoware"

# 启动容器并执行测试
sudo docker run -it --rm \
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
    /autoware-carla-perception-sim/test-in-container.sh

# 清理
rm -f "$TEST_SCRIPT"
rm -f "$PROJECT_ROOT/test-in-container.sh"

echo ""
echo "============================================================"
echo "测试完成！"
echo "============================================================"
