#!/bin/bash
# 简单的Autoware启动脚本（不依赖GUI）
# 使用方法: ./scripts/start-autoware-simple.sh

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

echo "============================================================"
echo "启动 Autoware (无GUI版本)"
echo "============================================================"
echo ""

# 检查前提条件
echo "[检查前提条件...]"

# 检查CARLA是否运行
if ! pgrep -f "CarlaUE4" > /dev/null; then
    echo "❌ CARLA未运行！请先在另一个终端启动："
    echo "  cd ~/Carla_0.9.16"
    echo "  ./CarlaUE4.sh -world-port=2000 -prefernvidia -quality-level=Low -RenderOffScreen"
    exit 1
fi
echo "✓ CARLA已运行"

# 检查地图文件
if [ ! -d "$HOME/autoware_map/Town01" ] || [ ! -f "$HOME/autoware_map/Town01/pointcloud_map.pcd" ]; then
    echo "❌ 地图文件不存在: $HOME/autoware_map/Town01"
    exit 1
fi
echo "✓ 地图文件存在"

# 检查数据文件
if [ ! -d "$HOME/autoware_data/lidar_centerpoint" ]; then
    echo "❌ lidar_centerpoint文件不存在，请运行: $PROJECT_ROOT/scripts/deploy-all.sh"
    exit 1
fi
echo "✓ 数据文件存在"

echo ""
echo "============================================================"
echo "所有检查通过！"
echo "============================================================"
echo ""
echo "请按以下步骤操作："
echo ""
echo "=================================="
echo "步骤 1: 启动Autoware容器"
echo "=================================="
echo "cd /home/ryan/autoware-project001"
echo "./start-autoware.sh"
echo ""
echo "=================================="
echo "步骤 2: 在容器内部署BEV模块"
echo "=================================="
echo "/autoware-carla-perception-sim/scripts/deploy-in-container.sh --python-only"
echo ""
echo "=================================="
echo "步骤 3: 配置环境并启动Autoware"
echo "=================================="
echo "cd /workspace"
echo "source /opt/autoware/setup.bash"
echo "source install/setup.bash"
echo "export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/fastdds.xml"
echo ""
echo "ros2 launch autoware_launch e2e_simulator.launch.xml \\"
echo "  map_path:=/autoware_map/Town01 \\"
echo "  vehicle_model:=sample_vehicle \\"
echo "  sensor_model:=carla_sensor_kit \\"
echo "  simulator_type:=carla \\"
echo "  use_e2e_planning:=true \\"
echo "  host:=127.0.0.1 \\"
echo "  port:=2000"
echo ""
echo "=================================="
echo "步骤 4 (可选): 启动BEV感知Pipeline"
echo "=================================="
echo "# 在新的容器终端中:"
echo "cd /workspace"
echo "source /opt/autoware/setup.bash"
echo "source install/setup.bash"
echo "ros2 launch pointpainting_fusion pointpainting_pipeline.launch.py"
echo ""
echo "=================================="
echo "步骤 5 (可选): 启动RViz2"
echo "=================================="
echo "# 在新的容器终端中:"
echo "cd /workspace"
echo "source /opt/autoware/setup.bash"
echo "source install/setup.bash"
echo "rviz2 -d /opt/autoware/share/autoware_launch/rviz/autoware.rviz"
echo ""
