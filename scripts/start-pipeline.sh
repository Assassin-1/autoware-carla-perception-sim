#!/bin/bash
# PointPainting Pipeline 稳定启动脚本
# 逐个启动节点，避免ros2 launch下的循环重启问题

set -e

MODE=${1:-balanced}
echo "=== PointPainting Pipeline 启动 (mode=$MODE) ==="

source /opt/autoware/setup.bash
source /workspace/install/setup.bash

# 1. 先启动不依赖上游的节点
echo "[1/5] 启动 performance_mode_manager..."
ros2 run pointpainting_fusion performance_mode_manager.py \
    --ros-args -p mode:=$MODE &
PID1=$!
sleep 1

echo "[2/5] 启动 output_converter..."
ros2 run pointpainting_fusion output_converter_node.py &
PID2=$!
sleep 1

# 2. 启动语义分割相机
echo "[3/5] 启动 semantic_segmentation..."
ros2 run pointpainting_fusion semantic_segmentation_node.py \
    --ros-args -p fps:=10.0 &
PID3=$!
sleep 2

# 3. 等语义话题就绪
echo "  等待语义分割话题..."
for i in $(seq 1 30); do
    if ros2 topic list 2>/dev/null | grep -q "/perception/semantic_segmentation/image"; then
        echo "  语义分割话题就绪"
        break
    fi
    sleep 2
done

# 4. 启动融合节点
echo "[4/5] 启动 point_painting_fusion..."
ros2 run pointpainting_fusion point_painting_fusion_node.py &
PID4=$!
sleep 1

# 5. 启动验证和可视化节点
echo "[5/5] 启动 semantic_consistency_checker + detection_overlay..."
ros2 run pointpainting_fusion semantic_consistency_checker_node.py &
PID5=$!
ros2 run pointpainting_fusion detection_overlay_node.py &
PID6=$!

echo ""
echo "=== Pipeline 就绪 ==="
echo "  performance_mode_manager:    PID $PID1"
echo "  output_converter:            PID $PID2"
echo "  semantic_segmentation:       PID $PID3"
echo "  point_painting_fusion:       PID $PID4"
echo "  semantic_consistency:        PID $PID5"
echo "  detection_overlay:           PID $PID6"
echo ""
echo "按 Ctrl+C 停止所有节点"

cleanup() {
    echo ""
    echo "正在停止所有节点..."
    kill $PID1 $PID2 $PID3 $PID4 $PID5 $PID6 2>/dev/null
    wait 2>/dev/null
    echo "已停止"
    exit 0
}
trap cleanup INT TERM

# 等待所有后台进程
wait
