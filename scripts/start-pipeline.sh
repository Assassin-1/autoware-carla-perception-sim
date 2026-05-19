#!/bin/bash
# PointPainting Pipeline 稳定启动脚本 v2
# - 逐个启动节点，按依赖顺序
# - 等待上游话题就绪后再启下游
# - 监控节点存活状态，异常退出时自动重启
# - Ctrl+C 统一清理
#
# 用法:
#   bash start-pipeline.sh [balanced|accuracy|speed]

set -e

MODE=${1:-balanced}
MAX_RESTARTS=5

echo "=== PointPainting Pipeline v2 (mode=$MODE) ==="

source /opt/autoware/setup.bash
source /workspace/install/setup.bash

# 存储PID->名称映射
declare -A PID_NAMES
declare -A PID_RESTARTS
ALL_PIDS=()

launch_node() {
    local name="$1"
    local executable="$2"
    shift 2
    local restarts=0

    echo "[启动] $name..."
    ros2 run pointpainting_fusion "$executable" "$@" &
    local pid=$!
    PID_NAMES[$pid]="$name"
    PID_RESTARTS[$pid]=0
    ALL_PIDS+=($pid)
    echo "  PID=$pid"
}

# ---- 阶段1: 独立节点（不依赖任何上游） ----
echo ""
echo "--- 阶段1: 独立节点 ---"
launch_node "performance_mode_manager" "performance_mode_manager.py" \
    --ros-args -p mode:=$MODE
sleep 1

launch_node "output_converter" "output_converter_node.py"
sleep 1

# ---- 阶段2: 语义分割相机（依赖CARLA+ego车辆） ----
echo ""
echo "--- 阶段2: 语义分割相机 ---"
launch_node "semantic_segmentation" "semantic_segmentation_node.py" \
    --ros-args -p fps:=10.0
sleep 2

# 等待语义话题就绪（最多60秒）
echo -n "  等待语义分割话题..."
TOPIC_READY=0
for i in $(seq 1 30); do
    if ros2 topic list 2>/dev/null | grep -q "/perception/semantic_segmentation"; then
        echo " ✓ (${i}x2秒)"
        TOPIC_READY=1
        break
    fi
    sleep 2
    echo -n "."
done
if [ "$TOPIC_READY" -eq 0 ]; then
    echo " ⚠ 超时！语义话题未就绪，下游节点可能无数据"
fi

# ---- 阶段3: 融合节点（依赖语义+LiDAR） ----
echo ""
echo "--- 阶段3: PointPainting融合 ---"
# 等待LiDAR话题
echo -n "  等待LiDAR话题..."
for i in $(seq 1 15); do
    if ros2 topic list 2>/dev/null | grep -q "/sensing/lidar/concatenated/pointcloud"; then
        echo " ✓"
        break
    fi
    sleep 2
done

launch_node "point_painting_fusion" "point_painting_fusion_node.py"
sleep 1

# 等待painted点云话题
echo -n "  等待painted_pointcloud话题..."
for i in $(seq 1 15); do
    if ros2 topic list 2>/dev/null | grep -q "/perception/pointpainting/painted_pointcloud"; then
        echo " ✓"
        break
    fi
    sleep 2
    echo -n "."
done

# ---- 阶段4: 验证+可视化节点（依赖检测+painted点云） ----
echo ""
echo "--- 阶段4: 验证+可视化 ---"
launch_node "semantic_consistency_checker" "semantic_consistency_checker_node.py"
sleep 0.5
launch_node "detection_overlay" "detection_overlay_node.py"

# ---- 状态汇总 ----
echo ""
echo "================================================"
echo "  Pipeline 就绪 — 6节点运行中"
echo "================================================"
for pid in "${ALL_PIDS[@]}"; do
    name="${PID_NAMES[$pid]}"
    if kill -0 $pid 2>/dev/null; then
        echo "  ✓ $name (PID=$pid)"
    else
        echo "  ✗ $name (PID=$pid) — 已退出!"
    fi
done
echo "================================================"
echo ""
echo "按 Ctrl+C 停止所有节点"
echo ""

# ---- 清理函数 ----
cleanup() {
    echo ""
    echo "正在停止所有节点..."
    for pid in "${ALL_PIDS[@]}"; do
        kill $pid 2>/dev/null || true
    done
    # 再等1秒后强杀
    sleep 1
    for pid in "${ALL_PIDS[@]}"; do
        kill -9 $pid 2>/dev/null || true
    done
    echo "已停止"
    exit 0
}
trap cleanup INT TERM

# ---- 主循环: 监控节点存活 ----
while true; do
    sleep 5
    for pid in "${ALL_PIDS[@]}"; do
        if ! kill -0 $pid 2>/dev/null; then
            name="${PID_NAMES[$pid]}"
            restarts="${PID_RESTARTS[$pid]:-0}"
            if [ "$restarts" -lt "$MAX_RESTARTS" ]; then
                echo "[!] $name (PID=$pid) 已退出，重启中 (${restarts}/${MAX_RESTARTS})..."
                ((restarts++))
                PID_RESTARTS[$pid]=$restarts
                # 重新启动（仅限简单节点，语义节点需要特殊处理）
                case "$name" in
                    semantic_segmentation)
                        ros2 run pointpainting_fusion semantic_segmentation_node.py \
                            --ros-args -p fps:=10.0 &
                        ;;
                    performance_mode_manager)
                        ros2 run pointpainting_fusion performance_mode_manager.py \
                            --ros-args -p mode:=$MODE &
                        ;;
                    output_converter)
                        ros2 run pointpainting_fusion output_converter_node.py &
                        ;;
                    point_painting_fusion)
                        ros2 run pointpainting_fusion point_painting_fusion_node.py &
                        ;;
                    semantic_consistency_checker)
                        ros2 run pointpainting_fusion semantic_consistency_checker_node.py &
                        ;;
                    detection_overlay)
                        ros2 run pointpainting_fusion detection_overlay_node.py &
                        ;;
                esac
                new_pid=$!
                # 替换旧PID
                for i in "${!ALL_PIDS[@]}"; do
                    if [ "${ALL_PIDS[$i]}" = "$pid" ]; then
                        ALL_PIDS[$i]=$new_pid
                        break
                    fi
                done
                PID_NAMES[$new_pid]="$name"
                PID_RESTARTS[$new_pid]=$restarts
                unset PID_NAMES[$pid]
                unset PID_RESTARTS[$pid]
                echo "  新PID=$new_pid"
            else
                echo "[✗] $name 已重启${MAX_RESTARTS}次，放弃重启"
            fi
        fi
    done
done
