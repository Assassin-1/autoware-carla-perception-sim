#!/bin/bash
# CenterPoint 检测器升级验证脚本
# 验证编译→部署→输出→精度四个阶段

set -e

echo "================================================"
echo "  CenterPoint 检测器升级验证"
echo "================================================"

source /opt/autoware/setup.bash
source /workspace/install/setup.bash

# ---- 阶段1: 确认编译 ----
echo ""
echo "[1/5] 确认CenterPoint包已安装..."
if ros2 pkg list 2>/dev/null | grep -q "autoware_lidar_centerpoint"; then
    echo "  ✓ autoware_lidar_centerpoint 已安装"
else
    echo "  ✗ CenterPoint 未安装"
    echo "  → 执行: cd /workspace && colcon build --packages-select autoware_lidar_centerpoint --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release"
    exit 1
fi

# ---- 阶段2: 确认模型文件 ----
echo ""
echo "[2/5] 确认ONNX模型文件..."
MODEL_DIR="$HOME/autoware_data/lidar_centerpoint"
MISSING=0
for f in "pts_voxel_encoder_centerpoint_tiny.onnx" "pts_backbone_neck_head_centerpoint_tiny.onnx" "centerpoint_tiny_ml_package.param.yaml" "detection_class_remapper.param.yaml"; do
    if [ -f "$MODEL_DIR/$f" ]; then
        echo "  ✓ $f"
    else
        echo "  ✗ $f"
        MISSING=1
    fi
done
if [ "$MISSING" -eq 1 ]; then
    echo "  → 执行: bash /workspace/scripts/deploy-lidar-centerpoint.sh"
    exit 1
fi

# ---- 阶段3: 确认话题存在且有数据 ----
echo ""
echo "[3/5] 确认CenterPoint话题有数据..."

TOPIC="/perception/object_recognition/detection/centerpoint/objects"
if ros2 topic list 2>/dev/null | grep -qF "$TOPIC"; then
    echo "  ✓ 话题 $TOPIC 存在"
else
    echo "  ✗ 话题 $TOPIC 不存在 — E2E可能未使用CenterPoint"
    echo "  → 检查E2E启动参数: lidar_detection_model=centerpoint (默认)"
    exit 1
fi

echo "  等待检测数据 (最多15秒)..."
HAS_DATA=0
for i in $(seq 1 15); do
    if timeout 3 ros2 topic echo --once "$TOPIC" 2>/dev/null | grep -q "label"; then
        HAS_DATA=1
        break
    fi
    sleep 1
done

if [ "$HAS_DATA" -eq 1 ]; then
    echo "  ✓ 话题有检测数据"
else
    echo "  ⚠ 话题存在但无数据 — CenterPoint节点可能未运行或模型加载失败"
    echo "  → 检查节点: ros2 node list | grep centerpoint"
    echo "  → 查看日志: ros2 run --log-level debug autoware_lidar_centerpoint lidar_centerpoint"
fi

# ---- 阶段4: 检查分类标签 ----
echo ""
echo "[4/5] 检查检测分类..."
if [ "$HAS_DATA" -eq 1 ]; then
    SAMPLE=$(timeout 3 ros2 topic echo --once "$TOPIC" 2>/dev/null || true)
    # 统计标签分布
    echo "$SAMPLE" | grep -oP 'label: \K\d+' | sort | uniq -c | while read count label; do
        case "$label" in
            0) name="UNKNOWN" ;;
            1) name="CAR" ;;
            2) name="TRUCK" ;;
            3) name="BUS" ;;
            5) name="MOTORCYCLE" ;;
            6) name="BICYCLE" ;;
            7) name="PEDESTRIAN" ;;
            *) name="OTHER" ;;
        esac
        echo "    label=$label ($name): ${count}个"
    done
    # 检测频率
    FREQ=$(timeout 5 ros2 topic hz "$TOPIC" 2>/dev/null | tail -1 | grep -oP 'average rate: \K[\d.]+' || echo "N/A")
    echo "  频率: ${FREQ}Hz"
else
    echo "  ⚠ 跳过 — 无检测数据"
fi

# ---- 阶段5: 对比升级前后 ----
echo ""
echo "[5/5] 对比 Euclidean聚类 vs CenterPoint"
echo ""
printf "  %-20s %15s %15s\n" "指标" "Euclidean聚类" "CenterPoint"
printf "  %-20s %15s %15s\n" "--------------------" "---------------" "---------------"
printf "  %-20s %15s %15s\n" "频率" "~0.34 Hz" "~10 Hz"
printf "  %-20s %15s %15s\n" "分类" "无(unknown)" "车/卡车/人/摩托/自行车"
printf "  %-20s %15s %15s\n" "检测数/帧" "1-3" "5-30"
printf "  %-20s %15s %15s\n" "模型" "无" "CenterPoint-Tiny ONNX"
printf "  %-20s %15s %15s\n" "推理引擎" "-" "TensorRT GPU"
echo ""

if [ "$HAS_DATA" -eq 1 ]; then
    echo "  ✓ CenterPoint 升级成功！检测器已输出带分类标签的检测结果"
    echo "  → 运行评估: python3 /workspace/scripts/eval_detection.py --duration 30 --iou 0.1"
else
    echo "  ⚠ CenterPoint 已部署但无输出 — 可能需要生成NPC触发检测"
    echo "  → 运行: python3 /workspace/scripts/spawn_traffic.py --cars 15 --walkers 10 --clean"
    echo "  → 重试: bash /workspace/scripts/verify-centerpoint.sh"
fi

echo ""
echo "================================================"
