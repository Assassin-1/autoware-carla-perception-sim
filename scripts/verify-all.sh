#!/bin/bash
# PointPainting 感知系统 — 完整验证脚本
# 用法: bash /workspace/scripts/verify-all.sh
#
# 验证顺序:
#   1. 环境检查
#   2. 时间对齐 (帧间时间差)
#   3. CenterPoint 检测器
#   4. 3D 检测评估
#   5. 语义增强分析

set -e

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

pass() { echo -e "${GREEN}  ✓ $1${NC}"; }
fail() { echo -e "${RED}  ✗ $1${NC}"; }
warn() { echo -e "${YELLOW}  ⚠ $1${NC}"; }

echo "================================================================"
echo "  PointPainting 感知系统 — 完整验证"
echo "================================================================"
echo ""

# ── 1. 环境检查 ──
echo "━━━ [1/4] 环境检查 ━━━"

# ROS2
if source /opt/ros/humble/setup.bash 2>/dev/null && ros2 node list &>/dev/null; then
    nodes=$(ros2 node list 2>/dev/null | wc -l)
    pass "ROS2 运行中 (${nodes} 节点)"
else
    fail "ROS2 不可用 — 请确认在容器内运行且已 source setup.bash"
    exit 1
fi

# 检测话题
DET_TOPICS=$(ros2 topic list 2>/dev/null | grep "/perception/object_recognition/detection/" | grep "/objects" | grep -v validation | tr '\n' ' ')
if [ -n "$DET_TOPICS" ]; then
    pass "检测话题: ${DET_TOPICS}"
else
    warn "无检测话题 — 启动 E2E 后重试"
fi

# CARLA
if timeout 5 python3 -c "import carla; c=carla.Client('localhost',2000); c.set_timeout(3); c.get_world()" 2>/dev/null; then
    pass "CARLA 连接正常"
else
    warn "CARLA 不可用 — 3D评估和语义相机验证将跳过"
fi

# 点云
if ros2 topic list 2>/dev/null | grep -q "/sensing/lidar/"; then
    pass "LiDAR 话题存在"
else
    warn "LiDAR 话题不存在 — 检查 carla_interface"
fi

echo ""

# ── 2. 时间对齐验证 ──
echo "━━━ [2/4] 多传感器时间对齐 ━━━"

if ros2 topic list 2>/dev/null | grep -q "/sensing/camera/CAM_FRONT/image_raw"; then
    # 快照采样
    echo "  采集3帧时间差样本..."
    python3 -c '
import rclpy, time
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2

class QuickSample(Node):
    def __init__(self):
        super().__init__("quick_sample")
        self.cam_ts = {}
        self.seg_ts = {}
        self.pcd_ts = None
        self.create_subscription(Image, "/sensing/camera/CAM_FRONT/image_raw", lambda m: self.cam_ts.update({"FRONT": m.header.stamp}), 1)
        self.create_subscription(Image, "/perception/semantic_segmentation/FRONT/image", lambda m: self.seg_ts.update({"FRONT": m.header.stamp}), 1)
        self.create_subscription(PointCloud2, "/sensing/lidar/concatenated/pointcloud", lambda m: self.__setattr__("pcd_ts", m.header.stamp) or True, 1)

rclpy.init()
node = QuickSample()
for _ in range(30):
    rclpy.spin_once(node, timeout_sec=0.2)
    if node.cam_ts and node.seg_ts and node.pcd_ts:
        cam_sec = node.cam_ts["FRONT"].sec + node.cam_ts["FRONT"].nanosec*1e-9
        seg_sec = node.seg_ts["FRONT"].sec + node.seg_ts["FRONT"].nanosec*1e-9
        pcd_sec = node.pcd_ts.sec + node.pcd_ts.nanosec*1e-9
        seg_diff = abs(seg_sec - cam_sec) * 1000
        pcd_diff = abs(pcd_sec - cam_sec) * 1000
        print(f"  帧间时间差: seg_vs_cam={seg_diff:.1f}ms, pcd_vs_cam={pcd_diff:.1f}ms")
        if seg_diff < 10 and pcd_diff < 15:
            print("  ✓ 时间对齐精度达标（seg<10ms, pcd<15ms）")
        else:
            print("  ⚠ 时间差偏大，请检查仿真模式")
        break
else:
    print("  ⚠ 超时未收到数据，请确认语义相机和LiDAR正在发布")
node.destroy_node()
rclpy.shutdown()
' 2>&1 || warn "时间对齐采样失败（可能需要手动运行 save_by_direction.py）"
else
    warn "相机话题不存在，跳过"
fi

echo ""

# ── 3. CenterPoint 检测器验证 ──
echo "━━━ [3/4] CenterPoint 检测器 ━━━"

if [ -f "$(dirname "$0")/verify-centerpoint.sh" ]; then
    bash "$(dirname "$0")/verify-centerpoint.sh"
else
    warn "verify-centerpoint.sh 未找到"
fi

echo ""

# ── 4. 语义增强分析 ──
echo "━━━ [4/4] PointPainting 语义增强 ━━━"

SEM_TOPIC="/perception/object_recognition/detection/painted_objects"
if ros2 topic list 2>/dev/null | grep -q "$SEM_TOPIC"; then
    echo "  采样语义调整后的检测置信度..."
    timeout 10 ros2 topic echo --once "$SEM_TOPIC" 2>/dev/null | grep -E "probability|label" | head -20 || warn "无数据"
    pass "语义一致性检查器发布中"
else
    warn "painted_objects 话题不存在 — 启动 start-pipeline.sh 后重试"
fi

echo ""
echo "================================================================"
echo "  验证完成"
echo "================================================================"
echo ""
echo "  详细原理请参考: docs/VERIFICATION.md"
echo "  改进记录: 改进.md"
echo ""
