# PointPainting 感知系统验证方法

## 一、验证框架概述

本系统围绕 PointPainting（LiDAR ↔ 语义分割融合）算法搭建，包含三个核心验证维度：

| 维度 | 验证内容 | 工具 |
|------|---------|------|
| **时间对齐** | 多传感器帧间时间差测量 | `save_by_direction.py`（帧间差日志） |
| **检测器升级** | CenterPoint TRT 部署与运行状态 | `verify-centerpoint.sh`（5步自动检查） |
| **检测精度** | 3D检测 vs CARLA 真值 | `eval_detection.py`（Precision/Recall/F1/IoU） |
| **语义增强** | PointPainting 远程稀疏目标增益 | `semantic_consistency_checker`（距离分层统计） |

一键验证：

```bash
bash /workspace/scripts/verify-all.sh
```

## 二、多传感器时间对齐验证

### 2.1 原理

CARLA 异步仿真模式下，RGB相机、语义分割相机、LiDAR 的数据到达 ROS 2 话题的时间不同步。通过分析同一帧内各话题的 `header.stamp` 差异，可评估软同步的可行性。

### 2.2 方法

```
CARLA 仿真时钟
  ├── snapshot.timestamp (CARLA Server 统一时钟)
  │     ├── RGB Camera: image.timestamp → header.stamp
  │     ├── Semantic Camera: image.timestamp → header.stamp
  │     └── LiDAR: snapshot.timestamp → carla_interface → header.stamp
  │
  └── save_by_direction.py: 提取6路相机+语义+LiDAR的header.stamp进行比对
```

运行：

```bash
# 终端1
python3 /workspace/scripts/spawn_semantic_camera_ros.py --fps 10
# 终端2
python3 /workspace/scripts/save_by_direction.py
# 每次按 Enter 保存帧 → 观察日志中的时间差输出
```

### 2.3 预期结果

| 指标 | 典型值 | 计算方式 |
|------|--------|---------|
| seg vs 同方向相机 | <5ms | `abs(seg_ts - cam_ts) × 1000` |
| LiDAR vs FRONT相机 | <10ms | `abs(pcd_ts - cam_FRONT_ts) × 1000` |
| 6路相机间 | <5ms | `abs(cam_{dir}_ts - cam_FRONT_ts) × 1000` |

### 2.4 结论

实测帧间误差在 10ms 以内，通过 ROS 2 `header.stamp` 进行时间戳软同步可行，无需硬件同步触发。

## 三、CenterPoint 检测器验证

### 3.1 原理

从 Euclidean 聚类（无 ML 模型）升级到 CenterPoint（深度学习 3D 检测器），需验证：
- TensorRT 引擎构建成功
- ONNX 模型加载正常
- 节点运行并发布检测结果
- 检测包含类别标签（而不仅是 "unknown"）

### 3.2 方法

```bash
bash /workspace/scripts/verify-centerpoint.sh
```

5 个检查步聚：

1. **包安装** — 确认 `autoware_lidar_centerpoint` 已安装
2. **模型文件** — 确认 ONNX + engine 文件存在
3. **话题数据** — 检查 `/perception/object_recognition/detection/centerpoint/objects` 有发布者
4. **检测分类** — 抽样检测结果，检查类别标签分布
5. **对比** — 输出 Euclidean vs CenterPoint 指标对比表

### 3.3 预期结果

| 指标 | Euclidean 聚类 | CenterPoint |
|------|---------------|-------------|
| 频率 | ~0.34 Hz | ~10 Hz |
| 分类 | 无 (unknown) | 车/卡车/人/摩托/自行车 |
| 检测数/帧 | 1-3 | 5-30 |
| 模型 | 无 | CenterPoint-Tiny ONNX |
| 推理引擎 | - | TensorRT GPU |

### 3.4 前置条件

- E2E 仿真运行中 + ego 车辆已生成
- NPC 交通参与者已生成：`python3 /workspace/scripts/spawn_traffic.py --cars 15 --walkers 10 --clean`
- GPU 显存充足（禁用 traffic_light TRT 节点以节省 ~3GB）

## 四、3D 检测精度评估

### 4.1 原理

订阅任意检测话题，与 CARLA 真值（Ground Truth）进行帧级匹配，计算标准化检测评估指标。

核心流程：

```
CARLA World Actors
  ├── 过滤: role_name 非空的 traffic 车辆 + 行人 → GT 真值列表
  │
  ├── ROS 2 检测话题 (自动发现)
  │     ├── /perception/.../detection/centerpoint/objects
  │     ├── /perception/.../detection/clustering/objects
  │     └── /perception/.../detection/painted_objects
  │
  ├── 坐标变换: base_link → world (via ego 车辆位姿)
  │
  └── 匹配: Polygon IoU (shapely) 或 中心距离 fallback (2m 半径)
       ↓
     Precision / Recall / F1 / IoU
```

### 4.2 方法

```bash
# 1. 生成 NPC（评估目标）
python3 /workspace/scripts/spawn_traffic.py --cars 15 --walkers 10 --clean

# 2. 运行评估
python3 /workspace/scripts/eval_detection.py --duration 30 --output /workspace/eval_report.json
```

参数：

| 参数 | 默认 | 说明 |
|------|------|------|
| `--duration` | 30 | 评估持续秒数 |
| `--output` | eval_report.json | JSON 报告路径 |
| `--iou-threshold` | 0.1 | BEV 匹配阈值（中心距离法下 ≈2m 半径） |

### 4.3 指标

| 指标 | 公式 | 说明 |
|------|------|------|
| Precision | TP / (TP + FP) | 检测结果中正确匹配的比例 |
| Recall | TP / (TP + FN) | 真值中被成功检测的比例 |
| F1 | 2 × P × R / (P + R) | 综合指标 |
| IoU (匹配) | 检测框 ∩ GT框 / 检测框 ∪ GT框 | BEV 平面交并比 |

### 4.4 诊断输出

每 5 帧输出 TF 变换诊断：
- 检测坐标 (base_link → world)
- 最近 GT 距离
- TF 可用状态

### 4.5 前置条件

- CARLA 仿真运行中
- E2E 管道正常发布检测结果
- NPC 已生成（需要 >0 个交通参与者才能有匹配）

## 五、PointPainting 语义增强验证

### 5.1 原理

PointPainting 论文核心论点：语义分割信息对小目标和远距离稀疏点云目标的检测增益最为显著。

机制：
1. 6路语义分割相机将 CARLA 语义标签投影到 LiDAR 点云
2. 每个 LiDAR 点获得 `semantic_tag`（CARLA 原始标签）和 `semantic_class`（Autoware 分类）
3. 语义一致性检查器统计每个检测框内的语义分布
4. 若主导语义类别与检测类别一致 → 提升置信度
5. 若主导语义类别冲突 → 降低置信度

### 5.2 远程稀疏目标增益验证

距离分层统计（`semantic_consistency_checker_node.py`）每10帧自动输出：

```
距离范围       检测数   ↑boost  ↓penalty   ─未变   ×无点   平均点数    平均Δ
────────────────────────────────────────────────────────────────────
0-20m           12       8         0        4       0       89.3   +0.045
20-40m           7       4         1        2       0       35.7   +0.021
40-60m           3       3         0        0       0       18.2   +0.050
★ PointPainting增益验证: 远程(40-60m) boost率=100% > 中程(20-40m) boost率=57%
```

**预期观察**：
- 远程目标的平均 LiDAR 点数显著少于中近程
- 远程目标中语义一致的 boost 率更高（点数少但语义分布集中）
- 语义增强为仅依赖几何特征的 3D 检测器提供了正交的类别确认信号

### 5.3 逐目标诊断

对 40m 之外且框内 ≤40 个语义点的远程稀疏目标，逐条输出：

```
↑ 远程稀疏: dist=52.3m, painted_pts=18, dominant_class=1 ratio=83.3%,
  det_label=1, det_conf=0.48→0.53
```

关键字段：

| 字段 | 含义 |
|------|------|
| `dist` | 检测框中心到 ego 车辆的距离 (m) |
| `painted_pts` | 框内携带语义标签的点数 |
| `dominant_class` | 框内主导语义类别 |
| `ratio` | 主导类别占框内总语义点的比例 |
| `det_conf` | 置信度调整前 → 调整后 |

### 5.4 验证场景设计

为充分验证语义增强效果，应构造以下场景：

| 场景 | NPC 密度 | 期望结果 |
|------|---------|---------|
| **高密度近程** | 15辆车+10行人，集中在20m内 | 点数充足，boost/penalty 均低（检测本身已准） |
| **高密度远程** | 同上，分布在40-60m | boost 率高，语义为稀疏点云提供额外确认 |
| **小目标混合** | 含摩托车/自行车（分类易混淆） | 语义可区分摩托车(标签5)和自行车(标签6) |

## 六、一键验证脚本

```bash
#!/bin/bash
# scripts/verify-all.sh — 完整验证流程
echo "=== PointPainting 感知系统验证 ==="

echo "[1/4] 多传感器时间对齐..."
python3 /workspace/scripts/save_by_direction.py &
PID=$!
sleep 15
kill $PID 2>/dev/null

echo "[2/4] CenterPoint 检测器..."
bash /workspace/scripts/verify-centerpoint.sh

echo "[3/4] 3D 检测精度评估..."
python3 /workspace/scripts/eval_detection.py --duration 30

echo "[4/4] 语义增强分析..."
grep -E '↑|↓|★' /tmp/semantic_diag.log 2>/dev/null || echo "  等待语义一致性检查器输出..."

echo "=== 验证完成 ==="
```

## 七、前置条件总览

| 组件 | 状态要求 |
|------|---------|
| CARLA 仿真 | 运行中 (Town01) |
| E2E 管道 | 所有感知节点运行中 |
| NPC 交通 | 已生成 (≥10 个) |
| 语义相机 | 6路 ROS 发布中 |
| GPU 显存 | ≥1.5GB 空闲 (用于 CenterPoint TRT) |
| 系统 RAM | ≥12GB (via swap 扩容至 32GB) |

完整启动流程：

```bash
# HOST: CARLA
cd ~/Carla_0.9.16
./CarlaUE4.sh -world-port=2000 -prefernvidia -quality-level=Low -RenderOffScreen &

# HOST: 容器
cd ~/autoware-project001 && bash start-autoware.sh

# 容器内: E2E
source /opt/autoware/setup.bash
ros2 launch autoware_launch e2e_simulator.launch.xml \
    map_path:=/autoware_map/Town01 vehicle_model:=sample_vehicle \
    sensor_model:=carla_sensor_kit simulator_type:=carla \
    rviz:=false use_traffic_light_recognition:=false

# 容器内: 语义相机 + NPC
python3 /workspace/scripts/spawn_semantic_camera_ros.py --fps 10 &
python3 /workspace/scripts/spawn_traffic.py --cars 15 --walkers 10 --clean

# 容器内: 运行验证
bash /workspace/scripts/verify-all.sh
```
