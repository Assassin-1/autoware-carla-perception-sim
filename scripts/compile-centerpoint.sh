#!/bin/bash
# CenterPoint ONNX TensorRT 检测器编译脚本
set -e

echo "=== 编译 autoware_lidar_centerpoint ==="

source /opt/autoware/setup.bash
cd /workspace

# 1. 确认CUDA可用
echo "[1/4] 检查CUDA环境..."
nvcc --version 2>/dev/null || echo "WARNING: nvcc not found, but CUDA libs may still work"
python3 -c "import torch; print(f'PyTorch {torch.__version__}, CUDA: {torch.cuda.is_available()}')" 2>/dev/null || true

# 2. 确认模型文件存在
echo "[2/4] 检查ONNX模型..."
MODEL_DIR="$HOME/autoware_data/lidar_centerpoint"
ls -lh "$MODEL_DIR"/*.onnx 2>/dev/null || echo "ERROR: ONNX models not found at $MODEL_DIR"
ls -lh "$MODEL_DIR"/*_ml_package.param.yaml 2>/dev/null || echo "WARNING: ml_package config missing"

# 3. 编译
echo "[3/4] 编译CenterPoint（CUDA+TensorRT）..."
cd /workspace
colcon build --packages-select autoware_lidar_centerpoint \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 4. 验证
echo "[4/4] 验证..."
source install/setup.bash
ros2 pkg list | grep centerpoint && echo "✓ CenterPoint package installed" || echo "✗ CenterPoint NOT installed"

# 检查可执行文件
find install/autoware_lidar_centerpoint -name "lidar_centerpoint" -type f 2>/dev/null && echo "✓ Executable found" || echo "✗ Executable not found"

echo ""
echo "=== 编译完成 ==="
echo "重启E2E后CenterPoint将自动运行"
echo "检测话题: /perception/object_recognition/detection/centerpoint/objects"
