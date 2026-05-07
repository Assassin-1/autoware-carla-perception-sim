#!/bin/bash
# Deploy lidar_centerpoint models to autoware_data directory

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
AUTOWARE_DATA_DIR="$HOME/autoware_data"
LIDAR_CENTERPOINT_DIR="$AUTOWARE_DATA_DIR/lidar_centerpoint"

echo "=========================================="
echo "Deploying lidar_centerpoint models"
echo "=========================================="

# Create directories
echo "Creating directories..."
mkdir -p "$LIDAR_CENTERPOINT_DIR"

# Check if models already exist
if [ -f "$LIDAR_CENTERPOINT_DIR/pts_voxel_encoder_centerpoint_tiny.onnx" ] && \
   [ -f "$LIDAR_CENTERPOINT_DIR/pts_backbone_neck_head_centerpoint_tiny.onnx" ]; then
    echo "Models already exist, skipping download."
else
    echo "Downloading centerpoint_tiny models..."
    cd "$LIDAR_CENTERPOINT_DIR"

    # Download centerpoint_tiny models (v2)
    wget -q --show-progress "https://awf.ml.dev.web.auto/perception/models/centerpoint/v2/pts_voxel_encoder_centerpoint_tiny.onnx" -O "pts_voxel_encoder_centerpoint_tiny.onnx"
    wget -q --show-progress "https://awf.ml.dev.web.auto/perception/models/centerpoint/v2/pts_backbone_neck_head_centerpoint_tiny.onnx" -O "pts_backbone_neck_head_centerpoint_tiny.onnx"

    echo "Models downloaded successfully."
fi

# Copy config files from autoware source
echo "Copying config files..."
AUTOWARE_LIDAR_CENTERPOINT_SRC="$HOME/autoware/src/universe/autoware_universe/perception/autoware_lidar_centerpoint"

if [ -d "$AUTOWARE_LIDAR_CENTERPOINT_SRC/config" ]; then
    cp "$AUTOWARE_LIDAR_CENTERPOINT_SRC/config/centerpoint_tiny_ml_package.param.yaml" "$LIDAR_CENTERPOINT_DIR/" 2>/dev/null || true
    cp "$AUTOWARE_LIDAR_CENTERPOINT_SRC/config/centerpoint_tiny.param.yaml" "$LIDAR_CENTERPOINT_DIR/" 2>/dev/null || true
    cp "$AUTOWARE_LIDAR_CENTERPOINT_SRC/config/detection_class_remapper.param.yaml" "$LIDAR_CENTERPOINT_DIR/" 2>/dev/null || true
    echo "Config files copied."
else
    echo "Warning: autoware_lidar_centerpoint source not found at $AUTOWARE_LIDAR_CENTERPOINT_SRC"
fi

# Verify
echo ""
echo "=========================================="
echo "Verification:"
echo "=========================================="
ls -lh "$LIDAR_CENTERPOINT_DIR/"

echo ""
echo "✅ lidar_centerpoint deployment complete!"
echo "Models are in: $LIDAR_CENTERPOINT_DIR"
