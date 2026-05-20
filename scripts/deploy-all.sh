#!/bin/bash
# Deploy all required components for Autoware + BEV perception

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

echo "=========================================="
echo "Deploying all Autoware BEV components"
echo "=========================================="
echo ""

echo "------------------------------------------"
echo "Deploying lidar_centerpoint..."
echo "------------------------------------------"
"$SCRIPT_DIR/deploy-lidar-centerpoint.sh"

echo ""
echo "=========================================="
echo "✅ All components deployed successfully!"
echo "=========================================="
echo ""
echo "Summary:"
echo "- lidar_centerpoint models: $HOME/autoware_data/lidar_centerpoint/"
echo "- Map files: $HOME/autoware_map/Town01/"
echo ""
echo "Next: start container and run ros2 launch pointpainting_fusion pointpainting_pipeline.launch.py"
