#!/bin/bash
# Deploy all required components for Autoware + BEV perception

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

echo "=========================================="
echo "Deploying all Autoware BEV components"
echo "=========================================="
echo ""

# Deploy BEVFusion first
echo "------------------------------------------"
echo "Step 1: Deploying BEVFusion..."
echo "------------------------------------------"
"$SCRIPT_DIR/deploy-bevfusion.sh"

echo ""
echo "------------------------------------------"
echo "Step 2: Deploying lidar_centerpoint..."
echo "------------------------------------------"
"$SCRIPT_DIR/deploy-lidar-centerpoint.sh"

echo ""
echo "=========================================="
echo "✅ All components deployed successfully!"
echo "=========================================="
echo ""
echo "Summary:"
echo "- BEVFusion models: $HOME/autoware_data/bevfusion/"
echo "- lidar_centerpoint models: $HOME/autoware_data/lidar_centerpoint/"
echo "- Map files: $HOME/autoware_map/Town01/"
echo ""
echo "Now you can start Autoware with the GUI or start-autoware-with-bev.sh"
