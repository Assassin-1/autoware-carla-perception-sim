#!/bin/bash
# Machine A: Remote CARLA simulator startup script

CARLA_PATH=/opt/carla-0.9.16

if [ ! -d "$CARLA_PATH" ]; then
    echo "Error: CARLA 0.9.16 not found at $CARLA_PATH"
    echo "Please download CARLA 0.9.16 from https://github.com/carla-simulator/carla/releases"
    exit 1
fi

cd "$CARLA_PATH"

# Get local LAN IP
LOCAL_IP=$(hostname -I | awk '{print $1}')

echo "=========================================="
echo "CARLA Remote Simulation Mode"
echo "Local LAN IP: $LOCAL_IP"
echo "Listening ports: 2000 (RPC), 2001-2002 (streaming)"
echo "=========================================="

./CarlaUE4.sh \
  -carla-rpc-port=2000 \
  -carla-streaming-port=2001 \
  -quality-level=Epic
