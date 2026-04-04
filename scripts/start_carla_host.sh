#!/bin/bash
# Host machine CARLA startup script

CARLA_PATH=/opt/carla-0.9.16

if [ ! -d "$CARLA_PATH" ]; then
    echo "Error: CARLA 0.9.16 not found at $CARLA_PATH"
    exit 1
fi

cd "$CARLA_PATH"

echo "=========================================="
echo "CARLA Host Mode"
echo "Listening on: localhost:2000"
echo "=========================================="

./CarlaUE4.sh \
  -carla-rpc-port=2000 \
  -carla-streaming-port=2001 \
  -quality-level=Epic
