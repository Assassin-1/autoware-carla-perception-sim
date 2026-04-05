# BEV Perception RViz2 Plugin

## Overview

This is a standalone RViz2 plugin package for BEV perception visualization and control.

## Features

- Performance mode selector (accuracy/balanced/speed)
- BEV topic configuration
- Detection list display
- Real-time status updates
- Integration with `bev_perception_fusion` package

## File Structure

```
bev_perception_rviz/
├── CMakeLists.txt
├── package.xml
├── plugins_description.xml
├── include/
│   └── bev_perception_rviz/
│       └── bev_panel.hpp
└── src/
    ├── bev_panel.cpp
    └── plugin.cpp
```

## Prerequisites

- ROS 2 Humble
- RViz2 development packages
- `bev_perception_fusion` package (compiled and sourced)

## Installation

### 1. Install Dependencies

```bash
sudo apt update
sudo apt install -y \
  ros-humble-rviz-common \
  ros-humble-rviz-rendering \
  ros-humble-rviz-default-plugins \
  ros-humble-qt-gui-cpp \
  libqt5widgets5 \
  libqt5widgets5
```

### 2. Build in Workspace

```bash
cd ~/autoware/src
ln -sf ~/autoware-carla-perception-sim/src/bev_perception_rviz .
cd ~/autoware

# Build only this package
colcon build --packages-select bev_perception_rviz

# Or build with dependencies
colcon build --packages-select bev_perception_fusion bev_perception_rviz

# Source the workspace
source install/setup.bash
```

## Usage

### 1. Launch RViz2

```bash
source ~/autoware/install/setup.bash
rviz2
```

### 2. Add the Panel

In RViz2:
1. Go to `Panels` -> `Add New Panel`
2. Select `bev_perception_rviz/BevPanel`
3. Click `OK`

### 3. Configure

- Set the BEV topic (default: `/perception/object_recognition/output/bev_objects`)
- Select performance mode
- Click `Refresh` if needed
- View detections in the table

## Panel UI Components

| Component | Description |
|-----------|-------------|
| Performance Mode | Select accuracy/balanced/speed mode |
| BEV Topic | Configure the BEV perception output topic |
| Refresh Button | Re-subscribe to the topic |
| Detection Table | Display detected objects with ID, type, confidence, distance |
| Status Label | Show current mode and detection count |

## ROS 2 Interface

### Subscribed Topics

- `/perception/object_recognition/output/bev_objects` (type: `bev_perception_fusion/msg/BevPerceptionOutput`)

### Dependencies

- `bev_perception_fusion` package` - BEV perception fusion core package

## Troubleshooting

### Plugin not appearing in the list

- Ensure the package is built and sourced
```bash
cd ~/autoware
source install/setup.bash
rviz2
```

### No detections displayed

- Check that the BEV topic is correct
- Check that `ros2 topic echo` the topic is publishing
- Check the QoS profile matches

### Compilation errors

- Ensure all RViz2 dependencies are installed
- Ensure `bev_perception_fusion` is built first
- Check the ROS  `package.xml` and `CMakeLists.txt`

## Development

### Code Structure

- `bev_panel.hpp` - Panel header file with Qt and ROS 2 declarations
- `bev_panel.cpp` - Main panel implementation with UI and ROS 2 logic
- `plugin.cpp` - Plugin registration macro
- `plugins_description.xml` - Pluginlib description file

### Adding New Features

1. Add UI elements in `createUI()`
2. Add ROS 2 subscriptions/publishers in `connectROS()`
2. Update the detection table in `updateDetectionTable()`
3. Save/load properties in `load()`/`save()`

## License

Apache-2.0
