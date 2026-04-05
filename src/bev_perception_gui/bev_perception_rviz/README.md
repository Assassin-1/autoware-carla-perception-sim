# RViz2 Plugin for BEV Perception

## Overview

This directory contains the RViz2 plugin framework for BEV perception visualization.

## Current Status

⚠️ **Framework Only**: This is a placeholder implementation. The code is structured but requires a full ROS 2 + RViz2 environment to compile and use.

## Files

| File | Purpose |
|------|---------|
| `include/bev_perception_rviz/bev_panel.hpp` | Panel header file |
| `src/bev_panel.cpp` | Panel implementation (framework) |
| `src/plugin.cpp` | Plugin registration (placeholder) |
| `plugins_description.xml` | Plugin description file |

## How to Complete the Implementation

To make this a functional RViz2 plugin:

### 1. Set up Dependencies

Ensure the following are installed:
```bash
sudo apt install ros-humble-rviz-common ros-humble-rviz-rendering \
  ros-humble-rviz-default-plugins libqt5-widgets-dev
```

### 2. Create Separate Package (Recommended)

RViz2 plugins are typically packaged separately. Create a new package:

```bash
cd ~/autoware/src
ros2 pkg create --build-type ament_cmake bev_perception_rviz \
  --dependencies rviz_common rviz_rendering rclcpp \
  bev_perception_fusion qt_gui_cpp
```

### 3. Update CMakeLists.txt

Use the CMakeLists.txt template from `docs/superpowers/plans/2026-04-04-gui-frontends.md`

### 4. Uncomment and Complete Code

In the source files:
- Uncomment the ROS 2 message includes
- Uncomment the pluginlib export macros
- Implement the actual subscription and UI update logic

### 5. Compile

```bash
cd ~/autoware
colcon build --packages-select bev_perception_rviz
source install/setup.bash
```

### 6. Use in RViz2

```bash
rviz2
# In RViz2: Panels -> Add New Panel -> BEV Perception
```

## Alternative: Use PyQt GUI Instead

For most use cases, the PyQt standalone application (`bev_perception_qt`) is recommended:
- Easier to develop and debug
- No C++ compilation required
- Can be run independently of RViz2

To use the PyQt GUI:
```bash
ros2 run bev_perception_gui run_gui.py
```

## Panel Features (Planned)

When completed, the RViz2 panel will provide:
- Performance mode selector (accuracy/balanced/speed)
- BEV topic configuration
- Detection list display
- Real-time status updates
