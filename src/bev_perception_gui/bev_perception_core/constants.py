"""
Constants - Shared constants for BEV perception GUI.
"""

# Event types for ROS 2 callbacks
EVENT_BEV_OBJECTS = 'bev_objects'
EVENT_AUTOWARE_OBJECTS = 'autoware_objects'
EVENT_LIDAR = 'lidar'
EVENT_CAMERA_PREFIX = 'camera_'

# Configuration keys
CFG_THEME = 'theme'
CFG_BEV_VIEW_X_RANGE = 'bev_view.x_range'
CFG_BEV_VIEW_Y_RANGE = 'bev_view.y_range'
CFG_BEV_VIEW_SHOW_GRID = 'bev_view.show_grid'
CFG_BEV_VIEW_SHOW_EGO = 'bev_view.show_ego_vehicle'
CFG_DETECTION_SHOW_LABELS = 'detection.show_labels'
CFG_DETECTION_SHOW_CONFIDENCE = 'detection.show_confidence'
CFG_DETECTION_SHOW_VELOCITY = 'detection.show_velocity'
CFG_SENSORS_SHOW_LIDAR = 'sensors.show_lidar'
CFG_SENSORS_SHOW_RADAR = 'sensors.show_radar'
CFG_SENSORS_SHOW_CAMERAS = 'sensors.show_cameras'

# Performance modes
MODE_ACCURACY = 'accuracy'
MODE_BALANCED = 'balanced'
MODE_SPEED = 'speed'

# Theme names
THEME_DARK = 'dark'
THEME_LIGHT = 'light'

# Default values
DEFAULT_X_RANGE = (-50, 50)
DEFAULT_Y_RANGE = (-50, 50)
DEFAULT_RESOLUTION = 0.1
