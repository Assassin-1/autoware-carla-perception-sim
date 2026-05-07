int32 id
string classification_label
float32 confidence

# BEV space position (x: forward, y: left, unit: meters)
float32 x
float32 y
float32 z

# Dimensions (unit: meters)
float32 length
float32 width
float32 height

# Orientation (radians, relative to positive x-axis)
float32 yaw

# Velocity (BEV plane)
float32 velocity_x
float32 velocity_y
