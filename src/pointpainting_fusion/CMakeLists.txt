cmake_minimum_required(VERSION 3.8)
project(pointpainting_fusion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(autoware_perception_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PaintedPoint.msg"
  "msg/PointPaintingOutput.msg"
  DEPENDENCIES std_msgs
)

# Install Python package manually
install(DIRECTORY
  pointpainting_fusion
  DESTINATION "${PYTHON_INSTALL_DIR}"
  USE_SOURCE_PERMISSIONS
)

# Install Python executables
install(PROGRAMS
  nodes/output_converter/output_converter_node.py
  nodes/performance_mode_manager/performance_mode_manager.py
  nodes/semantic_segmentation/semantic_segmentation_node.py
  nodes/detection_overlay/detection_overlay_node.py
  nodes/pointpainting_fusion/point_painting_fusion_node.py
  nodes/semantic_consistency/semantic_consistency_checker_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install config files
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
