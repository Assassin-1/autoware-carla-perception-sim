/**
 * @file plugin.cpp
 * @brief RViz2 Plugin Registration
 */

#include <pluginlib/class_list_macros.hpp>
#include "bev_perception_rviz/bev_panel.hpp"

PLUGINLIB_EXPORT_CLASS(bev_perception_rviz::BevPanel, rviz_common::Panel)
