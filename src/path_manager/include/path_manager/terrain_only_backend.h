#pragma once

#include "path_manager/ros_planning_backend.h"

namespace path_manager {

// Initialize a private backend with the supplied terrain and no additional
// environment sources or obstacles. Terrain geometry uses planner units;
// the scales give metres per horizontal and vertical planner unit.
std::unique_ptr<RosPlanningBackend> makeTerrainOnlyBackend(
    rclcpp::Node::SharedPtr node, TerrainGrid terrain, double xy_unit_m, double z_unit_m);

}  // namespace path_manager
