#include "path_manager/terrain_only_backend.h"

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

#include "../examples/empty_risk_environment.hpp"
#include "path_manager/path_manager.h"

namespace path_manager {

std::unique_ptr<RosPlanningBackend> makeTerrainOnlyBackend(
    rclcpp::Node::SharedPtr node, TerrainGrid terrain, double xy_unit_m, double z_unit_m) {
  if (!std::isfinite(xy_unit_m) || xy_unit_m <= 0.0 ||
      !std::isfinite(z_unit_m) || z_unit_m <= 0.0)
    throw std::invalid_argument("terrain frame scales must be finite and positive");

  PlanSettings settings;
  settings.attach_visualization = false;
  settings.attach_risk_topics = false;
  PlanningEnvironment environment;
  environment.terrain = std::move(terrain);
  environment.dynamic_obstacles.emplace();
  auto backend = makeRosPlanningBackend(std::move(node));
  backend->initialize(std::move(settings), std::move(environment));

  // The current ROS backend distinguishes an explicit empty environment
  // from a missing one. Keep that compatibility step within path_manager.
  auto empty = emptyExampleRiskEnvironment();
  empty.unit_xy_m = xy_unit_m;
  empty.unit_z_m = z_unit_m;
  std::string reason;
  if (!backend->executionManager()->setRiskModelsRuntime(empty, &reason))
    throw std::invalid_argument("could not initialize the terrain-only environment: " + reason);
  return backend;
}

}  // namespace path_manager
