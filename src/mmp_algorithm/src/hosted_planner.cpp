#include "hosted_planner.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "mmp_algorithm/mmp_algorithm.hpp"
#include "path_manager/path_manager.h"
#include "path_manager/terrain_only_backend.h"

namespace mmp_algorithm {
namespace {

struct FrameScale {
  double xy_m;
  double z_m;

  Eigen::Vector3d toPlanner(const Vector3& si) const {
    const Eigen::Vector3d result(si.x / xy_m, si.y / xy_m, si.z / z_m);
    if (!result.allFinite())
      throw std::invalid_argument("SI coordinates exceed the planner frame");
    return result;
  }
};

double readScale(rclcpp::Node& node, const char* key) {
  const double scale = node.declare_parameter<double>(key, 100.0);
  if (!std::isfinite(scale) || scale <= 0.0)
    throw std::invalid_argument(std::string(key) + " must be finite and positive");
  return scale;
}

path_manager::MissionPlanRequest baseRequest(const FlightContext& context, const FrameScale& scale) {
  path_manager::MissionPlanRequest request;
  request.start_altitude = path_manager::StartAltitude::ABSOLUTE;
  request.head.src = path_manager::StartStateSource::STATED_VECTOR;
  request.head.pos_u = scale.toPlanner(context.start_position_m);
  request.head.vel_u = scale.toPlanner(context.start_velocity_mps);
  if (context.start_acceleration_mps2) {
    request.head.acc_u = scale.toPlanner(*context.start_acceleration_mps2);
    request.head.acc_prescribed = true;
  }
  if (context.terminal_velocity_mps) {
    request.tail.vel = scale.toPlanner(*context.terminal_velocity_mps);
    request.tail.prescribe_vel = true;
  }
  if (context.terminal_acceleration_mps2) {
    request.tail.acc = scale.toPlanner(*context.terminal_acceleration_mps2);
    request.tail.prescribe_acc = true;
  }
  request.waypoints.reserve(context.intermediate_waypoints.size());
  for (const auto& waypoint : context.intermediate_waypoints)
    request.waypoints.push_back(scale.toPlanner(waypoint.position_agl_m));
  return request;
}

path_manager::TerrainGrid convertTerrain(const TerrainGrid& source, const FrameScale& scale) {
  path_manager::TerrainGrid grid;
  grid.rows = source.rows;
  grid.cols = source.cols;
  grid.resolution = source.resolution_m / scale.xy_m;
  grid.center_x = source.center_x_m / scale.xy_m;
  grid.center_y = source.center_y_m / scale.xy_m;
  grid.length_x = grid.resolution * grid.rows;
  grid.length_y = grid.resolution * grid.cols;
  grid.elevation.reserve(source.elevation_m.size());
  for (float elevation_m : source.elevation_m) {
    const double elevation = elevation_m / scale.z_m;
    if (std::abs(elevation) > std::numeric_limits<float>::max())
      throw std::invalid_argument("terrain elevation exceeds the planner frame");
    grid.elevation.push_back(static_cast<float>(elevation));
  }
  return grid;
}

void requireTerrain(const path_manager::PathManager& manager, const Eigen::Vector3d& point) {
  double elevation;
  if (!manager.terrainElevation(point.x(), point.y(), &elevation) || !std::isfinite(elevation))
    throw std::invalid_argument("no terrain elevation at the requested coordinates");
}

rclcpp::NodeOptions privateOptions(const rclcpp::Context::SharedPtr& context) {
  rclcpp::NodeOptions options;
  options.context(context)
      .use_global_arguments(false)
      .enable_rosout(false)
      .start_parameter_services(false)
      .start_parameter_event_publisher(false);
  return options;
}

}  // namespace

struct HostedPlanner::Impl {
  // Destruction releases the backend and its node before the private context.
  rclcpp::Context::SharedPtr ros = std::make_shared<rclcpp::Context>();
  std::vector<rclcpp::Parameter> parameters;
  FrameScale scale{};
  path_manager::TerrainGrid terrain;
  path_manager::MissionPlanRequest request_template;
  std::unique_ptr<path_manager::RosPlanningBackend> first_backend;

  Impl(const std::string& parameters_file, const FlightContext& context) {
    rclcpp::InitOptions init;
    init.shutdown_on_signal = false;
    init.auto_initialize_logging(false);
    ros->init(0, nullptr, init);

    auto options = privateOptions(ros);
    options.arguments({"--ros-args", "--params-file", parameters_file});
    options.append_parameter_override("use_sim_time", false);
    options.append_parameter_override("chain/enable", false);
    options.append_parameter_override("transition/enable", false);
    options.append_parameter_override("optimization/weight_swarm", 0.0);
    options.append_parameter_override("optimization/weight_formation", 0.0);
    auto node = std::make_shared<rclcpp::Node>("mmp_algorithm", options);
    // Resolve the file once, including its node selectors. Later requests use
    // these owned values even if the caller modifies or removes the file.
    for (const auto& entry : node->get_node_parameters_interface()->get_parameter_overrides())
      parameters.emplace_back(entry.first, entry.second);
    scale.xy_m = readScale(*node, "optimization/dynamics_unit_xy_m");
    scale.z_m = readScale(*node, "optimization/dynamics_unit_z_m");
    request_template = baseRequest(context, scale);
    // Units and terrain are fixed for this context. Each backend still gets its own copy.
    terrain = convertTerrain(context.terrain, scale);
    first_backend = prepare(std::move(node));
  }

  std::unique_ptr<path_manager::RosPlanningBackend> prepare(
      rclcpp::Node::SharedPtr node) const {
    auto backend = path_manager::makeTerrainOnlyBackend(std::move(node), terrain, scale.xy_m, scale.z_m);
    const auto manager = backend->executionManager();
    requireTerrain(*manager, request_template.head.pos_u);
    for (const auto& waypoint : request_template.waypoints)
      requireTerrain(*manager, waypoint);
    // Resolve the same optimizer and dynamics settings compute() would
    // normally initialize lazily. Invalid model/configuration inputs reject
    // a candidate set before the facade replaces its active context.
    manager->initOptimizer();
    manager->deliverTrajToOptimizer();
    const auto model = manager->vehicleModel();
    if (!model || !model->valid())
      throw std::invalid_argument("the planner configuration requires an enabled, valid dynamics model");
    return backend;
  }

  std::unique_ptr<path_manager::RosPlanningBackend> takeBackend() {
    if (first_backend) return std::move(first_backend);
    auto options = privateOptions(ros);
    options.parameter_overrides(parameters);
    auto node = std::make_shared<rclcpp::Node>("mmp_algorithm", options);
    node->declare_parameter<double>("optimization/dynamics_unit_xy_m", scale.xy_m);
    node->declare_parameter<double>("optimization/dynamics_unit_z_m", scale.z_m);
    return prepare(std::move(node));
  }
};

HostedPlanner::HostedPlanner(const std::string& parameters_file, const FlightContext& context)
    : impl_(std::make_unique<Impl>(parameters_file, context)) {}

HostedPlanner::~HostedPlanner() = default;

BackendResult HostedPlanner::compute(const WayPoint& goal) {
  // A fresh backend for every request isolates even failed computations and
  // solver scratch, without adopting anything into a ROS execution slot.
  auto backend = impl_->takeBackend();
  const auto& scale = impl_->scale;
  auto request = impl_->request_template;
  const auto target = scale.toPlanner(goal.position_agl_m);
  requireTerrain(*backend->executionManager(), target);
  request.waypoints.push_back(target);

  auto result = backend->compute(std::move(request));
  const int reason = static_cast<int>(result.status.reason);
  if (!result.hasTrajectory() || result.product->trajectory.getPieceNum() == 0)
    throw MMPError(ErrorCode::planning_failed,
                   result.status.detail.empty() ? "planner produced no trajectory" : result.status.detail,
                   reason);
  return {std::move(result.product->trajectory), scale.xy_m, scale.z_m,
          result.status.outcome == path_manager::PlanOutcome::DEGRADED,
          std::move(result.status.detail), result.evaluation.evaluated, reason};
}

}  // namespace mmp_algorithm
