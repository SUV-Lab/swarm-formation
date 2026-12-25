#include "mmp_algorithm/mmp_algorithm.hpp"
#include <path_manager/path_manager.h>
#include <path_manager/ros_planning_backend.h>
#include <path_manager/terrain_only_backend.h>
#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>

namespace {
namespace api = mmp_algorithm;
namespace pm = path_manager;

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

// Independent inputs for the same flat map. The reference API uses planner
// units (100 m per unit in the supplied YAML); the strategy takes SI values.
pm::TerrainGrid referenceTerrain() {
  pm::TerrainGrid grid;
  grid.rows = 180;
  grid.cols = 150;
  grid.resolution = 2;
  grid.center_x = 180;
  grid.center_y = 150;
  grid.length_x = 360;
  grid.length_y = 300;
  grid.elevation.assign(grid.rows * grid.cols, 2.0f);
  return grid;
}

api::FlightContext flightContext() {
  api::FlightContext context;
  context.id = "flat-terrain-reference";
  context.terrain.rows = 180;
  context.terrain.cols = 150;
  context.terrain.resolution_m = 200;
  context.terrain.center_x_m = 18000;
  context.terrain.center_y_m = 15000;
  context.terrain.elevation_m.assign(180 * 150, 200.0f);
  context.start_position_m = {3000, 15000, 600};
  context.start_velocity_mps = {200, 0, 0};
  context.terminal_velocity_mps = api::Vector3{200, 0, 0};
  context.terminal_acceleration_mps2 = api::Vector3{};
  return context;
}

void compareSample(const api::TrajectorySample& sample, const poly_traj::Trajectory& reference,
                   double reference_time) {
  auto compare = [](const api::Vector3& value, const Eigen::Vector3d& expected, const char* label) {
    const Eigen::Vector3d actual(value.x, value.y, value.z);
    // SI position, velocity and acceleration are all scaled by 100 when
    // planner time and public relative time are both seconds.
    require((actual - 100.0 * expected).norm() <= 1e-6, std::string(label) + " differs from reference");
  };
  compare(sample.position_m, reference.getPos(reference_time), "position");
  compare(sample.velocity_mps, reference.getVel(reference_time), "velocity");
  compare(sample.acceleration_mps2, reference.getAcc(reference_time), "acceleration");
}

void compareTrajectory(const api::FlightPath& path, const pm::MissionPlanResult& reference) {
  const auto& actual = path.getTrajectory();
  const auto& expected = reference.trajectory;
  require(actual.pieceCount() == static_cast<std::size_t>(expected.getPieceNum()), "piece count differs");
  require(std::abs(actual.durationSeconds() - expected.getTotalDuration()) <= 1e-8, "duration differs");
  require(path.degraded == (reference.status.outcome == pm::PlanOutcome::DEGRADED), "plan status differs");
  require(path.planner_reason == static_cast<int>(reference.status.reason), "plan reason differs");
  require(path.whole_flight_evaluated == reference.evaluation.evaluated, "evaluation coverage differs");
  double start = 0;
  for (const auto& piece : expected) {
    compareSample(actual.sample(start), expected, start);
    const double middle = start + 0.5 * piece.getDuration();
    compareSample(actual.sample(middle), expected, middle);
    start += piece.getDuration();
  }
  compareSample(actual.sample(actual.durationSeconds()), expected, expected.getTotalDuration());
}

void checkExecution(const pm::PathManager& manager, const pm::MissionPlanResult& reference) {
  const auto& active = manager.executionTrajectory();
  require(active.traj_id == reference.trajectory_id && active.drone_id == reference.drone_id &&
          active.start_time == reference.start_time && active.duration == reference.trajectory.getTotalDuration(),
          "active execution identity or timing changed");
  require(active.traj.getPieceNum() == reference.trajectory.getPieceNum(), "active path shape changed");
  const double middle = 0.5 * active.duration;
  require(active.start_pos == reference.trajectory.getJuncPos(0) &&
          active.traj.getPos(middle) == reference.trajectory.getPos(middle),
          "active execution position changed");
  require(rclcpp::ok(), "external call shut down the existing ROS context");
}

void checkTopics(const rclcpp::Node::SharedPtr& node, bool connected) {
  // Inspect the live node's own graph rather than relying on DDS discovery
  // of a short-lived backend after a plan has already completed.
  const auto graph = node->get_node_graph_interface();
  const auto pubs = graph->get_publisher_names_and_types_by_node(node->get_name(), node->get_namespace());
  const auto subs = graph->get_subscriber_names_and_types_by_node(node->get_name(), node->get_namespace());
  for (const auto* topic : {"/planning/risk_environment", "/planning/trajectory_risk_evaluation"})
    require((pubs.count(topic) != 0) == connected, std::string("unexpected publisher state: ") + topic);
  for (const auto* topic : {"/mission/risk_models", "/planning/trajectory"})
    require((subs.count(topic) != 0) == connected, std::string("unexpected subscription state: ") + topic);
}

void runReferenceTest(const std::string& parameters) {
  pm::RosPlanningOptions options;
  options.node_name = "mmp_reference_test";
  options.node_options.use_global_arguments(false).enable_rosout(false)
      .start_parameter_event_publisher(false).start_parameter_services(false);
  options.node_options.arguments({"--ros-args", "--params-file", parameters});
  options.node_options.append_parameter_override("chain/enable", false);
  options.node_options.append_parameter_override("transition/enable", false);
  for (bool visualize : {true, false}) {
    auto live = pm::makeRosPlanningBackend(options);
    pm::PlanSettings settings;
    settings.attach_visualization = visualize;
    live->initialize(settings, {});
    checkTopics(live->node(), true);
  }
  options.node_name = "mmp_terrain_only_test";
  auto node = std::make_shared<rclcpp::Node>(options.node_name, options.node_options);
  auto backend = pm::makeTerrainOnlyBackend(std::move(node), referenceTerrain(), 100.0, 100.0);
  checkTopics(backend->node(), false);
  auto manager = backend->executionManager();
  manager->setProbabilityCallbackGroup(nullptr);
  checkTopics(backend->node(), false);
  pm::MissionPlanRequest request;
  request.start_altitude = pm::StartAltitude::ABSOLUTE;
  request.head.src = pm::StartStateSource::STATED_VECTOR;
  request.head.pos_u = {30, 150, 6};
  request.head.vel_u = {2, 0, 0};
  request.waypoints = {Eigen::Vector3d(330, 150, 4)};
  request.tail = ego_planner::TailBoundary::pinned(request.head.vel_u, Eigen::Vector3d::Zero());
  const auto reference = backend->plan(std::move(request));
  require(reference.hasTrajectory() && reference.trajectory_id != 0, "no adopted reference path: " + reference.status.detail);
  checkExecution(*manager, reference);
  {
    api::MMPAlgorithm algorithm(parameters);
    api::MMPStrategy& strategy = algorithm;
    strategy.setFlightContext(flightContext());
    checkExecution(*manager, reference);
    api::WayPoint goal;
    goal.id = 7;
    goal.position_agl_m = {33000, 15000, 400};
    const auto path = strategy.generateFlightPath(goal);
    compareTrajectory(path, reference);
    checkExecution(*manager, reference);
  }
  checkExecution(*manager, reference);
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: reference_test <optimizer_params.yaml>\n";
    return 2;
  }
  // Only the independent ROS reference caller owns the global context.
  rclcpp::init(0, nullptr);
  int status = 0;
  try {
    runReferenceTest(argv[1]);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
