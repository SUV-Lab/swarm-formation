#pragma once

#include <memory>
#include <string>

#include "path_optimizer/poly_traj_utils.hpp"

namespace mmp_algorithm {

struct FlightContext;
struct WayPoint;

struct BackendResult {
  poly_traj::Trajectory trajectory;
  double xy_unit_m;
  double z_unit_m;
  bool degraded;
  std::string detail;
  bool whole_flight_evaluated;
  int planner_reason;
};

// Private to the hosted implementation. The facade serializes these calls.
class HostedPlanner {
 public:
  HostedPlanner(const std::string& parameters_file, const FlightContext& context);
  ~HostedPlanner();
  BackendResult compute(const FlightContext& context, const WayPoint& goal);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mmp_algorithm
