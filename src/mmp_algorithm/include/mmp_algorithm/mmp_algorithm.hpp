#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace mmp_algorithm {

// Local C++17 mapping of the two operations in the supplied class diagram.
// Coordinates share one local Cartesian north/west/up frame. Lengths are m.
struct Vector3 {
  double x{}, y{}, z{};
};

struct WayPoint {
  std::uint32_t id{};
  Vector3 position_agl_m;  // x/y in the local frame, z above the supplied DEM.
  // Manager metadata, retained verbatim. Use terminal_velocity_mps for an
  // actual terminal velocity constraint. This API never executes actions.
  std::optional<unsigned int> speed_mps;
  std::string action;
};

struct TerrainGrid {
  std::uint32_t rows{}, cols{};
  double resolution_m{}, center_x_m{}, center_y_m{};
  // NWU cell centres. Row advances toward -X, column toward -Y.
  // elevation_m[col * rows + row] is absolute height in the start datum.
  std::vector<float> elevation_m;
};

struct FlightContext {
  std::string id;
  TerrainGrid terrain;
  Vector3 start_position_m;  // Absolute height in the DEM datum.
  Vector3 start_velocity_mps;
  std::optional<Vector3> start_acceleration_mps2;
  std::optional<Vector3> terminal_velocity_mps, terminal_acceleration_mps2;
  std::vector<WayPoint> intermediate_waypoints;
  std::optional<std::chrono::system_clock::time_point> reference_time;
};

enum class ErrorCode {
  not_configured, busy, invalid_context, invalid_request, planning_failed, backend_error
};

class MMPError : public std::runtime_error {
 public:
  MMPError(ErrorCode code, const std::string& message,
           std::optional<int> planner_reason = std::nullopt);
  ErrorCode code() const noexcept { return code_; }
  // Present for a refusal issued by the linked planner. Its numeric reason
  // belongs to that version of path_manager, not to the external SDK.
  std::optional<int> plannerReason() const noexcept { return planner_reason_; }
 private:
  ErrorCode code_;
  std::optional<int> planner_reason_;
};

struct BodyAttitude {
  double roll{}, pitch{}, yaw{};
};

struct TrajectorySample {
  double time_from_start_s{};
  Vector3 position_m, velocity_mps, acceleration_mps2;
  std::optional<std::chrono::system_clock::time_point> timestamp;
  // The point-mass planner supplies no body attitude measurement.
  std::optional<BodyAttitude> attitude_rad;
};

// An owning, immutable view of the original polynomial, including its knots.
// Sampling is on demand and includes both endpoints, with no extrapolation.
class Trajectory {
 public:
  std::size_t pieceCount() const noexcept;
  double durationSeconds() const noexcept;
  TrajectorySample sample(double relative_time_s) const;
 private:
  struct Data;
  explicit Trajectory(std::shared_ptr<const Data> data);
  std::shared_ptr<const Data> data_;
  friend class MMPAlgorithm;
};

struct FlightPath {
  std::string context_id;
  std::uint64_t context_revision;
  std::vector<WayPoint> waypoints;
  Trajectory trajectory;
  bool degraded;
  std::string detail;
  bool whole_flight_evaluated;
  int planner_reason;  // Linked planner's original PlanReason value.

  const std::vector<WayPoint>& getWayPoint() const & noexcept { return waypoints; }
  const Trajectory& getTrajectory() const & noexcept { return trajectory; }
  // Preserve ownership even when callers chain a getter on a temporary result.
  std::vector<WayPoint> getWayPoint() && noexcept;
  Trajectory getTrajectory() && noexcept;
  std::vector<WayPoint> getWayPoint() const && { return waypoints; }
  Trajectory getTrajectory() const && noexcept { return trajectory; }
};

class MMPStrategy {
 public:
  virtual ~MMPStrategy() = default;
  virtual void setFlightContext(const FlightContext& context) = 0;
  virtual FlightPath generateFlightPath(const WayPoint& goal) = 0;
};

class MMPAlgorithm final : public MMPStrategy {
 public:
  // Explicit configuration of the hosted direct planner. No process-wide ROS
  // initialization, execution manager, or node is supplied by the caller.
  explicit MMPAlgorithm(std::string planner_parameters_file);
  ~MMPAlgorithm() override;
  MMPAlgorithm(const MMPAlgorithm&) = delete;
  MMPAlgorithm& operator=(const MMPAlgorithm&) = delete;

  void setFlightContext(const FlightContext& context) override;
  FlightPath generateFlightPath(const WayPoint& goal) override;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mmp_algorithm
