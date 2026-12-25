#include "mmp_algorithm/mmp_algorithm.hpp"
#include "hosted_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <utility>

namespace mmp_algorithm {
namespace {

bool finite(Vector3 v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

struct TerrainBounds {
  explicit TerrainBounds(const TerrainGrid& grid)
      : center_x(grid.center_x_m), center_y(grid.center_y_m),
        half_x(0.5 * grid.rows * grid.resolution_m),
        half_y(0.5 * grid.cols * grid.resolution_m) {}
  double center_x, center_y, half_x, half_y;
};

void checkPoint(Vector3 point, const TerrainBounds& bounds, ErrorCode code) {
  if (!finite(point)) throw MMPError(code, "Position must be finite");
  if (std::abs(point.x - bounds.center_x) > bounds.half_x ||
      std::abs(point.y - bounds.center_y) > bounds.half_y) {
    throw MMPError(code, "Position is outside the supplied terrain");
  }
}

void checkContext(const FlightContext& context) {
  constexpr auto invalid = ErrorCode::invalid_context;
  if (context.id.empty()) throw MMPError(invalid, "Context id is empty");
  const auto& g = context.terrain;
  const auto max_dim = static_cast<std::uint32_t>(std::numeric_limits<int>::max());
  const auto cells = std::uint64_t{g.rows} * g.cols;
  // The existing terrain sampler indexes col * rows + row as a signed int.
  if (!g.rows || !g.cols || cells > max_dim || cells != g.elevation_m.size() ||
      !std::isfinite(g.resolution_m) || g.resolution_m <= 0 ||
      !std::isfinite(g.center_x_m) || !std::isfinite(g.center_y_m) ||
      !std::isfinite(std::abs(g.center_x_m) + g.rows * g.resolution_m) ||
      !std::isfinite(std::abs(g.center_y_m) + g.cols * g.resolution_m)) {
    throw MMPError(invalid, "Invalid terrain dimensions, resolution, centre or cell count");
  }
  if (!std::all_of(g.elevation_m.begin(), g.elevation_m.end(),
                   [](float z) { return std::isfinite(z); })) {
    throw MMPError(invalid, "This terrain input requires a finite elevation for every cell");
  }
  const TerrainBounds bounds(g);
  checkPoint(context.start_position_m, bounds, invalid);
  for (const auto& wp : context.intermediate_waypoints) checkPoint(wp.position_agl_m, bounds, invalid);
  if (!finite(context.start_velocity_mps) ||
      (context.start_acceleration_mps2 && !finite(*context.start_acceleration_mps2)) ||
      (context.terminal_velocity_mps && !finite(*context.terminal_velocity_mps)) ||
      (context.terminal_acceleration_mps2 && !finite(*context.terminal_acceleration_mps2))) {
    throw MMPError(invalid, "Start and terminal derivatives must be finite");
  }
}

using Clock = std::chrono::system_clock;

Clock::time_point absoluteTime(Clock::time_point origin, double seconds) {
  using Duration = Clock::duration;
  using Rep = Duration::rep;
  using Ticks = std::chrono::duration<long double, Duration::period>;
  const auto ticks = std::chrono::duration_cast<Ticks>(std::chrono::duration<long double>(seconds)).count();
  const auto limit = std::ldexp(1.0L, std::numeric_limits<Rep>::digits);
  if (!(ticks >= 0 && ticks < limit)) {
    throw MMPError(ErrorCode::invalid_request, "Duration exceeds the timestamp range");
  }
  const auto delta = static_cast<Rep>(ticks);
  if (origin.time_since_epoch().count() > std::numeric_limits<Rep>::max() - delta) {
    throw MMPError(ErrorCode::invalid_request, "Reference time plus duration exceeds the timestamp range");
  }
  return origin + Duration(delta);
}

Vector3 toSI(const Eigen::Vector3d& v, double xy, double z) {
  return {v.x() * xy, v.y() * xy, v.z() * z};
}

}  // namespace

MMPError::MMPError(ErrorCode code, const std::string& message, std::optional<int> planner_reason)
    : std::runtime_error(message), code_(code), planner_reason_(planner_reason) {}

struct Trajectory::Data {
  poly_traj::Trajectory polynomial;
  double duration, xy_unit_m, z_unit_m;
  std::optional<Clock::time_point> reference_time;
};

Trajectory::Trajectory(std::shared_ptr<const Data> data) : data_(std::move(data)) {}

std::size_t Trajectory::pieceCount() const noexcept {
  return data_ ? static_cast<std::size_t>(data_->polynomial.getPieceNum()) : 0;
}

double Trajectory::durationSeconds() const noexcept { return data_ ? data_->duration : 0; }

TrajectorySample Trajectory::sample(double relative_time_s) const {
  if (!data_ || !std::isfinite(relative_time_s) ||
      relative_time_s < 0 || relative_time_s > data_->duration) {
    throw MMPError(ErrorCode::invalid_request, "Sample time is outside the trajectory");
  }
  const auto& p = data_->polynomial;
  const auto xy = data_->xy_unit_m;
  const auto z = data_->z_unit_m;
  TrajectorySample result;
  result.time_from_start_s = relative_time_s;
  result.position_m = toSI(p.getPos(relative_time_s), xy, z);
  result.velocity_mps = toSI(p.getVel(relative_time_s), xy, z);
  result.acceleration_mps2 = toSI(p.getAcc(relative_time_s), xy, z);
  if (data_->reference_time) result.timestamp = absoluteTime(*data_->reference_time, relative_time_s);
  return result;
}

std::vector<WayPoint> FlightPath::getWayPoint() && noexcept { return std::move(waypoints); }
Trajectory FlightPath::getTrajectory() && noexcept { return std::move(trajectory); }

struct MMPAlgorithm::Impl {
  struct Active {
    Active(const FlightContext& input, const std::string& parameters, std::uint64_t revision)
        : id(input.id), bounds(input.terrain), intermediate_waypoints(input.intermediate_waypoints),
          reference_time(input.reference_time), planner(parameters, input), revision(revision) {}
    // Only the hosted planner needs the cell data. Keep the SI bounds for request checks.
    std::string id;
    TerrainBounds bounds;
    std::vector<WayPoint> intermediate_waypoints;
    std::optional<Clock::time_point> reference_time;
    HostedPlanner planner;
    std::uint64_t revision;
  };

  explicit Impl(std::string parameters) : parameters_file(std::move(parameters)) {}
  std::unique_lock<std::mutex> lock() {
    std::unique_lock<std::mutex> guard(mutex, std::try_to_lock);
    if (!guard.owns_lock()) throw MMPError(ErrorCode::busy, "Another operation is using this instance");
    return guard;
  }
  std::string parameters_file;
  std::mutex mutex;
  std::unique_ptr<Active> active;
};

MMPAlgorithm::MMPAlgorithm(std::string parameters_file)
    : impl_(std::make_unique<Impl>(std::move(parameters_file))) {
  if (impl_->parameters_file.empty()) throw MMPError(ErrorCode::invalid_context, "Planner parameters file is required");
}
MMPAlgorithm::~MMPAlgorithm() = default;

void MMPAlgorithm::setFlightContext(const FlightContext& context) {
  auto guard = impl_->lock();
  checkContext(context);
  const std::uint64_t previous = impl_->active ? impl_->active->revision : 0;
  if (previous == std::numeric_limits<std::uint64_t>::max()) {
    throw MMPError(ErrorCode::backend_error, "Context revision exhausted");
  }
  try {
    auto prepared = std::make_unique<Impl::Active>(context, impl_->parameters_file, previous + 1);
    impl_->active.swap(prepared);
  } catch (const MMPError&) {
    throw;
  } catch (const std::invalid_argument& e) {
    throw MMPError(ErrorCode::invalid_context, e.what());
  } catch (const std::exception& e) {
    throw MMPError(ErrorCode::backend_error, e.what());
  }
}

FlightPath MMPAlgorithm::generateFlightPath(const WayPoint& goal) {
  auto guard = impl_->lock();
  if (!impl_->active) throw MMPError(ErrorCode::not_configured, "Set a flight context first");
  auto& active = *impl_->active;
  checkPoint(goal.position_agl_m, active.bounds, ErrorCode::invalid_request);
  try {
    auto result = active.planner.compute(goal);
    const double duration = result.trajectory.getTotalDuration();
    if (result.trajectory.getPieceNum() <= 0 || !std::isfinite(duration) || duration <= 0) {
      throw MMPError(ErrorCode::planning_failed, "Planner returned an empty or invalid trajectory");
    }
    for (const auto& piece : result.trajectory) {
      if (!(piece.getDuration() > 0) || !piece.getCoeffMat().allFinite()) {
        throw MMPError(ErrorCode::planning_failed, "Planner returned an invalid polynomial piece");
      }
    }
    if (active.reference_time) absoluteTime(*active.reference_time, duration);
    auto data = std::make_shared<Trajectory::Data>(Trajectory::Data{
        std::move(result.trajectory), duration, result.xy_unit_m, result.z_unit_m,
        active.reference_time});
    auto waypoints = active.intermediate_waypoints;
    waypoints.push_back(goal);
    return {active.id, active.revision, std::move(waypoints), Trajectory(std::move(data)),
            result.degraded, std::move(result.detail), result.whole_flight_evaluated,
            result.planner_reason};
  } catch (const MMPError&) {
    throw;
  } catch (const std::invalid_argument& e) {
    throw MMPError(ErrorCode::invalid_request, e.what());
  } catch (const std::exception& e) {
    throw MMPError(ErrorCode::planning_failed, e.what());
  }
}

}  // namespace mmp_algorithm
