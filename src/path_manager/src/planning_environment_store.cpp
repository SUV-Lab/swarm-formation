#include "path_manager/planning_environment_store.h"
#include "path_manager/ros_terrain_grid.h"
#include "path_planner/risk_shape.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <malloc.h>
#include <stdexcept>
#include <utility>

namespace path_manager {

PlanningEnvironmentStore::PlanningEnvironmentStore(
    PlanningEnvironmentOptions options,
    std::shared_ptr<swarm_formation::LogManager> logger,
    std::vector<RiskZone> initial_zones)
    : options_(std::move(options)), sdf_voxel_size_(options_.sdf_voxel_size),
      sdf_voxel_size_auto_(options_.sdf_voxel_size_auto), log_manager_(std::move(logger)),
      risk_zones_raw_(std::move(initial_zones)), yaw_rng_(options_.yaw_seed)
{
    if (!log_manager_) throw std::invalid_argument("environment logger is null");
    if (options_.dynamic_influence_radius > sdf_manager_.influenceRadius())
        sdf_manager_.setInfluenceRadius(options_.dynamic_influence_radius);
    refreshRisk();
}

terrain_risk::Settings PlanningEnvironmentStore::riskSettings(double clearance) const
{
    return {options_.risk_terrain_mask_enable, options_.risk_grounded,
            options_.risk_mask_radial_step, options_.risk_mask_softness, clearance};
}

const terrain_risk::Mask *PlanningEnvironmentStore::riskMask(size_t zone) const
{
    return zone < terrain_risk_masks_.size() ? &terrain_risk_masks_[zone] : nullptr;
}

void PlanningEnvironmentStore::refreshRisk()
{
    refreshEffectiveRiskZones();
    rebuildTerrainRiskMasks();
}

void PlanningEnvironmentStore::refreshSearchRiskZones()
{
    astar_risks_.clear();
    astar_risks_.reserve(risk_zones_.size());
    for (const auto &zone : risk_zones_)
        astar_risks_.push_back({zone.center, zone.reach, zone.peak,
                              zone.reach * options_.risk_vertical_ratio});
}


void PlanningEnvironmentStore::refreshEffectiveRiskZones()
{
    ++zone_policy_generation_;  // [S13] any zone/terrain re-derivation
                                // invalidates every outstanding snapshot
    risk_zones_ = risk_zones_raw_;
    if (risk_centers_resolved_ || !options_.risk_zone_agl || risk_zones_.empty()) return;
    if (!terrain_data_.valid) {
        // No DEM yet: raw z is used as-is; setTerrainData() re-derives.
        if (log_manager_) {
            log_manager_->infof(
                "[RISK-ZONE] AGL grounding deferred until DEM arrives "
                "(%zu zones)", risk_zones_.size());
        }
        return;
    }
    for (size_t zi = 0; zi < risk_zones_.size(); ++zi) {
        auto &tz = risk_zones_[zi];
        const double z_agl = risk_zones_raw_[zi].center.z();
        // Same water/off-DEM rule as groundedCenter: sea level is 0.
        double base = 0.0;
        const float h = terrain_data_.getElevation(tz.center.x(),
                                                   tz.center.y());
        if (std::isfinite(h) && h > 0.0f) base = static_cast<double>(h);
        tz.center.z() = base + z_agl;
        if (log_manager_) {
            log_manager_->infof(
                "[RISK-ZONE] zone[%zu] grounded: DEM h=%.2f + source height "
                "%.2f -> source z=%.2f", zi, base, z_agl, tz.center.z());
            if (z_agl > 2.0) {
                log_manager_->warnf(
                    "[RISK-ZONE] zone[%zu] source height %.1f units = %.0f m "
                    "AGL — looks like an absolute altitude or a metres "
                    "value (frame is 1 unit = 100 m)", zi, z_agl,
                    100.0 * z_agl);
            }
        }
    }
}

double PlanningEnvironmentStore::ellipsoidRadius(const RiskZone &zone,
                                        const Eigen::Vector3d &pos) const
{
    if (!(zone.reach > 0.0) || !(options_.risk_vertical_ratio > 0.0))
        return std::numeric_limits<double>::infinity();
    // CONTRACT: rv (vertical semi-axis) MUST match the value the optimizer and
    // heatmap use — oz.vertical_reach = zone.reach * options_.risk_vertical_ratio. All
    // three recompute it independently today. If a per-zone vertical override
    // is ever added, thread zone.vertical_reach through HERE and the heatmap so
    // the rendered/penalized moat geometry cannot silently diverge.
    const double rv = zone.reach * options_.risk_vertical_ratio;
    const Eigen::Vector3d d = pos - zone.center;
    return std::sqrt(d.head<2>().squaredNorm() /
                         (zone.reach * zone.reach) +
                     d.z() * d.z() / (rv * rv));
}

void PlanningEnvironmentStore::rebuildTerrainRiskMasks()
{
    terrain_risk_masks_.assign(risk_zones_.size(), terrain_risk::Mask{});

    if (!options_.risk_terrain_mask_enable || !terrain_data_.valid ||
        risk_zones_.empty()) {
        if (log_manager_ && !risk_zones_.empty()) {
            log_manager_->infof(
                "[RISK-MASK] terrain masking %s; publishing ideal fallback (%zu zones)",
                options_.risk_terrain_mask_enable ? "waiting for DEM" : "disabled",
                risk_zones_.size());
        }
        return;
    }

    size_t total_samples = 0;
    const auto settings = riskSettings(0.0);
    for (size_t zi = 0; zi < risk_zones_.size(); ++zi) {
        const auto &zone = risk_zones_[zi];
        if (!(zone.reach > 0.0)) continue;

        terrain_risk::Mask &mask = terrain_risk_masks_[zi];
        auto built = terrain_risk::buildMask(
            zone, terrain_data_, settings, std::move(mask));
        mask = std::move(built.mask);
        if (built.source_at_or_below_ground && log_manager_) {
            log_manager_->warnf(
                "[RISK-MASK] zone[%zu] source z=%.2f is at/below DEM %.2f; "
                "center.z is used literally as the source height",
                zi, zone.center.z(), static_cast<double>(built.source_ground));
        }
        total_samples += mask.shadow_ceiling.size();
        if (log_manager_) {
            log_manager_->infof(
                "[RISK-MASK] zone[%zu] horizon ready: %d azimuth x %d range "
                "(dr=%.3f, R=%.1f)",
                zi, mask.angular_count, mask.radial_count,
                mask.radial_step, zone.reach);
        }
    }
    if (log_manager_) {
        log_manager_->infof(
            "[RISK-MASK] built %zu terrain-horizon samples for %zu zones "
            "(soft edge %.3f z-units)",
            total_samples, risk_zones_.size(), options_.risk_mask_softness);
    }
}

Eigen::Vector3d PlanningEnvironmentStore::groundedCenter(const Eigen::Vector3d& center,
                                            double half_height) const
{
    if (!options_.obstacle_ground_snap) return center;
    double base = 0.0;  // sea level
    if (terrain_data_.valid) {
        const float h = terrain_data_.getElevation(center.x(), center.y());
        if (std::isfinite(h) && h > 0.0f) base = static_cast<double>(h);
    }
    Eigen::Vector3d out = center;
    out.z() = base + half_height;
    return out;
}

uint64_t PlanningEnvironmentStore::riskZoneFingerprint() const
{
    // Order-sensitive on purpose: a reordered set is a different set to the
    // searcher, which indexes policy by position. Bit patterns rather than
    // rounded values, so a change too small to print is still a change.
    uint64_t h = 1469598103934665603ull;   // FNV-1a
    const auto mix = [&h](uint64_t v) {
        h ^= v;
        h *= 1099511628211ull;
    };
    const auto mixd = [&mix](double d) {
        uint64_t bits;
        static_assert(sizeof(bits) == sizeof(d), "double must be 64-bit");
        std::memcpy(&bits, &d, sizeof(bits));
        mix(bits);
    };
    mix(risk_zones_.size());
    for (const auto &z : risk_zones_) {
        mixd(z.center.x()); mixd(z.center.y()); mixd(z.center.z());
        mixd(z.reach); mixd(z.peak);
    }
    return h;
}

namespace {
bool gridShape(const Eigen::Vector3d &extent, double xy, double z, Eigen::Vector3i &shape)
{
    if (!(xy > 0.0 && z > 0.0) || !std::isfinite(xy) || !std::isfinite(z)) return false;
    for (int axis = 0; axis < 3; ++axis) {
        const double pitch = axis == 2 ? z : xy;
        const double cells = std::ceil(extent[axis] / pitch);
        if (!(cells > 0.0 && cells <= std::numeric_limits<int>::max())) return false;
        shape[axis] = std::max(8, static_cast<int>(cells));
        // buildEmpty also stores the largest physical extent as a float.
        if (shape[axis] * pitch > std::numeric_limits<float>::max()) return false;
    }
    return true;
}
}  // namespace

bool PlanningEnvironmentStore::buildSDFForBounds(const Eigen::Vector3d &lo,
                                    const Eigen::Vector3d &hi)
{
    const double res = sdf_voxel_size_;
    const double res_z = options_.sdf_voxel_z;
    Eigen::Vector3i shape;
    if (!gridShape(hi - lo, res, res_z, shape)) {
        log_manager_->warnf("buildSDFForBounds: invalid or unrepresentable grid");
        return false;
    }
    const int nx = shape.x(), ny = shape.y(), nz = shape.z();

    // NOTE: no occupancy grid is materialized. Terrain and static geometry
    // are never voxelised here (see below), so the grid was PROVABLY all-zero
    // — yet vector-init + the emptiness scan committed nx*ny*nz bytes
    // (~5.8 GB on a 30 m corridor) just for SDFManager to notice it was
    // empty and discard it. buildEmpty() takes that exact path directly.

    // Terrain is NOT voxelised into the SDF any more. It is handled as a 2.5D
    // heightmap (terrain_data_.getElevation, EXACT z) directly by the front end
    // (checkOccupancy_esdf) and the optimizer (heightmap terrain term). Baking
    // the DEM into 3D voxels quantised terrain z to sdf_voxel_z (~10 m) so it
    // under-saw hills, AND double-counted terrain against the heightmap term
    // (SDF-terrain + heightmap both firing -> line-search blowup on tall maps).
    // So the static SDF now holds ONLY geometry obstacles (added as patches
    // after the build): small, box-only, and terrain-precise everywhere.
    if (!terrain_data_.valid) {
        log_manager_->infof("SDF: terrain_data_ INVALID (heightmap terrain unavailable)");
    }

    // NOTE: ground and virtual ceiling are NOT voxelised here. Folding them
    // into the SDF would drag the clearance band above/below the actual
    // plane, so the trajectory would be pushed off a `-0.1` floor by up to
    // `obstacle_clearance` metres. Instead they are enforced as hard
    // half-space constraints inside the optimizer (sdfGradCostP), which
    // applies a unit upward/downward gradient only when the query point
    // crosses the plane — no clearance band, no lateral contamination.

    const Eigen::Vector3d current_voxel = sdf_manager_.voxelSizes();
    if (!sdf_manager_.isInitialized() ||
        std::abs(current_voxel.x() - res) > 1e-12 ||
        std::abs(current_voxel.y() - res) > 1e-12 ||
        std::abs(current_voxel.z() - res_z) > 1e-12) {
        if (!sdf_manager_.initialize(res, res_z)) {
            log_manager_->warnf(
                "buildSDFForBounds: SDF initialization failed");
            return false;
        }
    }
    bool ok = sdf_manager_.buildEmpty(nx, ny, nz, lo);
    if (ok) {
        log_manager_->infof("SDF built: shape=(%d,%d,%d) voxel=(%.2f,%.2f,%.2f) blocks=%zu",
            nx, ny, nz, res, res, res_z, sdf_manager_.numAllocatedBlocks());
    }
    return ok;
}

bool PlanningEnvironmentStore::terrainBounds(Eigen::Vector3d* lo, Eigen::Vector3d* hi)
{
    if (!terrain_data_.valid) return false;
    *lo = terrain_bbox_lo_;
    *hi = terrain_bbox_hi_;
    return true;
}

double PlanningEnvironmentStore::shadowCeiling(size_t zone, const Eigen::Vector3d &pos) const
{
    return terrain_risk::shadowCeiling(riskMask(zone), options_.risk_terrain_mask_enable, pos);
}
double PlanningEnvironmentStore::groundedZ(const Eigen::Vector3d &pos,
                                            double clearance, double *derivative) const
{
    return terrain_risk::groundedZ(terrain_data_, riskSettings(clearance), pos, derivative);
}
double PlanningEnvironmentStore::visibilityValue(size_t zone, const Eigen::Vector3d &pos,
                                                   double clearance) const
{
    return terrain_risk::visibilityValue(riskMask(zone), terrain_data_, riskSettings(clearance), pos);
}
double PlanningEnvironmentStore::visibility(size_t zone, const Eigen::Vector3d &pos,
                                              double clearance, Eigen::Vector3d *gradient) const
{
    return terrain_risk::visibility(riskMask(zone), terrain_data_, riskSettings(clearance), pos, gradient);
}
double PlanningEnvironmentStore::riskValue(size_t zone_index, const Eigen::Vector3d &pos,
                                            double clearance) const
{
    if (zone_index >= risk_zones_.size()) return 0.0;
    const auto &zone = risk_zones_[zone_index];
    const double q = ellipsoidRadius(zone, pos);
    if (!(q < 1.0)) return 0.0;
    return std::min(zone.peak * mmp::risk::shape(q) *
                        visibilityValue(zone_index, pos, clearance),
                    mmp::risk::kMoatCap);
}


TerrainUpdate PlanningEnvironmentStore::ingestTerrain(const grid_map_msgs::msg::GridMap::SharedPtr &msg) {
    TerrainUpdate update;
    if (!msg) {
        log_manager_->warnf("Received null terrain GridMap");
        return update;
    }

    // Validate the entire representation before changing auto resolution,
    // generation, queued obstacles or the last accepted map. This shares the
    // value API's checks without making another copy of the elevation array.
    const auto inspection = inspectTerrainGrid(msg);
    if (inspection.update == TerrainGridUpdate::REJECTED) {
        log_manager_->warnf("Invalid terrain GridMap: %s", inspection.detail.c_str());
        return update;
    }
    update.had_terrain = terrain_data_.valid;

    // world=none is published as an empty GridMap. It is an explicit state
    // transition, not a malformed update: keeping the previous DEM here while
    // RViz clears it would make the displayed terrain/risk field disagree with
    // the one used for planning.
    if (inspection.update == TerrainGridUpdate::CLEAR) {
        const uint64_t next_generation = terrain_data_.generation + 1;
        terrain_data_ = TerrainData{};
        terrain_data_.generation = next_generation;
        sdf_built_ = false;
        terrain_frame_id_.clear();
        // Every obstacle patch was tied to the old map/grid (including
        // terrain-grounded z and infinite-column bounds), so it cannot safely
        // survive an explicit world clear.
        if (sdf_manager_.numActiveObstacles() > 0 ||
            !obstacles_.empty() || !pending_obstacles_.empty()) {
            clearObstacles();
            update.obstacles_cleared = true;
        }
        // Invalidate the old grid itself as well as PathManager's latch.
        // Otherwise hasData() stays true and an obstacle added while no world
        // is loaded is immediately grounded at sea level, then survives the
        // next DEM load instead of being deferred and re-grounded.
        if (sdf_manager_.hasData() &&
            !sdf_manager_.initialize(sdf_voxel_size_, options_.sdf_voxel_z)) {
            log_manager_->warnf(
                "[TERRAIN] failed to invalidate SDF grid after world clear");
        }

        update.kind = TerrainUpdateKind::CLEARED;
        return update;
    }

    // Compute the candidate bounds before touching the live grid, auto
    // resolution or deferred obstacles. Reuse the extrema for the alignment
    // diagnostic and SDF instead of scanning a large DEM twice.
    const auto& elev_data = msg->data[inspection.elevation_layer];
    TerrainData candidate;
    candidate.cols = elev_data.layout.dim[0].size;
    candidate.rows = elev_data.layout.dim[1].size;
    candidate.resolution = msg->info.resolution;
    candidate.length_x = msg->info.length_x;
    candidate.length_y = msg->info.length_y;
    candidate.origin_x = msg->info.pose.position.x - candidate.length_x / 2.0;
    candidate.origin_y = msg->info.pose.position.y - candidate.length_y / 2.0;
    const bool geometry_changed = terrain_data_.valid &&
        (std::abs(terrain_data_.resolution - candidate.resolution) > 1e-9 ||
         std::abs(terrain_data_.length_x - candidate.length_x) > 1e-6 ||
         std::abs(terrain_data_.length_y - candidate.length_y) > 1e-6 ||
         std::abs(terrain_data_.origin_x - candidate.origin_x) > 1e-6 ||
         std::abs(terrain_data_.origin_y - candidate.origin_y) > 1e-6);
    const bool start_auto = !sdf_voxel_size_auto_ && sdf_voxel_size_ <= 0.0 &&
                            candidate.resolution > 1e-6;
    const bool track_cell = start_auto || (sdf_voxel_size_auto_ &&
                            (candidate.resolution > 1e-6 || geometry_changed));
    const double voxel = track_cell ? candidate.resolution : sdf_voxel_size_;

    // The grid axes are mirrored. Expand the two opposite cell centres
    // by half a cell so obstacles on the outer half-cell remain in bounds.
    const double half = 0.5 * candidate.resolution;
    Eigen::Vector3d lower = candidate.terrainToWorld(candidate.cols-1, candidate.rows-1, 0);
    Eigen::Vector3d upper = candidate.terrainToWorld(0, 0, 0);
    lower.head<2>().array() -= half;
    upper.head<2>().array() += half;
    float minimum = 0.0f, peak = -std::numeric_limits<float>::infinity();
    size_t peak_index = 0;
    const size_t cells = static_cast<size_t>(candidate.cols) * candidate.rows;
    for (size_t i = 0; i < cells; ++i) {
        const float e = elev_data.data[i];
        if (!std::isfinite(e)) continue;
        minimum = std::min(minimum, e);
        if (e > peak) { peak = e; peak_index = i; }
    }
    lower.z() = minimum;
    upper.z() = (std::isfinite(peak) ? static_cast<double>(peak) : 0.0) + 30.0;
    Eigen::Vector3i shape;
    if (!gridShape(upper - lower, voxel, options_.sdf_voxel_z, shape)) {
        log_manager_->warnf("[TERRAIN] rejected unrepresentable SDF bounds");
        return update;
    }
    sdf_voxel_size_ = voxel;
    if (start_auto) {
        sdf_voxel_size_auto_ = true;
        log_manager_->infof("[SDF] xy voxel auto-set to DEM cell: %.3f units", voxel);
    }

    // A crop change is not an obstacle-clear command. Within the same map
    // coordinate frame, preserve authored inputs and re-ground them on this
    // DEM, including a same-geometry elevation update. A distinct frame or an
    // explicit empty world does clear them: coordinates cannot be carried
    // across an unidentified transform. Publishers which redefine an existing
    // frame name must explicitly clear the world first.
    {
        const bool frame_changed = terrain_data_.valid &&
            terrain_frame_id_ != msg->header.frame_id;
        if (geometry_changed) {
            log_manager_->warnf(
                "[TERRAIN] map geometry changed (res %.4f->%.4f, origin (%.1f,%.1f)->(%.1f,%.1f)) "
                "— rebuilding SDF grid and terrain bbox",
                terrain_data_.resolution, msg->info.resolution,
                terrain_data_.origin_x, terrain_data_.origin_y,
                candidate.origin_x, candidate.origin_y);
        }
        if (frame_changed) {
            log_manager_->warnf("[TERRAIN] coordinate frame changed '%s' -> '%s' — "
                                "clearing authored obstacle inputs",
                                terrain_frame_id_.c_str(), msg->header.frame_id.c_str());
            update.obstacles_cleared = !obstacles_.empty() || !pending_obstacles_.empty() ||
                sdf_manager_.numActiveObstacles() > 0;
            clearObstacles();
        } else if (!obstacles_.empty()) {
            requeueObstaclesForTerrain();
            update.obstacles_requeued = true;
        }
        // The height range can change even if XY geometry did not. Rebuild
        // the derived grid/bounds before replaying the retained raw inputs.
        sdf_built_ = false;
        terrain_frame_id_ = msg->header.frame_id;
    }

    terrain_bbox_lo_ = lower;
    terrain_bbox_hi_ = upper;
    terrain_data_.cols = candidate.cols;
    terrain_data_.rows = candidate.rows;
    terrain_data_.resolution = candidate.resolution;
    terrain_data_.length_x = candidate.length_x;
    terrain_data_.length_y = candidate.length_y;
    terrain_data_.origin_x = candidate.origin_x;
    terrain_data_.origin_y = candidate.origin_y;
    terrain_data_.elevation = elev_data.data;
    terrain_data_.valid = true;
    // Invalidate the ELEV-MEMO: a same-geometry re-crop reuses the buffer, so
    // the memo (keyed on generation) must see a new value or it serves stale
    // samples from the previous crop.
    ++terrain_data_.generation;

    // Return freed arenas to the OS after a map swap. Alternating small/large
    // corridor crops re-allocate every big grid (elevation, FM2 fields) at a
    // different size each epoch; glibc keeps the fragmented arenas and
    // manager RSS ratcheted ~+100 MB per revisit (measured; same-size
    // re-crops stay flat). One trim per terrain message is microseconds.
    malloc_trim(0);

    log_manager_->infof("Terrain data loaded: %dx%d, resolution=%.3f, origin=(%.2f,%.2f), center=(%.2f,%.2f)",
        terrain_data_.cols, terrain_data_.rows, terrain_data_.resolution,
        terrain_data_.origin_x, terrain_data_.origin_y,
        msg->info.pose.position.x, msg->info.pose.position.y);

    // ALIGNMENT SELF-CHECK: terrainToWorld uses the cell-CENTRE convention,
    // which provably matches the grid_map_rviz_plugin mesh (wx = L-(row+.5)res).
    // Sampling the peak cell's world position back through getElevation must
    // therefore return the peak value exactly (bilinear at an exact node).
    // Before the half-cell fix this read the average of the 4 shifted
    // neighbours instead (delta up to the full cell-to-cell relief, ~114 m
    // horizontal displacement) — a nonzero delta here means the sampled
    // surface is offset from the rendered terrain.
    if (std::isfinite(peak)) {
        const int pc = static_cast<int>(peak_index / candidate.rows);
        const int pr = static_cast<int>(peak_index % candidate.rows);
        const Eigen::Vector3d w = terrain_data_.terrainToWorld(pc, pr, peak);
        const float back = terrain_data_.getElevation(w.x(), w.y());
        log_manager_->infof(
            "[TERRAIN-ALIGN] peak cell (c=%d,r=%d) h=%.4f -> world (%.2f,%.2f) "
            "-> getElevation=%.4f delta=%.4f %s",
            pc, pr, peak, w.x(), w.y(), back, back - peak,
            std::abs(back - peak) < 1e-3 ? "(ALIGNED)" : "(MISALIGNED!)");
    }

    update.kind = TerrainUpdateKind::REPLACED;
    return update;
}

bool PlanningEnvironmentStore::ensureTerrainDistanceField()
{
    if (sdf_built_) return true;
    Eigen::Vector3d lo, hi;
    if (!terrainBounds(&lo, &hi) || !buildSDFForBounds(lo, hi)) return false;
    sdf_built_ = true;
    return true;
}

bool PlanningEnvironmentStore::ensureDistanceField(
    const Eigen::Vector3d &mission_lower, const Eigen::Vector3d &mission_upper)
{
    if (sdf_built_) return true;
    Eigen::Vector3d lo = mission_lower, hi = mission_upper;
    Eigen::Vector3d terrain_lo, terrain_hi;
    const bool full_world = terrain_data_.valid && terrainBounds(&terrain_lo, &terrain_hi);
    if (full_world) { lo = terrain_lo; hi = terrain_hi; }
    if (!buildSDFForBounds(lo, hi)) return false;
    if (full_world) sdf_built_ = true;
    return true;
}

std::vector<PendingEnvironmentObstacle> PlanningEnvironmentStore::takePendingObstacles()
{
    std::vector<PendingEnvironmentObstacle> pending;
    if (sdf_manager_.hasData()) pending.swap(pending_obstacles_);
    return pending;
}

void PlanningEnvironmentStore::clearObstacles()
{
    sdf_manager_.clearObstacles();
    obstacles_.clear();
    pending_obstacles_.clear();
    log_manager_->infof("Dynamic obstacles cleared");
}

bool PlanningEnvironmentStore::replaceObstacles(
    const std::vector<PendingEnvironmentObstacle> &requests)
{
    if (!sdf_manager_.hasData() || (terrain_data_.valid && !sdf_built_)) return false;
    for (const auto &request : requests) {
        if (!request.center.allFinite() ||
            (request.has_yaw && !std::isfinite(request.yaw))) return false;
        if (request.is_box) {
            if (!request.size.allFinite() || !(request.size.array() > 0.0).all()) return false;
        } else if (!std::isfinite(request.radius) || !(request.radius > 0.0) ||
                   !std::isfinite(2.0 * request.radius)) return false;
        const double half_height = request.is_box ? 0.5 * request.size.z() : request.radius;
        const auto center = groundedCenter(request.center, half_height);
        const Eigen::Vector3d extent = request.is_box ? request.size :
            Eigen::Vector3d::Constant(request.radius);
        if (!center.allFinite() || !(center + extent).allFinite() ||
            !(center - extent).allFinite()) return false;
    }
    const auto count = obstacles_.size();
    const auto rng = yaw_rng_;
    try {
        obstacles_.reserve(count + requests.size());
        for (const auto &request : requests) {
            if (installObstacle(request) < 0) throw std::runtime_error("obstacle installation failed");
        }
    } catch (const std::exception &) {
        for (size_t i = count; i < obstacles_.size(); ++i)
            sdf_manager_.removeObstacle(obstacles_[i].id);
        obstacles_.resize(count);
        yaw_rng_ = rng;
        return false;
    }
    for (size_t i = 0; i < count; ++i) sdf_manager_.removeObstacle(obstacles_[i].id);
    obstacles_.erase(obstacles_.begin(), obstacles_.begin() + count);
    pending_obstacles_.clear();
    return true;
}

void PlanningEnvironmentStore::requeueObstaclesForTerrain()
{
    // Construct the replacement queue before mutating the live set. Existing
    // spawns precede requests which have not yet acquired a heading.
    std::vector<PendingEnvironmentObstacle> replay;
    replay.reserve(obstacles_.size() + pending_obstacles_.size());
    for (const auto &obstacle : obstacles_) replay.push_back(obstacle.authored);
    replay.insert(replay.end(), pending_obstacles_.begin(), pending_obstacles_.end());
    sdf_manager_.clearObstacles();
    obstacles_.clear();
    pending_obstacles_.swap(replay);
    log_manager_->infof("[TERRAIN] retained %zu authored obstacle(s) for re-grounding",
                        pending_obstacles_.size());
}

size_t PlanningEnvironmentStore::installPendingObstacles()
{
    if (pending_obstacles_.empty()) return 0;
    if (!sdf_manager_.hasData() || (terrain_data_.valid && !sdf_built_)) {
        throw std::runtime_error("accepted obstacle inputs remain pending: SDF is not ready");
    }
    size_t installed = 0;
    try {
        for (; installed < pending_obstacles_.size(); ++installed) {
            if (installObstacle(pending_obstacles_[installed]) < 0) {
                throw std::runtime_error("accepted obstacle replay failed; remaining inputs retained");
            }
        }
    } catch (...) {
        pending_obstacles_.erase(pending_obstacles_.begin(),
                                 pending_obstacles_.begin() + installed);
        throw;
    }
    pending_obstacles_.clear();
    return installed;
}

int PlanningEnvironmentStore::installObstacle(const PendingEnvironmentObstacle &request)
{
    if (!sdf_manager_.hasData()) return -1;
    const double half_height = request.is_box ? 0.5 * request.size.z() : request.radius;
    const Eigen::Vector3d gcenter = groundedCenter(request.center, half_height);
    const double diameter = 2.0 * request.radius;
    const Eigen::Vector3d size = request.is_box ? request.size
        : Eigen::Vector3d(diameter, diameter, diameter);
    // Replaying a spawn consumes no RNG. Generate a new spawn's heading on a
    // copy so an installation failure cannot alter the following request.
    auto next_rng = yaw_rng_;
    const double yaw = request.has_yaw ? request.yaw :
        std::uniform_real_distribution<double>(0.0, 6.283185307179586)(next_rng);
    path_planner::sdf::PrimitiveSpec spec;
    spec.kind = request.is_box ? path_planner::sdf::PrimitiveKind::kCube
                               : path_planner::sdf::PrimitiveKind::kSphere;
    spec.center = gcenter;
    spec.size = size;
    if (request.is_box) spec.yaw = yaw;
    const int id = sdf_manager_.addObstacle(spec);
    if (id < 0) {
        log_manager_->errorf("Dynamic obstacle installation failed; input retained by replay caller");
        return -1;
    }
    auto authored = request;
    authored.has_yaw = true;
    authored.yaw = yaw;
    obstacles_.push_back({id, gcenter, size, request.is_box, request.model, yaw,
                          std::move(authored)});
    if (!request.has_yaw) yaw_rng_ = next_rng;
    log_manager_->infof("Dynamic %s added: id=%d center=(%.2f,%.2f,%.2f) "
                        "yaw=%.2f (request z=%.2f), total=%zu%s",
                        request.is_box ? "box" : "sphere", id,
                        gcenter.x(), gcenter.y(), gcenter.z(), yaw,
                        request.center.z(), sdf_manager_.numActiveObstacles(),
                        request.has_yaw ? " [retained spawn]" : "");
    return id;
}


int PlanningEnvironmentStore::addSphere(const Eigen::Vector3d& center, double radius,
                                  const std::string& model)
{
    if (!center.allFinite() || !std::isfinite(radius) || !(radius > 0.0)) {
        log_manager_->warnf("addDynamicSphere: center must be finite and radius positive and finite");
        return -1;
    }
    if (!sdf_manager_.hasData() || (terrain_data_.valid && !sdf_built_)) {
        // Defer: the SDF (ESDF) is built lazily on the first plan. Without a
        // cache it is not ready yet, so queue and add once it exists.
        pending_obstacles_.push_back({false, center,
            Eigen::Vector3d(radius, radius, radius), radius, model});
        log_manager_->infof("addDynamicSphere: SDF not ready, deferred "
                            "(center=%.2f,%.2f,%.2f r=%.2f)",
                            center.x(), center.y(), center.z(), radius);
        return -2;  // deferred (not an error)
    }
    return installObstacle({false, center, Eigen::Vector3d(radius, radius, radius), radius, model});
}

int PlanningEnvironmentStore::addBox(const Eigen::Vector3d& center, const Eigen::Vector3d& size,
                               const std::string& model)
{
    if (!center.allFinite() || !size.allFinite() || !(size.array() > 0.0).all()) {
        log_manager_->warnf("addDynamicBox: center must be finite and size positive and finite");
        return -1;
    }
    if (!sdf_manager_.hasData() || (terrain_data_.valid && !sdf_built_)) {
        // Defer until the SDF is built (see addDynamicSphere).
        pending_obstacles_.push_back({true, center, size, 0.0, model});
        log_manager_->infof("addDynamicBox: SDF not ready, deferred "
                            "(center=%.2f,%.2f,%.2f)",
                            center.x(), center.y(), center.z());
        return -2;  // deferred (not an error)
    }
    return installObstacle({true, center, size, 0.0, model});
}

bool PlanningEnvironmentStore::setRiskZones(const std::vector<RiskZone>& zones)
{
    return setRiskZonesImpl(zones, false);
}

bool PlanningEnvironmentStore::setResolvedRiskZones(const std::vector<RiskZone>& zones)
{
    return setRiskZonesImpl(zones, true);
}

bool PlanningEnvironmentStore::setRiskZonesImpl(const std::vector<RiskZone>& zones,
                                              bool resolved)
{
    // [PA-7] ATOMIC REJECTION: refuse the SET, not the offending member.
    // Keeping the survivors would delete a declared hazard from the field and
    // the planner would route through it with nothing on record. Refusing
    // leaves the previous known-good set in force and says why.
    size_t bad = 0;
    for (size_t i = 0; i < zones.size(); ++i) {
        const auto &z = zones[i];
        const bool geom_ok = std::isfinite(z.center.x()) &&
                             std::isfinite(z.center.y()) &&
                             std::isfinite(z.center.z()) &&
                             std::isfinite(z.reach) && z.reach > 0.0;
        if (!geom_ok || !mmp::risk::isValidPeak(z.peak)) {
            ++bad;
            if (log_manager_) {
                log_manager_->errorf(
                    "setRiskZonesRuntime: zone #%zu REJECTED "
                    "center=(%.3f,%.3f,%.3f) reach=%.3f peak=%.3f — peak must "
                    "be finite and in (0, 1], reach finite and > 0",
                    i, z.center.x(), z.center.y(), z.center.z(), z.reach,
                    z.peak);
            }
        }
    }
    if (bad > 0) {
        if (log_manager_) {
            log_manager_->errorf(
                "setRiskZonesRuntime: REJECTING the whole update — %zu of %zu "
                "zones invalid. Active set unchanged at %zu.",
                bad, zones.size(), risk_zones_.size());
        }
        return false;
    }

    // The adapter rebinds search/optimizer consumers after this replacement.
    risk_zones_raw_ = zones;
    risk_centers_resolved_ = resolved;
    refreshRisk();
    if (log_manager_) {
        log_manager_->infof(
            "[risk_zones] runtime update: %zu zones now active",
            risk_zones_.size());
        for (size_t i = 0; i < risk_zones_.size(); ++i) {
            const auto& tz = risk_zones_[i];
            log_manager_->infof(
                "  zone[%zu] center=(%.1f,%.1f,%.1f) reach=%.1f peak=%.2f",
                i, tz.center.x(), tz.center.y(), tz.center.z(),
                tz.reach, tz.peak);
        }
    }
    return true;
}

}  // namespace path_manager
