// [CHAIN] Stage-1 experiment harness: baseline vs N-segment chained plan,
// headless, on a synthetic mission-scale DEM. Drives SegmentChainPlanner
// directly (no FSM, no RViz, no terrain server) with the REAL production
// parameter set loaded from optimizer_params.yaml, then audits the stitched
// trajectory's EVERY piece junction — internal MINCO joints and chain seams
// alike — for P/V/A continuity. A seam that broke shows up here as a junction
// whose left-piece end state disagrees with the right-piece start state;
// MINCO's own joints sit at solver noise (~1e-12), so one threshold covers
// both.
//
// Run inside the dev container from the workspace root:
//   ./install/path_manager/lib/path_manager/chain_experiment_test \
//       [optimizer_params.yaml] [segments] [segdiff]
// Optional literals (any order after the first two args):
//   segdiff  — stage-2 per-segment requirement overrides: segment 1 prices
//              time 4x (optimization/weight_time=1000), the last segment
//              lowers its speed ceiling (optimization/max_vel=1.8). The
//              [CHAIN-REPORT] mean-speed column shows the differentiation;
//              the seam audit must stay at solver noise regardless.
//   auto     — [AUTO-N] chain/segments=0: N sized from the mission's piece
//              count (target forced to 6 pieces/segment so the 13-piece
//              fixture resolves to N=2, distinct from the argv default 3).
//   autosmall— chain/segments=0 with the production target (70): the fixture
//              sits below ~1.5 targets, so the mission must NOT split and
//              the single-shot plan flies (both slots identical).
// The [CHAIN]/[CHAIN-REPORT] narrative lands in ./logs/runtime/ (LogManager
// is file-only); this binary prints the machine-checkable verdicts to stdout.
#include "empty_risk_fixture.hpp"
#include <algorithm>
#include <fcntl.h>
#include <unistd.h>
#include <sstream>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "path_planner/dyn_a_star.h"
#include "path_planner/sdf/distance_field.h"

#include "path_manager/segment_chain_planner.h"
#include "path_manager/transition_phase.h"

namespace {

int failures = 0;

void expect(bool condition, const std::string &label)
{
  std::cout << (condition ? "[OK]   " : "[FAIL] ") << label << '\n';
  if (!condition) ++failures;
}

// The FINAL-EVAL verdict is what a reader treats as the answer, and it goes
// to the log file rather than to stdout — so a claim about it has to be
// checked there. Returns false when no verdict line exists at all, which is
// itself a failure for any assertion phrased as "the verdict says X".

// Rolling-hills DEM, mission scale (1 u = 100 m): 360 x 300 u at 2 u/cell,
// crests ~1.8 u (180 m). Heights are authored through the SAME forward map
// terrainToWorld uses ([TERRAIN-FRAME] per-axis mirrors), so the planner
// samples exactly the surface written here regardless of the mirror.
grid_map_msgs::msg::GridMap::SharedPtr makeHillsMap()
{
  auto msg = std::make_shared<grid_map_msgs::msg::GridMap>();
  constexpr double kRes = 2.0;
  constexpr double kLx = 360.0, kLy = 300.0;
  constexpr int kRows = static_cast<int>(kLx / kRes);  // row spans X
  constexpr int kCols = static_cast<int>(kLy / kRes);  // col spans Y
  msg->info.resolution = kRes;
  msg->info.length_x = kLx;
  msg->info.length_y = kLy;
  msg->info.pose.position.x = kLx / 2.0;  // world spans [0, kLx] x [0, kLy]
  msg->info.pose.position.y = kLy / 2.0;
  msg->layers.push_back("elevation");
  msg->data.resize(1);
  auto &layer = msg->data.front();
  layer.layout.dim.resize(2);
  layer.layout.dim[0].label = "column_index";
  layer.layout.dim[0].size = kCols;
  layer.layout.dim[0].stride = kCols * kRows;
  layer.layout.dim[1].label = "row_index";
  layer.layout.dim[1].size = kRows;
  layer.layout.dim[1].stride = kRows;
  layer.data.assign(static_cast<size_t>(kCols) * kRows, 0.0f);
  const double ox = 0.0, oy = 0.0;
  for (int col = 0; col < kCols; ++col) {
    for (int row = 0; row < kRows; ++row) {
      const double wx = ox + kLx - (row + 0.5) * kRes;
      const double wy = oy + kLy - (col + 0.5) * kRes;
      const double h = 1.0 + 0.8 * std::sin(wx / 22.0) * std::cos(wy / 31.0);
      layer.data[static_cast<size_t>(col) * kRows + row] =
          static_cast<float>(std::max(0.0, h));
    }
  }
  return msg;
}

}  // namespace

#include <csignal>
#include <execinfo.h>
static void segvHandler(int sig)
{
  void *frames[48];
  const int n = backtrace(frames, 48);
  fprintf(stderr, "=== signal %d backtrace (%d frames) ===\n", sig, n);
  backtrace_symbols_fd(frames, n, 2);
  _exit(139);
}

// [HEAD-POLICY] plan() takes the head as one value now. These call sites
// used to assemble three booleans by hand, which is exactly the assembly
// that produced an illegal combination in production (a prescribed
// acceleration dropped because the velocity came in the scalar form).
static path_manager::StartHead mkHead(
    path_manager::StartStateSource src, const Eigen::Vector3d &p,
    const Eigen::Vector3d &v, const Eigen::Vector3d &a,
    bool acc_prescribed = false)
{
  path_manager::StartHead h;
  h.src = src;
  h.pos_u = p;
  h.vel_u = v;
  h.acc_u = a;
  h.acc_prescribed = acc_prescribed;
  return h;
}

int main(int argc, char **argv)
{
  signal(SIGSEGV, segvHandler);
  signal(SIGABRT, segvHandler);
  rclcpp::init(argc, argv);

  const std::string params =
      argc > 1 ? argv[1]
               : "src/mmp_path_planning/src/path_manager/config/"
                 "optimizer_params.yaml";
  int segments = argc > 2 ? std::atoi(argv[2]) : 3;

  bool with_segdiff = false, with_twice = false, with_failrestore = false,
       with_altcap = false, with_terminal = false, with_profilebaseline = false,
       with_profilefallback = false, with_tinyturn = false, with_route = false,
       with_par = false, with_auto = false, with_autosmall = false,
       with_tailfix = false, with_tailzero = false, with_tailacc = false,
       with_exclusive = false, with_phase = false, with_phasefall = false,
       with_phase2 = false, with_phaseweight = false, with_mergetail = false,
       with_failtail = false, with_depedge = false, with_arredge = false,
       with_departop = false, with_initfail = false, with_initok = false,
       with_synthclamp = false, with_unsafedirect = false, with_initaccfail = false,
       with_initnan = false, with_arredge2 = false, with_twophase = false,
       with_pvaprobe = false, with_initceiling = false, with_handoffcap = false,
       with_overroutebad = false, with_transfallback = false, with_prefixfallback = false,
       with_tailcap = false, with_overrouteretry = false, with_badspans = false,
       with_nophasedirect = false, with_reststart = false, with_capstart = false,
       with_headsrc = false, with_legtags = false, with_legleadin = false,
       with_legmid = false, with_cutarc = false, with_transwp = false,
       with_dynprobe = false, with_fm2fail = false, with_envchange = false,
       with_stageorder = false, with_finalclear = false, with_transition = false,
       with_transitionauto = false, with_s8bounds = false;
  for (int a = 3; a < argc; ++a) {
    const std::string v(argv[a]);
    if (v == "segdiff") with_segdiff = true;
    // Full baseline profiles include manager-owned settings and thread
    // budgets, unlike the narrower route-worker profile. Re-search each
    // segment so its private front-end visibility provider is exercised.
    else if (v == "profilebaseline") {
      with_profilebaseline = true; with_twice = true;
    }
    // Force a hard-limit fallback, then run a fresh unprofiled mission in
    // the same process to detect either transient writes or leaked caps.
    else if (v == "profilefallback") {
      with_profilefallback = true; with_route = true;
      with_tailfix = true; with_failtail = true;
    }
    // terminal: appends the stage-3 prescribed helix descent after the
    // chain. The whole-trajectory junction audit then covers its internal
    // Hermite joints AND the handoff seam under the same 1e-6 threshold.
    else if (v == "terminal") with_terminal = true;
    // tinyturn: terminal with turns=0.05 — small enough that no curvature
    // hold fits and the TRIANGLE profile branch runs. The exit-heading
    // budget check below is what pins its turn arithmetic (a factor-of-2
    // error once delivered half the requested heading change, invisibly to
    // every continuity check).
    else if (v == "tinyturn") with_tinyturn = true;
    // route / par: the baseline-free contract-authoring mode, sequential
    // and threaded — the audit found the headline feature had zero test
    // coverage. Assertions reuse the whole-trajectory junction sweep plus
    // route-specific storage semantics (both slots carry the chained
    // flight).
    else if (v == "route") with_route = true;
    // [PHASE] junction-rule variants (route mode implied): phase = handoffs
    // pinned on the smooth fixture (SUCCESS, no degrade); phasefall =
    // impossible departure arc -> balanced junctions + DEGRADED(
    // PHASE_BOUNDARY_FALLBACK); phase2 = N=2 single shared handoff.
    else if (v == "phase") { with_route = true; with_phase = true; }
    else if (v == "phasefall") { with_route = true; with_phase = true; with_phasefall = true; }
    else if (v == "phase2") { with_route = true; with_phase = true; with_phase2 = true; }
    // phaseweight: arrival profile pins max_vel=1.8 (hard-max, whitelisted)
    // in ROUTE mode — the tail region must actually slow while the middle
    // cruises, proving per-worker configs reach the cost function.
    else if (v == "phaseweight") { with_route = true; with_phase = true; with_phaseweight = true; }
    // mergetail: last segment failure injected -> the MERGED span must
    // still deliver the mission's prescribed final state.
    // failtail: ALL workers fail (-1) -> the single-shot FALLBACK must
    // still deliver it (and degrade, not silently succeed).
    else if (v == "mergetail") { with_route = true; with_tailfix = true; with_mergetail = true; }
    else if (v == "failtail") { with_route = true; with_tailfix = true; with_failtail = true; }
    // [PHASE-DEP] edge-boundary rescues: depedge injects a departure solve
    // failure (one-shot) -> connector-seed retry at the SAME handoff must
    // rescue with phase semantics intact; arredge injects the arrival solve
    // failure -> the handoff moves EARLIER among screened candidates.
    // departop plans with an initial velocity OPPOSITE the route and shape-
    // checks the head region (no worm: bounded total turn, no self-cross).
    else if (v == "depedge") { with_route = true; with_phase = true; with_depedge = true; }
    else if (v == "arredge") { with_route = true; with_phase = true; with_arredge = true; }
    // [PHASE-N2] arredge2: the arrival segment fails at N=2, where ONE
    // junction serves both handoffs. Stated policy is "no arrival retry" —
    // the plan must go direct with that reason, never silently report a
    // screening failure and never mislabel a merged span.
    else if (v == "arredge2") {
      with_route = true; with_phase = true; with_phase2 = true;
      with_arredge2 = true;
    }
    // twophase: two plans in ONE process with DIFFERENT segment counts, to
    // prove no per-plan state (segments_, screened candidates) survives into
    // the next mission — the merge ladder decrements segments_ in flight.
    else if (v == "twophase") { with_route = true; with_phase = true; with_twophase = true; }
    else if (v == "departop") { with_route = true; with_phase = true; with_departop = true; }
    else if (v == "par") { with_route = true; with_par = true; }
    // twice: plan the SAME mission twice in one process. The second baseline
    // must still use mission-wide settings, with identical duration/pieces.
    else if (v == "twice") with_twice = true;
    // failrestore: seg2 gets an unflyable ceiling (0.5 u/s = 50 m/s, far
    // below stall) so a segment run FAILS mid-chain with a private profile;
    // the chain must fall back to the baseline and the next plan must use
    // unchanged mission settings (verified by its baseline).
    else if (v == "failrestore") with_failrestore = true;
    // altcap: overrides one of the four PathManager-consumed optimization/*
    // values (alt_cap_headroom) on seg2 — the [ALT] z-band log line for
    // that solve shifts by +0.8 u without changing shared parameters.
    else if (v == "altcap") with_altcap = true;
    // auto / autosmall: [AUTO-N] mission-sized segment count — see the
    // usage block above for what each one pins.
    else if (v == "auto") with_auto = true;
    else if (v == "autosmall") with_autosmall = true;
    // [PHASE] tail-boundary variants: tailfix (prescribed final vel+acc,
    // 1e-8 arrival tolerance — observed 1e-13, the slack is test headroom),
    // tailzero (sub-stall final speed: FAILED by default, DEGRADED with the
    // relaxation opt-in), tailacc (acceleration-only prescription rides the
    // level entry).
    else if (v == "tailfix") with_tailfix = true;
    // A prescribed velocity above the segment ceiling must remain prescribed.
    else if (v == "tailcap") { with_tailfix = true; with_segdiff = true; with_tailcap = true; }
    else if (v == "prefixfallback") { with_route = true; with_prefixfallback = true; }
    // exclusive: terminal geometry toggled ON while the mission prescribes
    // the final state — the guard must skip the helix, so the prescribed
    // tail (tailfix checks) is still the trajectory's true end.
    else if (v == "exclusive") { with_tailfix = true; with_exclusive = true; }
    else if (v == "tailzero") with_tailzero = true;
    else if (v == "tailacc") with_tailacc = true;
    // [ENVELOPE] contract-1 entry-validation variants. initfail: commanded
    // initial velocity OUTSIDE the validity cone (γ = 32° > 30°) — must
    // FAIL(INITIAL_MODE_UNSUPPORTED) at plan entry with NO front-end or
    // optimizer work (proven by the armed fault injection staying armed).
    // initok: same shape at γ = 7° — proceeds normally through the phase
    // machinery. synthclamp: where the [STALL-FLOOR] clamp may and may not
    // reach — a SYNTHESIZED sub-floor start is REFUSED (its speed is the
    // mission's own initial_speed; only the direction was ours), a flyable
    // synthesized start plans, and a TRAJECTORY-DERIVED sub-floor head is
    // still clamped and flies (that state this stack authored itself).
    // unsafedirect: the phase-mode direct
    // fallback vs the flight fitness gate — passes under the default budget
    // (DEGRADED), FAILS(DIRECT_FALLBACK_UNSAFE) under an impossible one.
    else if (v == "initfail") { with_route = true; with_phase = true; with_initfail = true; }
    // initaccfail: lawful velocity (180 m/s level) but a commanded
    // acceleration only ~51 g of lateral load could deliver — the full-PVA
    // judgment (inverse dynamics) must reject what the velocity screen
    // alone would certify.
    else if (v == "initaccfail") { with_route = true; with_phase = true; with_initaccfail = true; }
    // initnan: NaN in the commanded acceleration. Finiteness is judged
    // BEFORE the dynamics-model-off early return, so a NaN state is
    // rejected whether or not the model is loaded (fail-closed ordering).
    else if (v == "initnan") { with_route = true; with_phase = true; with_initnan = true; }
    // initceiling: 210 m/s level — INSIDE the dynamics model's speed range
    // (max 230) but ABOVE the frame cap (max_vel 2.0 u/s = 200 m/s). The
    // validator must reject on the EFFECTIVE ceiling, or the state passes
    // the entrance and fails in the solve.
    else if (v == "initceiling") { with_route = true; with_phase = true; with_initceiling = true; }
    // handoffcap: the EXPLICIT handoff ceiling decouples the entry contract
    // from the planning cap — 220 admits 210 m/s (which the default cap
    // refuses), 190 refuses 195 m/s, and the reason names the explicit cap.
    else if (v == "handoffcap") { with_route = true; with_handoffcap = true; }
    // [S13] overroutebad: planOverRoute's fail-closed input contract — a
    // truncated cap, a displaced head, and a NaN vertex must each FAIL,
    // never silently degrade (sliceCommittedRoute would drop the cap).
    else if (v == "overroutebad") { with_route = true; with_overroutebad = true; }
    // [S13] overrouteretry: the coordinator's retry pattern — planOverRoute
    // twice on the SAME committed route. The second call must see clean
    // plan-scoped state (phase blackboard reset, segments_ restored after
    // the first call's possible merge), so both produce the same chain.
    else if (v == "overrouteretry") { with_route = true; with_phase = true; with_overrouteretry = true; }
    // [S13] badspans: the evaluator's span input contract and the
    // stitched-verdict fail-closed path — malformed spans must yield
    // UNEVALUATED, and stitchedVerdictResult must turn UNEVALUATED into
    // FAILED with the stored trajectory invalidated.
    else if (v == "badspans") { with_route = true; with_badspans = true; }
    else if (v == "nophasedirect") { with_route = true; with_autosmall = true; with_nophasedirect = true; }
    else if (v == "reststart") { with_route = true; with_reststart = true; }
    else if (v == "capstart") { with_route = true; with_capstart = true; }
    else if (v == "headsrc") { with_route = true; with_headsrc = true; }
    else if (v == "legtags") { with_route = true; with_legtags = true; }
    else if (v == "legleadin") { with_route = true; with_legleadin = true; }
    else if (v == "legmid") { with_legmid = true; }
    else if (v == "cutarc") { with_cutarc = true; }
    else if (v == "finalclear") { with_finalclear = true; }
    else if (v == "stageorder") { with_stageorder = true; }
    else if (v == "dynprobe") { with_dynprobe = true; }
    else if (v == "fm2fail") { with_fm2fail = true; }
    else if (v == "envchange") { with_envchange = true; }
    else if (v == "transwp") { with_transwp = true; with_route = true; }
    else if (v == "transition") {
      with_route = true; with_phase = true; with_transition = true;
    }
    else if (v == "s8bounds") { with_route = true; with_s8bounds = true; }
    else if (v == "transitionauto") {
      with_route = true; with_phase = true; with_transition = true;
      with_transitionauto = true;
    }
    // [S13] transfallback: with a transition active, the single-shot
    // fallback is forbidden — the below-threshold mission that normally
    // degrades to a direct plan must FAIL instead.
    else if (v == "transfallback") { with_route = true; with_phase = true; with_transfallback = true; }
    // [CONTRACT-2 EVAL] pvaprobe: INTERFACE-ONLY check that a
    // transition-generator handoff state (the JSBSim experiment's
    // dwell-complete PVA) can cross the boundary into the planner: fixed
    // ENU -> planner axes, SI -> planner units, mission-anchor addition so
    // ABSOLUTE altitude survives (air density), pvaEnvelopeProblem() call,
    // and PlanReason/detail propagation. Deliberately NOT a physics
    // verdict: the example aircraft and the cruise model are different
    // vehicles, so pass or reject are both acceptable outcomes here —
    // the assertions only pin that plan() agrees with the validator.
    else if (v == "pvaprobe") { with_route = true; with_phase = true; with_pvaprobe = true; }
    else if (v == "initok") { with_route = true; with_phase = true; with_initok = true; }
    else if (v == "synthclamp") { with_route = true; with_autosmall = true; with_synthclamp = true; }
    else if (v == "unsafedirect") { with_route = true; with_autosmall = true; with_phase = true; with_unsafedirect = true; }
    else {
      std::cerr << "Unsupported chain test variant: " << v << '\n';
      rclcpp::shutdown();
      return 2;
    }
  }
  if (with_tinyturn) with_terminal = true;
  // N=2 reaches the lowered arrival in this fixture; N=3 can restore the
  // baseline after an unrelated middle solve and mask the boundary rewrite.
  if (with_tailcap) segments = 2;
  // overrouteretry needs a mergeable interior junction: at N=3 with phase
  // on, the middle segment's BOTH junctions are protected (departure +
  // arrival), so the ladder exhausts into the single-shot fallback — a
  // false positive for "merge happened" (review find). N=4 leaves an
  // interior cruise junction the generic merge may drop.
  if (with_overrouteretry) segments = std::max(segments, 4);

  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", params});
  // manager/* values are read ONCE in the PathManager constructor, and
  // force() before construction collides with its declare_parameter — so
  // variant-specific manager overrides ride NodeOptions instead (the
  // later declare then returns the override).
  {
    std::vector<rclcpp::Parameter> ovr;
    if (with_transition || with_transwp)
      ovr.emplace_back("transition/enable", true);
    // These four pin the flag OFF because that is the contract they test:
    // with no transition planner behind it, a commanded start outside the
    // cruise envelope is refused at plan entry, with reason
    // INITIAL_MODE_UNSUPPORTED and with nothing downstream of validation
    // having run. optimizer_params.yaml now ships the flag ON, and with it
    // on the planner legitimately behaves differently — it ATTEMPTS the
    // transition, so the refusal (when the generator finds no flyable
    // candidate) arrives later and as TRANSITION_GENERATION_FAILED, which
    // is the more accurate statement. Both behaviours are wanted; each is
    // pinned by the variants that mean to test it, so neither depends on
    // what the shipped default happens to be.
    if (with_initfail || with_initaccfail || with_initceiling ||
        with_pvaprobe)
      ovr.emplace_back("transition/enable", false);
    // [LEG-POLICY] The leg-junction split only exists where a corner fillet
    // is placed, and manager/corner_fillet_radius ships as 0.0 — fillets are
    // OFF by default. The first draft of `legtags` asserted the handover
    // vertex without turning them on, and a mutation deleting the split
    // survived: the branch was never entered at all.
    if (with_legtags || with_legleadin)
      ovr.emplace_back("manager/corner_fillet_radius", 12.0);
    // [FM2-FAIL] One cell is not a grid. The FM2 map cannot be built, so the
    // geodesic cannot be extracted — the one exit that the obstacle fixtures
    // do NOT reach (they fail later, in the search branch). manager/* is read
    // in the PathManager constructor, so it rides NodeOptions.
    if (with_fm2fail) ovr.emplace_back("manager/fm2_max_cells", 1);
    // [LEG-POLICY] optimization/lead_in_time ships as 0.0, so the optimizer's
    // lead-in insertion — one of the two places clean_path grows after the
    // tags were built — never fires in the default configuration and its
    // mirror onto the tag vector was dead code no variant entered.
    if (with_legleadin) ovr.emplace_back("optimization/lead_in_time", 1.0);
    if (!ovr.empty()) options.parameter_overrides(ovr);
  }
  auto node = std::make_shared<rclcpp::Node>("chain_experiment", options);
  node->declare_parameter("drone_id", 0);

  // The params file is the LIVE tuning yaml: whatever chain/* toggles the
  // user is currently experimenting with arrive as parameter overrides and
  // would silently reconfigure every variant (observed once: the yaml's
  // author_from_route + segments=0 flipped baseline-mode variants into
  // route/auto mode and 5 of 9 failed). The harness owns chain config —
  // argv picks the variant — so every toggle the planner reads is forced
  // here: declare if needed, then set, which outranks any file override.
  const auto force = [&node](const std::string &name, auto value) {
    if (!node->has_parameter(name))
      node->declare_parameter(name, rclcpp::ParameterValue(value));
    node->set_parameter(rclcpp::Parameter(name, value));
  };
  force("chain/segments", (with_auto || with_autosmall) ? 0 : segments);
  force("chain/author_from_route", with_route);
  force("chain/parallel", with_par);
  force("chain/terminal/enable", with_terminal);
  force("chain/difficulty_balance", false);
  for (int i = 1; i <= std::max(segments, 8); ++i)
    force("chain/seg" + std::to_string(i) + "/params",
          std::vector<std::string>{});
  if (with_auto) force("chain/auto_pieces_per_segment", 6);
  if (with_transitionauto) {
    force("chain/segments", 0);  // auto-N
    // resolveAutoSegments floors the target at 5, and the straight
    // corridor's sub-route thins to ~10 pieces — the HONEST auto result
    // here is N=2. That is exactly what this variant pins: N=2 applied
    // means the option reached the transition path (the pre-fix code
    // kept the constructor's fixed 3). N>=4 sizing is pinned by the r5
    // live smoke's 276-piece route.
    force("chain/auto_pieces_per_segment", 2);
  }
  // Forced BOTH ways: the live yaml ships chain/phase/enable true, and a
  // non-phase variant picking it up would route its direct fallback through
  // the phase-mode fitness gate (observed: synthclamp's clamped-floor flight
  // gated FAILED at 765% thrust peak instead of pinning the clamp doctrine).
  force("chain/phase/enable", with_phase);
  // zonepass0 needs the lexicographic policy OFF before PathManager reads
  // it at construction.

  if (with_depedge) force("chain/jitter/fail_segment", 1);
  if (with_arredge) force("chain/jitter/fail_segment", 3);
  // initfail arms all-worker failure injection as a tripwire: entry
  // validation must exit BEFORE the worker stage that consumes (and resets)
  // it, so the parameter still reads -1 after the plan.
  if (with_initfail || with_initaccfail || with_initnan || with_initceiling)
    force("chain/jitter/fail_segment", -1);
  if (with_mergetail) force("chain/jitter/fail_segment", 3);
  if (with_arredge2) force("chain/jitter/fail_segment", 2);  // last of N=2
  if (with_failtail) force("chain/jitter/fail_segment", -1);
  if (with_phaseweight)
    force("chain/phase/arrival/params",
          std::vector<std::string>{"optimization/max_vel=1.8"});
  if (with_phasefall) force("chain/phase/depart_min_arc_u", 280.0);
  if (with_phase2) force("chain/segments", 2);
  if (with_segdiff) {
    force("chain/seg1/params",
          std::vector<std::string>{"optimization/weight_time=1000.0"});
    force("chain/seg" + std::to_string(segments) + "/params",
          std::vector<std::string>{"optimization/max_vel=1.8"});
    std::cout << "segdiff: seg1 weight_time=1000, seg" << segments
              << " max_vel=1.8\n";
  } else if (with_failrestore) {
    force("chain/seg2/params",
          std::vector<std::string>{"optimization/max_vel=0.5"});
    std::cout << "failrestore: seg2 max_vel=0.5 (sub-stall, must fail)\n";
  } else if (with_altcap) {
    force("chain/seg2/params",
          std::vector<std::string>{"optimization/alt_cap_headroom=1.2"});
    std::cout << "altcap: seg2 alt_cap_headroom=1.2 (default 0.4)\n";
  }

  if (with_profilebaseline) {
    force("chain/seg2/params", std::vector<std::string>{
        "optimization/max_vel=0.5", "optimization/max_vel=2.0",
        "optimization/risk_parallel_threads=1",
        "optimization/weight_altitude=1.0",
        "optimization/alt_cap_headroom=1.2",
        "optimization/alt_floor_headroom=0.4"});
    force("chain/seg" + std::to_string(segments) + "/params",
          std::vector<std::string>{"optimization/obstacle_clearance=0.1"});
  }
  if (with_profilefallback)
    force("chain/seg2/params",
          std::vector<std::string>{"optimization/max_vel=1.8"});

  const double helix_turns = with_tinyturn ? 0.05 : 1.0;
  if (with_tinyturn) {
    force("chain/terminal/turns", 0.05);
    // The tiny arc cuts across hills the full turn avoids; a higher exit
    // AGL keeps the whole descent above terrain — the underground gate
    // (audit find) DISCARDS a cutting helix, and this fixture's heading
    // assertions need the helix appended.
    force("chain/terminal/final_agl", 1.2);
  }
  if (with_route)
    std::cout << (with_par ? "route-parallel" : "route-sequential")
              << " mode\n";

  auto pm = std::make_shared<path_manager::PathManager>(node);
  installEmptyRiskFixture(*pm);
  pm->initOptimizer();
  pm->deliverTrajToOptimizer();
  pm->setTerrainData(makeHillsMap());

  auto log = std::make_unique<swarm_formation::LogManager>(
      "chain_experiment", "./logs/runtime", swarm_formation::LogManager::INFO);
  path_manager::SegmentChainPlanner chain(
      node, pm, log.get(), segments, !with_profilebaseline);

  // 30 km eastbound mission over the hills: start at cruise, goal at 150 m
  // AGL. Start z is absolute (max terrain 1.8 u); goal z rides [GOAL AGL].
  const Eigen::Vector3d start_pos(30.0, 150.0, 3.0);
  Eigen::Vector3d start_vel(2.0, 0.0, 0.0);
  const Eigen::Vector3d start_acc(0.0, 0.0, 0.0);
  const std::vector<Eigen::Vector3d> goal = {{330.0, 150.0, 1.5}};

  if (with_exclusive) {
    force("chain/terminal/enable", true);
    std::cout << "exclusive: terminal enabled + final state prescribed\n";
  }
  ego_planner::TailBoundary mtail;
  if (with_tailfix) {
    mtail.prescribe_vel = true;
    mtail.prescribe_acc = true;
    mtail.vel = with_tailcap ? Eigen::Vector3d(1.9, 0.0, 0.0)
                            : Eigen::Vector3d(1.55, 0.41, 0.0);
    mtail.acc = Eigen::Vector3d(0.0, 0.05, 0.0);
    if (with_profilefallback) {
      mtail.vel = Eigen::Vector3d(1.8, 0.0, 0.0);
      mtail.acc.setZero();
    }
    std::cout << "tailfix: final vel " << mtail.vel.transpose()
              << " acc " << mtail.acc.transpose() << "\n";
  } else if (with_tailacc) {
    mtail.prescribe_acc = true;
    mtail.acc = Eigen::Vector3d(0.0, 0.05, 0.0);
    std::cout << "tailacc: final acc (0,0.05,0), velocity free\n";
  }

  if (with_tailzero) {
    // Sub-stall prescribed final speed: FAILED without the opt-in, DEGRADED
    // with it. Dedicated flow — the standard checks assume a normal tail.
    ego_planner::TailBoundary bad;
    bad.prescribe_vel = true;
    bad.vel = Eigen::Vector3d(0.5, 0.0, 0.0);
    const path_manager::PlanResult r1 =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc, false), goal, bad);
    expect(!r1.hasTrajectory(),
           "sub-stall final boundary rejected (FAILED, no opt-in)");
    force("planning/allow_final_boundary_relaxation", true);
    const path_manager::PlanResult r2 =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc, false), goal, bad);
    expect(r2.hasTrajectory(), "relaxed plan produces a trajectory");
    expect(r2.outcome == path_manager::PlanOutcome::DEGRADED &&
               r2.reason == path_manager::PlanReason::FINAL_BOUNDARY_RELAXED,
           "relaxed plan reports DEGRADED(FINAL_BOUNDARY_RELAXED)");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_initfail) {
    // [0, -160, 100] m/s in units: speed 188.7 m/s IN range, γ = 32° OUT of
    // the ±30° cone — the r5 defect input. Must fail at plan entry: reason
    // set, no trajectory, and the armed fault injection untouched (nothing
    // downstream of validation ever ran).
    const path_manager::PlanResult r =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, Eigen::Vector3d(0.0, -1.6, 1.0), start_acc, false), goal, {});
    expect(!r.hasTrajectory(),
           "out-of-cone commanded initial state FAILED (no trajectory)");
    expect(r.reason == path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED,
           "reason is INITIAL_MODE_UNSUPPORTED");
    expect(node->get_parameter("chain/jitter/fail_segment").as_int() == -1,
           "fault injection still armed — no front-end/optimizer work ran");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_pvaprobe) {
    // Dwell-complete PVA from the JSBSim experiment, LOCAL ENU
    // displacement / SI (experiments/jsbsim_probe, v1.3.1 @ 3b25f25e,
    // neutral civilian example model, grid search stage [4]). Override
    // with MMP_PVA_CSV = "t,px,py,pz,vx,vy,vz,ax,ay,az" for other states.
    const char *csv = std::getenv("MMP_PVA_CSV");
    double f[10] = {2.280000, -0.060109, -362.933609, 194.702555,
                    -0.053851, -160.150060, 50.897341,
                    -0.022946, 7.116869, -44.595838};
    if (csv && std::sscanf(csv, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf",
                           &f[0], &f[1], &f[2], &f[3], &f[4], &f[5], &f[6],
                           &f[7], &f[8], &f[9]) != 10) {
      std::cout << "[FAIL] MMP_PVA_CSV malformed\n";
      rclcpp::shutdown();
      return 1;
    }
    // Anchor: the ENU p is a DISPLACEMENT from the JSBSim initial point,
    // but pvaEnvelopeProblem uses ABSOLUTE altitude for air density. The
    // anchor's z (15 u = 1500 m) matches the JSBSim initial ASL altitude,
    // so planner_position = anchor + displacement/unit preserves the
    // altitude the state was actually propagated at.
    const double um = 100.0;  // optimization/dynamics_unit_xy_m == _z_m
    const Eigen::Vector3d anchor(30.0, 150.0, 15.0);
    const Eigen::Vector3d p_u = anchor + Eigen::Vector3d(f[1], f[2], f[3]) / um;
    const Eigen::Vector3d v_u = Eigen::Vector3d(f[4], f[5], f[6]) / um;
    const Eigen::Vector3d a_u = Eigen::Vector3d(f[7], f[8], f[9]) / um;
    const std::string prob = pm->pvaEnvelopeProblem(p_u, v_u, a_u);
    std::cout << "pvaprobe: dwell-complete state at t=" << f[0] << " s\n"
              << "  planner p=(" << p_u.x() << ", " << p_u.y() << ", "
              << p_u.z() << ") u  |v|=" << v_u.norm() << " u/s  |a|="
              << a_u.norm() << " u/s^2\n"
              << "  pvaEnvelopeProblem: "
              << (prob.empty() ? "(within region)" : prob) << "\n"
              << "  NOTE: NOT a physics verdict — example aircraft vs "
                 "cruise model.\n";
    // Interface contract: plan() must AGREE with the validator, and on
    // rejection the reason and the validator's own words must reach the
    // caller. (start_vel_synthesized=false, commanded=true: this is an
    // explicit handoff state.)
    const path_manager::PlanResult r = chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, p_u, v_u, a_u, true), goal, {});
    if (prob.empty()) {
      expect(r.reason != path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED,
             "validator passed -> plan() does not reject the head");
    } else {
      expect(!r.hasTrajectory() &&
                 r.reason ==
                     path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED,
             "validator rejected -> FAILED(INITIAL_MODE_UNSUPPORTED)");
      expect(r.detail.find(prob) != std::string::npos,
             "validator's reason text reaches PlanResult.detail verbatim");
    }
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_twophase) {
    // Plan 1 at N=3, plan 2 at N=5 in the same object. If segments_ or the
    // screened candidate lists leaked, the second plan inherits the first
    // one's N (possibly already decremented by a merge) and its handoffs.
    const path_manager::PlanResult r1 =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc, false), goal, {});
    expect(r1.hasTrajectory(), "first plan (N=3) produces a trajectory");
    const int p1 = pm->executionTrajectory().traj.getPieceNum();
    force("chain/segments", 5);
    const path_manager::PlanResult r2 =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc, false), goal, {});
    expect(r2.hasTrajectory(), "second plan (N=5) produces a trajectory");
    const int p2 = pm->executionTrajectory().traj.getPieceNum();
    std::cout << "twophase: N=3 -> " << p1 << " pieces, N=5 -> " << p2
              << " pieces, segments() -> " << chain.segments() << "\n";
    // The leak this guards against is a STALE N: plan 2 re-using plan 1's
    // segment count (possibly already decremented by a merge) instead of
    // re-reading chain/segments. segments_ is exactly that state, so read
    // it directly.
    //
    // This used to assert p1 != p2 — the piece count as a proxy for "N
    // changed". The proxy collides: on this straight-line fixture the
    // per-segment piece counts are set by length_per_piece, so 3 segments
    // (2/9/2) and 5 segments (2/3/3/3/2) both total 13 once the junctions
    // are spread evenly over the route. The piece counts stay as printed
    // diagnostics; they are not evidence either way.
    expect(chain.segments() == 5,
           "segment count change reaches the second plan (no per-plan "
           "state leak)");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_s8bounds) {
    // [S8] Classifier band boundaries, below/at/above. The band is a
    // MODEL hard limit computed from the injected Parameters
    // (model_activation_speed_mps .. speed_max_mps); boundary semantics
    // are inclusive (V == edge is inside). gamma = 32 deg keeps the
    // envelope problem non-empty so the classifier actually reaches the
    // band check.
    using SR = path_manager::SegmentChainPlanner::StartRegime;
    const double g32 = 32.0 * M_PI / 180.0;
    // The band edges come from the INJECTED Parameters, never literals —
    // the contract's 'computed, not written down' rule applies to the
    // test as much as to the code.
    const auto *dynp = pm->dynamicsParams();
    expect(dynp != nullptr, "assumption parameter set available");
    const double v_act = dynp->model_activation_speed_mps;
    const double v_ceiling = dynp->speed_max_mps;
    const auto classify = [&](double v_mps) {
      const Eigen::Vector3d vel_u =
          (v_mps / 100.0) *
          Eigen::Vector3d(std::cos(g32), 0.0, std::sin(g32));
      std::string why;
      return chain.classifyStartState(start_pos, vel_u, Eigen::Vector3d::Zero(),
                                      false, &why);
    };
    expect(classify(v_act - 0.01) == SR::UNSUPPORTED,
           "below the activation floor -> UNSUPPORTED");
    expect(classify(v_act) == SR::TRANSITION_REQUIRED,
           "AT the activation floor -> inside the band (inclusive)");
    expect(classify(v_act + 0.01) == SR::TRANSITION_REQUIRED,
           "above the activation floor -> inside the band");
    expect(classify(v_ceiling - 0.01) == SR::TRANSITION_REQUIRED,
           "below the model ceiling -> inside the band");
    expect(classify(v_ceiling) == SR::TRANSITION_REQUIRED,
           "AT the model ceiling -> inside the band (inclusive)");
    expect(classify(v_ceiling + 0.01) == SR::UNSUPPORTED,
           "above the model ceiling -> UNSUPPORTED");
    // Transition-policy gamma cone at the classifier, below/at/above —
    // same single definition the generator and validator read.
    {
      const double g_pol = path_manager::transition_phase::TransitionLimits{}
                               .max_abs_gamma_rad;
      const auto classifyG = [&](double gam) {
        const Eigen::Vector3d vel_u =
            1.65 * Eigen::Vector3d(std::cos(gam), 0.0, std::sin(gam));
        std::string why;
        return chain.classifyStartState(start_pos, vel_u,
                                        Eigen::Vector3d::Zero(), false,
                                        &why);
      };
      expect(classifyG(g_pol - 0.01) == SR::TRANSITION_REQUIRED,
             "gamma below the policy cone -> inside");
      expect(classifyG(g_pol) == SR::TRANSITION_REQUIRED,
             "gamma AT the policy cone -> inside (inclusive)");
      expect(classifyG(g_pol + 0.01) == SR::UNSUPPORTED,
             "gamma above the policy cone -> UNSUPPORTED");
    }

    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_transitionauto) {
    // [S13] Orchestration regression: the segment-count OPTION must reach
    // the transition path. Auto-N (chain/segments=0) with a small
    // per-segment target has to size the chain from the SUB-route and
    // deliver the full phase semantics behind the transition — a leading
    // TRANSITION span, a departure, at least one cruise-*, an arrival
    // that does not swallow the cruise. (Review find: the option was
    // interpreted inside planImpl, which the transition branch never
    // reaches — the live smoke chained 2 segments with no cruise span.)
    // The pin here is the OPTION PLUMBING: the harness constructs the
    // chain with N=3, forces chain/segments=0, and the auto sizing of
    // the STRAIGHT corridor's sub-route honestly yields N=2 — a value
    // that can only appear if the option was interpreted on the
    // transition path (the pre-fix code kept the reset default 3).
    // Slalom-zone fixtures that would push auto-N to 4+ bend the entry
    // tangents beyond the v1 primitive family's lateral capture
    // capability (three attempts documented in the fix commit) — the
    // N=4 + cruise-* evidence lives in the r5 live smoke, whose 280
    // vertices size honestly.
    const Eigen::Vector3d v32(1.6, 0.0, 1.0);
    const path_manager::PlanResult r =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, v32, start_acc, false), goal, {});
    expect(r.hasTrajectory(), "auto-N transition mission returns a flight");
    const int n = chain.segments();
    const auto &spans = chain.lastPhaseSpans();
    using PK = path_manager::SegmentChainPlanner::PhaseKind;
    bool lead_trans = !spans.empty() && spans.front().kind == PK::TRANSITION;
    int cruise_ct = 0;
    bool has_dep = false, has_arr = false;
    double arr_dur = 0.0, prev_end = 0.0;
    const double total = spans.empty() ? 0.0 : spans.back().t_end;
    for (const auto &sp : spans) {
      const double d = sp.t_end - prev_end;
      prev_end = sp.t_end;
      if (sp.name.rfind("cruise-", 0) == 0) ++cruise_ct;
      if (sp.name == "departure") has_dep = true;
      if (sp.name == "arrival") { has_arr = true; arr_dur = d; }
    }
    std::cout << "transitionauto: N=" << n << " spans=" << spans.size()
              << " cruise_ct=" << cruise_ct << " arrival=" << arr_dur
              << "/" << total << " s\n";
    expect(n == 2 && n != 3,
           "auto-N REACHED the transition path (fixed default was 3; the "
           "sub-route honestly sizes to 2)");
    expect(lead_trans, "leading TRANSITION span present");
    expect(has_dep && has_arr,
           "phase handoffs present behind the transition (cruise-* needs "
           "N >= 3: pinned by the r5 live smoke)");
    expect(arr_dur < 0.75 * total,
           "arrival does not swallow the flight");

    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_transition) {
    // [S13] Coordinator end-to-end: the r5-class commanded vector
    // (188.7 m/s, gamma = 32 deg — outside the cruise cone, inside the
    // transition model) toward the route direction. With
    // transition/enable=true the mission must come back as a FULL flight:
    // a leading TRANSITION span whose tail sits on the chain head at the
    // C2 tolerance (the seam gate inside planOverRoute), storage and viz
    // of the whole product. The disabled-default outcome is pinned by
    // initfail (reason INITIAL_MODE_UNSUPPORTED, unchanged).
    const Eigen::Vector3d v32(1.6, 0.0, 1.0);  // 188.7 m/s at 32 deg
    const path_manager::PlanResult r =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, v32, start_acc, false), goal, {});
    std::cout << "transition: outcome " << static_cast<int>(r.outcome)
              << " reason " << static_cast<int>(r.reason) << "\n";
    expect(r.hasTrajectory(), "transition mission returns a flight");
    const poly_traj::Trajectory &full = pm->executionTrajectory().traj;
    expect(full.getPieceNum() > 0 && full.getTotalDuration() > 10.0,
           "full flight stored (transition + chain)");
    if (!r.hasTrajectory() || full.getPieceNum() == 0) {
      // Probing an EMPTY trajectory is UB (locatePieceIdx indexes past
      // the empty piece vector) — count the failures above and stop.
      std::cout << "FAIL: " << failures << " failed check(s)\n";
      return 1;
    }
    poly_traj::Trajectory probe = full;
    expect((probe.getPos(0.0) - start_pos).norm() < 1e-6,
           "stored flight starts at the COMMANDED mission start");
    const Eigen::Vector3d vel0 = probe.getVel(0.0);
    expect((vel0 - v32).norm() < 1e-6,
           "stored flight leaves with the commanded velocity (no re-aim, "
           "no floor — the head guards held)");
    // start_acc here is 0 = the UNSPECIFIED sentinel (model-implied
    // start acc, mismatch reported in the audit log). The exact-preserve
    // contract for a commanded nonzero acc is pinned at component level
    // (acc_preserve), the refusal of an unflyable one right below.
    // The flight must end at the resolved goal (the chain finished the
    // mission the transition opened).
    const double T = probe.getTotalDuration();
    std::cout << "transition: " << full.getPieceNum() << " pieces, " << T
              << " s, end (" << probe.getPos(T).transpose() << ")\n";
    expect((probe.getPos(T).head<2>() - goal[0].head<2>()).norm() < 12.0,
           "flight reaches the goal area (terminal phase may extend)");
    // Fixed N=3 + phase mode: the FULL phase order behind the transition
    // is deliverable on the straight corridor (no lateral-capture
    // dependence) — assert it explicitly.
    {
      using PK = path_manager::SegmentChainPlanner::PhaseKind;
      const auto &spans = chain.lastPhaseSpans();
      std::vector<std::string> names;
      for (const auto &sp : spans) names.push_back(sp.name);
      std::string joined;
      for (const auto &nm : names) joined += nm + " ";
      std::cout << "transition: spans = " << joined << "\n";
      expect(spans.size() == 4 && spans[0].kind == PK::TRANSITION &&
                 spans[1].kind == PK::CRUISE &&
                 spans[2].kind == PK::CRUISE &&
                 spans[3].kind == PK::CRUISE &&
                 names[0] == "transition" && names[1] == "departure" &&
                 names[2] == "cruise-1" && names[3] == "arrival",
             "EXACT span structure: [TRANSITION, CRUISE x3] named "
             "transition/departure/cruise-1/arrival");
    }

    // A commanded acceleration the model cannot fly (50 g class) with
    // the transition ENABLED must still fail — the initaccfail
    // protection is not allowed to be laundered through the new path.
    const path_manager::PlanResult racc =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, v32, Eigen::Vector3d(0.0, 0.0, 5.0), true), goal, {});
    expect(!racc.hasTrajectory(),
           "unflyable commanded start acceleration FAILED with the "
           "transition enabled (no laundering)");
    // Prescribed EXACTLY ZERO through the plumbed message bool: at the
    // 32-deg start a=0 is unflyable — refuse, never model-substitute.
    const path_manager::PlanResult rz =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, v32, Eigen::Vector3d::Zero(), true), goal, {});
    expect(!rz.hasTrajectory(),
           "prescribed zero acc refused (the numeric value never decides "
           "prescription)");

    // Classification must not read an UNPRESCRIBED internal acc: an
    // in-cone climb (25 deg < 30) with the FSM's internal a=0 is
    // CRUISE_VALID; the SAME pos/vel with a PRESCRIBED zero is an
    // unflyable hold and must classify differently.
    {
      using SR = path_manager::SegmentChainPlanner::StartRegime;
      const Eigen::Vector3d v25(1.6 * std::cos(25.0 * M_PI / 180.0), 0.0,
                                1.6 * std::sin(25.0 * M_PI / 180.0));
      std::string why;
      const SR un = chain.classifyStartState(
          start_pos, v25, Eigen::Vector3d::Zero(), false, &why);
      const SR pre = chain.classifyStartState(
          start_pos, v25, Eigen::Vector3d::Zero(), true, &why);
      expect(un == SR::CRUISE_VALID,
             "in-cone climb with UNPRESCRIBED internal a=0 -> CRUISE_VALID "
             "(the value is not evidence)");
      expect(pre != SR::CRUISE_VALID,
             "same PVA with PRESCRIBED zero classifies differently (an "
             "unflyable hold)");
    }

    // UNSUPPORTED classification: above the model ceiling — immediate
    // FAILED, nothing downstream runs (over-ceiling is a physics claim
    // v1 refuses to make).
    const path_manager::PlanResult r2 =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, Eigen::Vector3d(2.6, 0.0, 0.0), start_acc, false), goal, {});
    expect(!r2.hasTrajectory() &&
               r2.reason ==
                   path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED,
           "above the model ceiling -> UNSUPPORTED, not a transition");

    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_envchange) {
    // [ENV-CHANGE] An obstacle that arrives AFTER take-off.
    //
    // EXEC_TRAJ is single-shot: it does not replan, it waits for the stored
    // trajectory to finish. So a dynamic obstacle installed mid-flight was
    // never looked at, and the mission kept flying a route that had been
    // cleared against a different world. "The caller gates execution on the
    // planner's return value" does not cover it — no plan is attempted, so
    // there is no return value to gate on.
    //
    // The contract has three cases and this pins all three.
    const auto head = [&]() {
      return mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos,
                    start_vel, start_acc);
    };
    const auto plan_now = [&]() {
      auto product = pm->computeGlobalTrajectory(head(), {goal[0]});
      if (!product) return false;
      product->start_time = rclcpp::Clock(RCL_ROS_TIME).now().seconds();
      path_manager::PlanningComputation computed;
      computed.status = path_manager::PlanResult::success();
      computed.recordProduct(std::move(*product));
      return pm->applyPlanningComputation(
          pm->sealPlanningComputation(std::move(computed))).applied;
    };
    expect(plan_now(), "a mission plans and stores");
    const double dur = pm->executionTrajectory().duration;
    expect(dur > 0.0, "...with an executable trajectory in the slot");
    // The fixture supplies its execution clock point before adoption.

    // (1) Nothing changed -> the flight is kept. A revalidation that refuses
    // whenever it is asked would ground every mission.
    // [ABORT] What the FSM would put on the wire. The hook is the seam: the
    // manager detects, the FSM publishes. Recording it here pins that the
    // withdrawal is announced with the id of the trajectory being withdrawn
    // and the right reason — and, just as importantly, that it is NOT
    // announced when nothing was wrong.
    struct Announced {
      int n = 0;
      uint64_t id = 0;
      path_manager::PathManager::EnvChangeReason reason{};
      Eigen::Vector3d at{Eigen::Vector3d::Zero()};
    } ann;
    pm->setExecutionRevocationObserver(
        [&](const path_manager::ExecutionRevocation &event) {
          ++ann.n;
          ann.reason = event.reason;
          ann.at = event.hit;
          ann.id = event.trajectory_id;
          expect(pm->executionTrajectory().traj_id == event.trajectory_id &&
                     pm->executionTrajectory().duration > 0.0,
                 "revocation observer runs before invalidating the named slot");
          expect(event.environment_generation == pm->environmentRevision(),
                 "revocation captures the current complete environment revision");
        });
    const uint64_t live_id = pm->executionTrajectory().traj_id;
    expect(live_id > 0, "the stored trajectory has an identity to withdraw");

    // [ABORT] The id must be unique for the life of the node, from the
    // PRODUCTION path. It used to be reset in setGlobalTraj and incremented in
    // setLocalTraj, so every normal plan came out as id 1 — and an abort of
    // one flight would have stopped the next one, the exact confusion the id
    // exists to prevent. A wire test that publishes hand-made ids cannot see
    // that: it has to come from a real plan, twice.
    {
      const uint64_t id1 = pm->executionTrajectory().traj_id;
      expect(pm->planGlobalTraj(head(), {goal[0]}), "the mission plans again");
      const uint64_t id2 = pm->executionTrajectory().traj_id;
      std::cout << "[ENV-CHANGE] production ids: " << id1 << " -> " << id2
                << "\n";
      expect(id2 > id1,
             "a second real plan gets a HIGHER id — not the same one, which "
             "would make an old abort stop a new flight");
    }
    // Re-establish the flight this section is about.
    expect(plan_now(), "and once more");

    const double dur_live = pm->executionTrajectory().duration;
    const uint64_t id_live = pm->executionTrajectory().traj_id;
    Eigen::Vector3d hit;
    expect(pm->revalidateStoredTrajectory(0.0, &hit,
                                       path_manager::PathManager::EnvChangeReason::OBSTACLE_BLOCKED),
           "an unchanged world leaves the flight alone");
    expect(ann.n == 0, "...and announces nothing");
    expect(pm->executionTrajectory().duration == dur_live, "...untouched, in fact");

    // [ENV-CHANGE] The revision on the wire has to move for the changes that
    // actually cause these aborts. It used to carry the zone policy
    // generation alone, which an obstacle or a terrain change does not move —
    // so every obstacle abort reported the same "environment" as the one
    // before it.
    {
      const uint64_t rev0 = pm->environmentRevision();
      expect(pm->addDynamicSphere(Eigen::Vector3d(20.0, 20.0, 3.0), 5.0) >= 0,
             "an obstacle registers");
      const uint64_t rev1 = pm->environmentRevision();
      expect(rev1 > rev0, "...and the environment revision moves for it");
      pm->clearDynamicObstacles();
      const uint64_t rev2 = pm->environmentRevision();
      expect(rev2 > rev1, "...clearing obstacles moves it too");
    }

    // (2) An obstacle far off the route -> still kept.
    expect(pm->addDynamicSphere(Eigen::Vector3d(30.0, 30.0, 3.0), 10.0) >= 0,
           "an off-route obstacle registers");
    expect(pm->revalidateStoredTrajectory(0.0, &hit,
                                       path_manager::PathManager::EnvChangeReason::OBSTACLE_BLOCKED),
           "...and does not touch a flight it cannot reach");
    expect(pm->executionTrajectory().duration == dur_live, "...still executable");
    expect(ann.n == 0, "...and still announces nothing");

    // (3) An obstacle ON the remainder -> the flight is stopped. Placed at
    // the trajectory's own midpoint so it is unambiguously in the way, with a
    // radius that clears the grounding lift (centre z = base + r).
    const Eigen::Vector3d mid_pt =
        pm->executionTrajectory().traj.getPos(0.5 * dur_live);
    expect(pm->addDynamicSphere(mid_pt, 12.0) >= 0,
           "an obstacle lands on the remaining route");
    const bool kept = pm->revalidateStoredTrajectory(0.0, &hit,
                                       path_manager::PathManager::EnvChangeReason::OBSTACLE_BLOCKED);
    std::cout << "[ENV-CHANGE] kept=" << (kept ? 1 : 0)
              << " dur=" << pm->executionTrajectory().duration
              << " start_time=" << pm->executionTrajectory().start_time
              << " hit=(" << hit.x() << ", " << hit.y() << ", " << hit.z()
              << ")\n";
    expect(!kept, "a blocked remainder is REFUSED");
    expect(ann.n == 1, "...announced exactly once");
    expect(ann.id == id_live,
           "...naming the trajectory being withdrawn, read while the slot "
           "still held it");
    expect(ann.reason ==
               path_manager::PathManager::EnvChangeReason::OBSTACLE_BLOCKED,
           "...with the obstacle reason, not a generic one");
    expect((ann.at - hit).norm() < 1e-9,
           "...and the point the check actually tripped on");
    expect(pm->executionTrajectory().duration <= 0.0 &&
               pm->executionTrajectory().start_time <= 0.0,
           "...by zeroing the two fields ReplanFSM gates execution on, so "
           "EXEC_TRAJ parks instead of flying into it");

    // (4) The already-flown prefix is not judged. Re-plan, then put the
    // obstacle BEHIND the aircraft and ask about the remainder only.
    pm->clearDynamicObstacles();
    expect(pm->planGlobalTraj(head(), {goal[0]}), "the mission re-plans");
    const double dur2 = pm->executionTrajectory().duration;
    const Eigen::Vector3d behind = pm->executionTrajectory().traj.getPos(0.1 * dur2);
    expect(pm->addDynamicSphere(behind, 12.0) >= 0,
           "an obstacle appears where the flight has already been");
    expect(pm->revalidateStoredTrajectory(0.4 * dur2, &hit,
                                       path_manager::PathManager::EnvChangeReason::OBSTACLE_BLOCKED),
           "a hazard the flight has already passed does not ground it — the "
           "prefix cannot be unflown");
    pm->clearDynamicObstacles();

    // (5) The trigger that does NOT go through the obstacle topic: obstacles
    // that arrived before the SDF existed are installed by
    // flushPendingObstacles, so that is where they first become able to block
    // anything. revalidateAfterEnvChange drives the same check from there and
    // from the terrain path.
    expect(plan_now(), "the mission re-plans again");
    const double dur3 = pm->executionTrajectory().duration;
    const Eigen::Vector3d on_path = pm->executionTrajectory().traj.getPos(0.5 * dur3);
    expect(pm->addDynamicSphere(on_path, 12.0) >= 0, "an obstacle is placed");
    ann.n = 0;
    pm->revalidateAfterEnvChange(
        "a test-driven environment change",
        path_manager::PathManager::EnvChangeReason::TERRAIN_BLOCKED);
    expect(pm->executionTrajectory().duration <= 0.0,
           "an environment change reported from ANY trigger invalidates a "
           "flight it blocks, not only one that came in on the obstacle topic");
    // The REASON has to survive the trip. It used to be hardcoded to
    // OBSTACLE_BLOCKED inside the check, so a terrain block was announced as
    // an obstacle and TERRAIN_BLOCKED was unreachable on the wire.
    expect(ann.n == 1 &&
               ann.reason ==
                   path_manager::PathManager::EnvChangeReason::TERRAIN_BLOCKED,
           "...and it is announced with the reason the CALLER gave, not one "
           "the check picked");
    pm->clearDynamicObstacles();
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_fm2fail) {
    // [FM2-FAIL] When FM2 cannot produce a geodesic the search FAILS. It used
    // to answer with { start_pt, end_pt } — a two-point straight segment
    // through whatever is in the way — and because the caller treats any
    // result with >= 2 points as a successful search, the mission planned and
    // flew on it. The failure lived only in a log line nothing downstream
    // reads.
    //
    // fm2_max_cells = 1 makes that deterministic: no grid, no field, no
    // geodesic. The obstacle fixtures in `dynprobe` exercise the OTHER exit
    // (the search branch), so without this the extraction-failure exit had no
    // regression at all.
    const auto head = [&]() {
      return mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos,
                    start_vel, start_acc);
    };
    const bool ok = pm->planGlobalTraj(head(), {goal[0]});
    std::cout << "[FM2-FAIL] plan=" << (ok ? 1 : 0)
              << " route=" << pm->lastCommittedRoute().size()
              << " piece_leg=" << pm->lastPieceLeg().size()
              << " pieces=" << pm->executionTrajectory().traj.getPieceNum()
              << " dur=" << pm->executionTrajectory().duration << "\n";
    expect(!ok, "an FM2 grid that cannot be built fails the plan");
    expect(pm->lastCommittedRoute().empty(),
           "...leaving NO committed route — a straight line nobody checked "
           "for obstacles is not an answer to a failed search");
    expect(pm->lastPieceLeg().empty() && pm->legPolicySnapshots().empty(),
           "...and no provenance");
    expect(pm->executionTrajectory().duration <= 0.0,
           "...and nothing executable in the trajectory slot");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_dynprobe) {
    // [DYN-OBSTACLE] The front end must not route through a registered
    // dynamic obstacle, and when it cannot get around one it must say so
    // rather than hand back a straight line.
    //
    // MEASURING THIS IS THE HARD PART, and two earlier attempts got it
    // wrong. addDynamicBox applies a random yaw, so an axis-aligned
    // inside-test is not testing the box. addDynamicSphere calls
    // groundedCenter(centre, radius), which moves the sphere to
    // z = terrain_base + radius — so the collision volume is NOT where it was
    // asked for, and a distance measured to the requested centre says
    // nothing. Both errors reported penetration that was not happening.
    // A sphere has no yaw and its grounded centre is computable here, so
    // this measures against the volume that actually exists.
    const auto head = [&]() {
      return mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos,
                    start_vel, start_acc);
    };
    expect(pm->planGlobalTraj(head(), {goal[0]}), "warm-up builds the SDF");

    const auto grounded = [&](const Eigen::Vector3d &c, double r) {
      double g = 0.0;
      pm->terrainElevation(c.x(), c.y(), &g);
      return Eigen::Vector3d(c.x(), c.y(), (g > 0.0 ? g : 0.0) + r);
    };
    // SEGMENT clearance, not vertex clearance. Two vertices can both sit
    // outside a sphere while the chord between them passes through it, and a
    // vertex-only test calls that clear. Exact point-to-segment distance, so
    // no sampling pitch can hide a chord.
    const auto segDist = [](const Eigen::Vector3d &a, const Eigen::Vector3d &b,
                            const Eigen::Vector3d &c) {
      const Eigen::Vector3d ab = b - a;
      const double L2 = ab.squaredNorm();
      const double t = (L2 > 1e-12)
                           ? std::clamp((c - a).dot(ab) / L2, 0.0, 1.0)
                           : 0.0;
      return (a + t * ab - c).norm();
    };
    const auto clearance = [&](const std::vector<Eigen::Vector3d> &pts,
                               const std::vector<std::pair<Eigen::Vector3d,
                                                           double>> &obs) {
      if (pts.empty()) return std::numeric_limits<double>::quiet_NaN();
      double worst = 1e9;
      for (const auto &o : obs) {
        for (const auto &q : pts)
          worst = std::min(worst, (q - o.first).norm() - o.second);
        for (size_t i = 0; i + 1 < pts.size(); ++i)
          worst = std::min(worst, segDist(pts[i], pts[i + 1], o.first) -
                                      o.second);
      }
      return worst;
    };
    // Trajectory sampled to a SPATIAL pitch rather than a fixed count: a
    // fixed 4000 samples is a different resolution on a 30 u flight than on a
    // 300 u one, and the number that matters is how far apart the samples are
    // in metres.
    const auto trajClearance =
        [&](const std::vector<std::pair<Eigen::Vector3d, double>> &obs) {
      const poly_traj::Trajectory &fl = pm->executionTrajectory().traj;
      if (fl.getPieceNum() == 0) return -1e9;
      const double T = fl.getTotalDuration();
      double len = 0.0;
      Eigen::Vector3d prev = fl.getPos(0.0);
      for (int k = 1; k <= 2000; ++k) {
        const Eigen::Vector3d p = fl.getPos(T * k / 2000.0);
        len += (p - prev).norm();
        prev = p;
      }
      const double pitch = 0.05;   // 5 m at 1 unit = 100 m
      const int n = std::clamp(static_cast<int>(std::ceil(len / pitch)),
                               2000, 400000);
      double worst = 1e9;
      Eigen::Vector3d a = fl.getPos(0.0);
      for (int k = 1; k <= n; ++k) {
        const Eigen::Vector3d b = fl.getPos(T * k / n);
        for (const auto &o : obs) {
          worst = std::min(worst, (b - o.first).norm() - o.second);
          worst = std::min(worst, segDist(a, b, o.first) - o.second);
        }
        a = b;
      }
      return worst;
    };

    // ONE sphere on the corridor: there is room around it, so the route must
    // go around it — not through, and not by refusing the mission.
    {
      const double R = 10.0;
      const Eigen::Vector3d ask(180.0, 150.0, 3.0);
      const std::vector<std::pair<Eigen::Vector3d, double>> obs{
          {grounded(ask, R), R}};
      expect(pm->addDynamicSphere(ask, R) >= 0, "the sphere is registered");
      const bool ok = pm->planGlobalTraj(head(), {goal[0]});
      const auto &route = pm->lastCommittedRoute();
      std::cout << "[DYN] one sphere: plan=" << (ok ? 1 : 0)
                << " route=" << route.size();
      // A refusal may leave the previous flight in the execution slot.
      // Only the route and trajectory from this request have a clearance.
      if (ok) {
        const double rc = clearance(route, obs);
        const double tc = trajClearance(obs);
        std::cout << " route_clearance=" << rc << " traj_clearance=" << tc << "\n";
        expect(route.size() >= 2 && rc > 0.0, "a committed route clears the obstacle");
        expect(tc > 0.0, "the flown trajectory clears the obstacle");
      } else {
        std::cout << " no new trajectory\n";
      }
      expect(ok, "a mission with one avoidable obstacle still plans");
      pm->clearDynamicObstacles();
    }

    // A GENUINELY SEALED corridor. Getting this right needs both traps
    // accounted for at once:
    //   - grounding lifts a sphere to z = base + radius, so at flight
    //     altitude its cross-section is only 2*sqrt(r-1) wide. Ten radius-40
    //     spheres spaced 40 apart look like a wall and leave ~22 u gaps at
    //     z = 3. That fixture was never sealed, and its "+1.02 clearance"
    //     result was the route walking through a gap.
    //   - addDynamicBox applies a random yaw, so no axis-aligned test is
    //     valid for a general box.
    // A box with EQUAL x and y extents defeats both: rotation about z leaves
    // the inscribed cylinder (radius = half the extent) invariant, so a point
    // within that radius in xy is inside the box whatever the yaw. Grounding
    // lifts it by half the z size, and a 200 u tall box then spans the entire
    // 31.8 u map column from the terrain up. Spaced 30 apart with a 20 u
    // inscribed radius, every y is within 15 of a centre — so ANY route point
    // at x = 180 is inside an obstacle, for any yaw and any grounding.
    {
      std::vector<Eigen::Vector3d> centres;
      for (double y = -20.0; y <= 320.0; y += 30.0) {
        pm->addDynamicBox(Eigen::Vector3d(180.0, y, 3.0),
                          Eigen::Vector3d(40.0, 40.0, 200.0));
        centres.emplace_back(180.0, y, 3.0);
      }
      const bool ok = pm->planGlobalTraj(head(), {goal[0]});
      const auto &rt = pm->lastCommittedRoute();
      int pen = 0; double worst = 1e9;
      for (const auto &q : rt) {
        double best = 1e9;
        for (const auto &c : centres)
          best = std::min(best, std::hypot(q.x() - c.x(), q.y() - c.y()));
        worst = std::min(worst, best);
        if (best < 20.0) ++pen;
      }
      int jpen = 0;
      const poly_traj::Trajectory &fl = pm->executionTrajectory().traj;
      if (ok && fl.getPieceNum() > 0) {
        const double T = fl.getTotalDuration();
        for (int k = 0; k <= 4000; ++k) {
          const Eigen::Vector3d p = fl.getPos(T * k / 4000.0);
          double best = 1e9;
          for (const auto &c : centres)
            best = std::min(best, std::hypot(p.x() - c.x(), p.y() - c.y()));
          if (best < 20.0) ++jpen;
        }
      }
      std::cout << "[DYN] WALL(" << centres.size() << " cubes): plan="
                << (ok ? 1 : 0) << " route=" << rt.size()
                << " route_pts_inside=" << pen
                << " min_xy_to_axis=" << worst
                << " traj_pts_inside=" << jpen << "\n";
      // Both halves. "Nothing is inside the wall" is satisfied by a route
      // that does not exist, so it cannot stand alone as the statement that
      // the mission was REFUSED — and a future change that starts returning
      // some other unchecked answer would keep pen == 0 while flying it.
      expect(!ok, "a wall that genuinely blocks the corridor rejects the plan");
      expect(rt.empty(), "...and leaves no committed route");
      // NOT asserted here: an empty trajectory slot. A successful plan ran
      // earlier in this variant and planGlobalTraj does not clear traj_ when
      // it fails, so the slot still holds THAT flight — which is a real
      // observation, not a property of this refusal. `fm2fail` asserts the
      // empty slot instead, where nothing was planned before it and the
      // assertion therefore means something.
      //
      // Whether a failed plan should clear the slot is a separate question
      // with its own blast radius: SegmentChainPlanner deliberately restores
      // a baseline into it after a failed segment, and callers gate execution
      // on the planner's return value rather than on the slot. Left alone
      // rather than changed under an assertion.
      expect(pen == 0,
             "...and in particular no committed route vertex is inside the "
             "wall — being routed through is the failure this replaced");
      expect(jpen == 0, "...nor any point of a flown trajectory");
      pm->clearDynamicObstacles();
    }

    // NEGATIVE: an obstacle AT THE START gets no relief. The start-terrain
    // allowance exists because the mission pins where the aircraft is and it
    // may legitimately begin below the ground-clearance margin. An obstacle
    // there is a different thing entirely — a real obstruction — and an
    // earlier version of the exemption waved through everything inside a ball
    // of the margin around BOTH endpoints, obstacles included.
    {
      const double R = 5.0;
      const std::vector<std::pair<Eigen::Vector3d, double>> obs{
          {grounded(start_pos, R), R}};
      expect(pm->addDynamicSphere(start_pos, R) >= 0,
             "an obstacle is placed on the mission start");
      const bool ok = pm->planGlobalTraj(head(), {goal[0]});
      const double rc = clearance(pm->lastCommittedRoute(), obs);
      std::cout << "[DYN] obstacle at start: plan=" << (ok ? 1 : 0)
                << " route=" << pm->lastCommittedRoute().size()
                << " clearance=" << rc << "\n";
      expect(!ok || rc > 0.0,
             "either the route leaves it entirely or the mission is refused "
             "— what it may NOT do is fly through an obstacle because it "
             "happens to sit where the takeoff allowance applies");
      pm->clearDynamicObstacles();
    }

    // The takeoff allowance belongs to a call that starts WHERE THE
    // AIRCRAFT IS — not to whichever leg happens to be numbered zero.
    // planGlobalTraj is re-entered for chain junctions and transition
    // handoffs, and each of those calls has its own leg 0; gating on seg == 0
    // alone handed all of them an allowance meant for a mission start.
    //
    // Driven through the PRODUCTION path, one plan per source over the SAME
    // low-altitude start. What this pins is the WIRING — that the allowance
    // is not handed out on seg == 0 alone, which is what it used to do and
    // what a searcher-level call could never have caught.
    //
    // It does NOT isolate the predicate: a low start also meets the re-aim
    // policy, which differs by source too, so flipping allowsTakeoffRelief
    // alone does not change these outcomes. The predicate itself is pinned as
    // a pure function in start_claim_test, where the rest of the per-source
    // matrix lives.
    //
    // What it DOES isolate, and what was not known when it was written: this
    // is the only fixture that pins the [FM2-FINAL-CLEAR] gate's CALL SITE.
    // Deleting the gate makes all three of these plan (measured: chain=1
    // handoff=1 derived=1, three checks die). The gate's RULE is pinned
    // separately in `finalclear`. NOTE (re-measured 2026-08-18, merged tree):
    // deleting the obstacle half no longer passes the sweep -- it kills
    // finalclear (69/70). The merged-in `envchange` variant also depends on
    // obstacleBlocked inside polylineClear, through
    // PathManager::revalidateStoredTrajectory. The older wording said the
    // opposite and was measured before that merge.
    {
      using SS = path_manager::StartStateSource;
      double g = 0.0;
      pm->terrainElevation(start_pos.x(), start_pos.y(), &g);
      // 0.15 u over the ground, against a 0.60 u clearance margin: inside the
      // margin, so the route can only be produced under the allowance.
      const Eigen::Vector3d low(start_pos.x(), start_pos.y(),
                                (g > 0.0 ? g : 0.0) + 0.15);
      const auto tryFrom = [&](SS src, bool acc_prescribed) {
        path_manager::StartHead h;
        h.src = src;
        h.pos_u = low;
        h.vel_u = start_vel;
        h.acc_u = start_acc;
        h.acc_prescribed = acc_prescribed;
        return pm->planGlobalTraj(h, {goal[0]});
      };
      // CONTROL: the same sources at a NORMAL altitude. Without it, "the
      // junction start failed" would not distinguish the missing allowance
      // from the source simply being unable to plan this mission at all.
      // They all plan fine up here.
      const auto tryHigh = [&](SS src, bool acc_prescribed) {
        path_manager::StartHead h;
        h.src = src;
        h.pos_u = start_pos;      // the ordinary mission start altitude
        h.vel_u = start_vel;
        h.acc_u = start_acc;
        h.acc_prescribed = acc_prescribed;
        return pm->planGlobalTraj(h, {goal[0]});
      };
      std::cout << "[TAKEOFF-CTRL] high: chain=" << tryHigh(SS::CHAIN_JUNCTION, true)
                << " handoff=" << tryHigh(SS::TRANSITION_HANDOFF, true)
                << " derived=" << tryHigh(SS::TRAJECTORY_DERIVED, false) << "\n";
      const bool ok_speed  = tryFrom(SS::STATED_SPEED, false);
      const bool ok_vector = tryFrom(SS::STATED_VECTOR, false);
      const bool ok_chain  = tryFrom(SS::CHAIN_JUNCTION, true);
      const bool ok_handoff= tryFrom(SS::TRANSITION_HANDOFF, true);
      const bool ok_derived= tryFrom(SS::TRAJECTORY_DERIVED, false);
      std::cout << "[TAKEOFF] stated_speed=" << ok_speed
                << " stated_vector=" << ok_vector
                << " chain=" << ok_chain << " handoff=" << ok_handoff
                << " derived=" << ok_derived << "\n";
      expect(ok_speed && ok_vector,
             "a start the OPERATOR stated may begin inside the terrain "
             "margin — the mission put the aircraft there");
      expect(!ok_chain,
             "a CHAIN_JUNCTION start may not: the planner chose that point");
      expect(!ok_handoff,
             "...nor a TRANSITION_HANDOFF start");
      expect(!ok_derived,
             "...nor one read off a trajectory already in flight");
    }

    // NEGATIVE, and the one that isolates the rule: an obstacle small enough
    // to lie ENTIRELY inside the start-relief arc. The big sphere above is
    // refused either way, because it extends far past the allowance — so it
    // cannot tell "obstacles are never exempt" from "the allowance is short".
    // This one can: r = 1.5 grounds to a centre 1.5 above the terrain, so at
    // flight altitude it is a ~1.4 u disc over the start, and leaving it
    // costs less travel than the 5 * 0.60 = 3.0 u allowance.
    {
      const double R = 1.5;
      const std::vector<std::pair<Eigen::Vector3d, double>> obs{
          {grounded(start_pos, R), R}};
      expect(pm->addDynamicSphere(start_pos, R) >= 0,
             "a SMALL obstacle is placed on the mission start");
      const bool ok = pm->planGlobalTraj(head(), {goal[0]});
      const double rc = clearance(pm->lastCommittedRoute(), obs);
      std::cout << "[DYN] small obstacle inside the relief arc: plan="
                << (ok ? 1 : 0) << " route="
                << pm->lastCommittedRoute().size() << " clearance=" << rc
                << "\n";
      expect(!ok || rc > 0.0,
             "an obstacle wholly inside the takeoff allowance is still an "
             "obstacle — the allowance is for TERRAIN clearance only");
      pm->clearDynamicObstacles();
    }

    // NEGATIVE: a buried GOAL is refused. The goal gets no allowance at all —
    // a destination inside an obstacle is a mission that cannot be flown, and
    // saying so is the answer.
    {
      const double R = 5.0;
      const std::vector<std::pair<Eigen::Vector3d, double>> obs{
          {grounded(goal[0], R), R}};
      expect(pm->addDynamicSphere(goal[0], R) >= 0,
             "an obstacle is placed on the mission goal");
      const bool ok = pm->planGlobalTraj(head(), {goal[0]});
      const double rc = clearance(pm->lastCommittedRoute(), obs);
      std::cout << "[DYN] obstacle at goal: plan=" << (ok ? 1 : 0)
                << " route=" << pm->lastCommittedRoute().size()
                << " clearance=" << rc << "\n";
      expect(!ok || rc > 0.0,
             "a goal inside an obstacle is refused, not reached through it");
      pm->clearDynamicObstacles();
    }

    // A DENSE BARRIER ARRAY — deliberately NOT called sealed, because it is
    // not. Grounding lifts each radius-40 sphere to z = base + 40, so at
    // flight altitude the cross-sections are only 2*sqrt(r-1) wide and ~22 u
    // gaps remain between centres 40 apart. Before the route was validated
    // the planner threaded one of those gaps at +1.02, and reading that as
    // "sealed, and it got through cleanly" is what made me retract a real
    // defect. It is kept as the case that LOOKS impassable and is not.
    // Whatever comes back, it may not be a route through them.
    {
      std::vector<std::pair<Eigen::Vector3d, double>> obs;
      for (double y = -40.0; y <= 340.0; y += 40.0) {
        pm->addDynamicSphere(Eigen::Vector3d(180.0, y, 3.0), 40.0);
        obs.emplace_back(grounded(Eigen::Vector3d(180.0, y, 3.0), 40.0), 40.0);
      }
      const bool ok = pm->planGlobalTraj(head(), {goal[0]});
      const double rc = clearance(pm->lastCommittedRoute(), obs);
      const double tc = ok ? trajClearance(obs) : std::numeric_limits<double>::quiet_NaN();
      std::cout << "[DYN] barrier-array(" << obs.size() << "): plan="
                << (ok ? 1 : 0)
                << " route=" << pm->lastCommittedRoute().size()
                << " route_clearance=" << rc << " traj_clearance=" << tc
                << "\n";
      // Pinned, not either/or. Threading these gaps costs less than the
      // dynamic-obstacle berth the system asks for, so the validated front
      // end refuses — and an "either outcome is fine" assertion would have
      // let a silent return to threading pass as success.
      expect(!ok,
             "a barrier whose gaps cost more berth than dyn_obstacle_margin "
             "allows is REFUSED, not threaded");
      expect(pm->lastCommittedRoute().empty(),
             "...leaving no route behind");
      pm->clearDynamicObstacles();
    }
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_transwp) {
    // [LEG-POLICY] The scope contract for transition + multi-waypoint.
    //
    // plan() dispatches TRANSITION_REQUIRED at :426, BEFORE planImpl's
    // single-goal guard, so the coordinator really does see the full
    // waypoint list — the earlier claim that multi-leg missions cannot
    // reach a stitched flight was simply wrong, and this variant is the
    // measurement that settles it.
    const Eigen::Vector3d v32(1.6, 0.0, 1.0);  // 188.7 m/s at 32 deg
    std::vector<Eigen::Vector3d> legs;
    legs.push_back(0.5 * (start_pos + goal[0]));
    legs.push_back(goal[0]);
    const auto fly = [&]() {
      return chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR,
                               start_pos, v32, start_acc, false), legs, {});
    };

    // ZONE-FREE: supported, and it flies. Nothing to attribute means the
    // plan-wide snapshot is valid and is the right answer, so refusing this
    // would be removing working behaviour to make a comment true.
    const path_manager::PlanResult r0 = fly();
    std::cout << "[TRANS-WP] no zones: outcome=" << (int)r0.outcome
              << " reason=" << (int)r0.reason
              << " legs=" << pm->legPolicySnapshots().size()
              << " pieces=" << pm->executionTrajectory().traj.getPieceNum() << "\n";
    expect(r0.hasTrajectory(),
           "a multi-waypoint TRANSITION mission with no zones flies — it "
           "reaches the stitched path that planImpl's guard hides");
    expect(pm->legPolicySnapshots().size() == 2,
           "...over a genuinely multi-leg committed route");

    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_stageorder) {
    // [PA-5] The FM2 STAGE ORDER, pinned through the PRODUCTION entry point.
    //
    //     raw FM2  ->  obstacles only  ->  terrain lift  ->  final full check
    //
    // Every piece of this was already covered and the ORDER was not. On
    // 2026-08-18 an abort/cancel merge took the other side of one hunk and
    // moved the terrain half from the final stage up to the raw stage. That
    // is a real regression — the lift sweep exists to fix exactly what the
    // raw stage would then refuse, and under the shipped front_end: fm2 the
    // refusal is terminal because no A* pool is allocated to fall back to.
    // It passed 86 registered tests, 70 chain variants and a live mission.
    //
    // finalclear pins the same two predicates as PURE FUNCTIONS and could not
    // see it: the question is not what polylineClear computes, it is WHICH
    // STAGE CALLS WHICH. So this variant drives astarSearchAndGetSimplePath
    // itself, with no A* pool ever allocated, which is the shipped shape.
    //
    // The fixture: flat ground with one wide ridge across the whole corridor.
    // A route flown at z = 3.0 over a 2.6 u ridge has 0.4 u of clearance
    // against a 0.6 u margin — inside the margin, so the raw geodesic is NOT
    // terrain-clear, and NOT blocked either, so the lift sweep can raise it.
    // No obstacle anywhere: the SDF is a slab that is switched off.
    struct OffField : public path_planner::sdf::IDistanceField {
      double x0{0.0};
      bool on{false};
      float getDistance(const Eigen::Vector3d &p) const override {
        return on ? static_cast<float>(std::abs(p.x() - x0)) : 1e9f;
      }
      bool getDistanceAndGradient(const Eigen::Vector3d &p, float *d,
                                  Eigen::Vector3d *g) const override {
        if (d) *d = getDistance(p);
        if (g) *g = Eigen::Vector3d(p.x() >= x0 ? 1.0 : -1.0, 0.0, 0.0);
        return true;
      }
      bool hasData() const override { return true; }
    };

    // Constants MEASURED, not guessed. The first fixture written here used a
    // 6 u ridge and the geodesic simply climbed over it (FM2-SWEEP lifted=0),
    // so the raw form was already terrain-clear and the mutation below
    // SURVIVED — the test proved nothing. A parameter sweep over ridge
    // height / width / ceiling found the shape that actually produces the
    // condition: a ridge NARROWER than the coarse FM2 cell (k=3 x 0.5 =
    // 1.5 u), which the coarse speed map under-resolves, so the geodesic
    // threads it at an altitude the fine-pitch rule calls too close.
    //
    //   sweep result at this shape: FM2-SWEEP lifted=7, route 14 pts
    //   same shape with the raw stage judging terrain: route 0 pts
    const double kMargin  = 0.6;
    const double kRidgeZ  = 2.9;      // route flies 3.0 -> 0.1 u clearance
    const double kRidgeLo = 20.0;     // 0.8 u wide, under the 1.5 u coarse cell
    const double kRidgeHi = 20.8;
    const double kRouteZ  = 3.0;
    const auto terrain = [&](double x, double y) -> float {
      (void)y;
      return (x >= kRidgeLo && x <= kRidgeHi) ? (float)kRidgeZ : 0.0f;
    };

    OffField field;
    path_planner::search::PathSearcher as;
    as.setObstacleMargin(kMargin);
    as.setSDF(&field, Eigen::Vector3d(-5.0, -5.0, -2.0),
              Eigen::Vector3d(60.0, 30.0, 20.0), 0.5, 0.25);
    as.setTerrainHeightmap(terrain, 1.0);
    as.setFrontEnd(path_planner::search::PathSearcher::FrontEnd::FM2);
    as.setFm2CoarseK(3);
    // NO initGridMap: the shipped fm2 configuration never allocates the A*
    // pool (path_manager.cpp guards it on front_end != "fm2"). If the FM2
    // stage refuses, there is nothing to fall back to — which is the whole
    // reason the raw criterion has to be the one no later stage can fix.

    const Eigen::Vector3d A(2.0, 10.0, kRouteZ), B(40.0, 10.0, kRouteZ);

    // (1) The mission plans. Under the correct stage order the raw geodesic
    //     may sit inside the terrain margin over the ridge, the sweep lifts
    //     it, and the final gate passes.
    std::vector<Eigen::Vector3d> route =
        as.astarSearchAndGetSimplePath(0.5, A, B, 0, /*is_takeoff_leg=*/false);
    std::printf("  [PA5] route pts=%zu\n", route.size());
    expect(route.size() >= 2,
           "a route whose RAW form grazes terrain but carries no obstacle "
           "still plans — the lift sweep is allowed to do its job");

    if (route.size() >= 2) {
      // (2) What came back really is clear by the FINAL rule. If the sweep
      //     did not actually repair anything this would fail, and the test
      //     would be measuring the wrong thing.
      Eigen::Vector3d bad;
      expect(as.polylineClear(route, &bad, 0.0),
             "...and the returned route passes the FINAL rule "
             "(terrain + obstacles), so the repair really happened");

      // (3) The repair was REAL, not incidental. The route that came back is
      //     not the straight chord: the sweep lifted vertices into it. If a
      //     future change made the geodesic simply fly over the ridge, this
      //     count would collapse to 2 and the mutation below would stop being
      //     discriminating — which is exactly how the first draft of this
      //     fixture failed, silently.
      expect(route.size() > 2,
             "the route carries repair vertices — a 2-point route here would "
             "mean the geodesic cleared the ridge on its own and this fixture "
             "no longer reproduces the condition");
      const std::vector<Eigen::Vector3d> chord = {A, B};
      expect(as.polylineObstacleClear(chord, &bad),
             "the corridor carries no obstacle at all — so anything the raw "
             "stage refuses here, it refuses for TERRAIN");
    }

    // (4) An obstacle on the raw path is refused AT THE RAW STAGE. No lift
    //     gets a route out of a solid volume, so this one must not wait.
    //
    //     "It came back empty" is NOT enough to pin that: if the raw stage
    //     let the blocked geodesic through, the FINAL gate would refuse it
    //     and the result would be empty either way. Measured — a mutation
    //     that deleted the raw check outright survived this fixture until
    //     the assertion below was added.
    //
    //     What separates them is WHERE the refusal is logged. The raw refusal
    //     goes to the LogManager, which this fixture does not install, so it
    //     leaves no trace; the final gate shouts [FM2-FINAL-CLEAR] through
    //     RCLCPP_ERROR onto stderr. So: stderr must stay SILENT of that tag.
    field.on = true;
    field.x0 = 20.0;                    // slab across the corridor
    std::string cap_path = "/tmp/pa5_blocked_stderr.txt";
    std::string console;
    {
      std::fflush(stderr);
      int saved = dup(STDERR_FILENO);
      int fd = open(cap_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
      dup2(fd, STDERR_FILENO);
      std::vector<Eigen::Vector3d> blocked =
          as.astarSearchAndGetSimplePath(0.5, A, B, 0, false);
      std::fflush(stderr);
      dup2(saved, STDERR_FILENO);
      close(fd); close(saved);
      std::ifstream in(cap_path);
      std::stringstream ss; ss << in.rdbuf(); console = ss.str();
      std::printf("  [PA5] blocked pts=%zu\n", blocked.size());
      expect(blocked.empty(),
             "an obstacle ON the raw path produces NO route — there is no A* "
             "pool to fall back to, so this must be a refusal and not a "
             "straight line through the slab");
    }
    expect(console.find("[FM2-FINAL-CLEAR]") == std::string::npos,
           "...and it was refused at the RAW stage, not carried to the final "
           "gate — the final gate never had to speak");

    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_finalclear) {
    // [FM2-FINAL-CLEAR] The route-validation contract, pinned as the PURE
    // PREDICATE it is. Two halves, and only one of them was covered.
    //
    // The searcher's own fixtures reach these rules only through a full FM2
    // plan. That pins the CALL SITE -- deleting the final gate outright makes
    // `dynprobe`'s [TAKEOFF] arms plan a route from a start inside the
    // terrain margin, which is a real refusal and a real regression.
    //
    // RE-MEASURED 2026-08-18 on the merged tree (70 variants), because the
    // old sentence here said the sweep "passes clean with the OBSTACLE half
    // of polylineClear deleted (measured, 68 variants)". It does not any more:
    //
    //   obstacle half deleted -> 69/70   dies: finalclear
    //   terrain  half deleted -> 68/70   dies: dynprobe, finalclear
    //
    // Two things changed. This fixture now covers the obstacle half itself,
    // and the merged-in `envchange` variant reaches polylineClear through
    // PathManager::revalidateStoredTrajectory with a dynamic sphere, which
    // only the obstacle half can see. The original reasoning -- that every
    // obstacle the harness can build is grounded, so a terrain lift moves a
    // point AWAY from one and the post-sweep obstacle case has no natural
    // fixture -- still explains why the rule is stated directly here.
    //
    // A slab of ZERO thickness at a known x. obstacle_margin_ is what gives
    // it width, so the fixture states the margin's role instead of hiding it
    // inside the geometry.
    struct SlabField : public path_planner::sdf::IDistanceField {
      double x0;
      bool on{true};
      explicit SlabField(double x) : x0(x) {}
      float getDistance(const Eigen::Vector3d &p) const override {
        return on ? static_cast<float>(std::abs(p.x() - x0)) : 1e9f;
      }
      bool getDistanceAndGradient(const Eigen::Vector3d &p, float *d,
                                  Eigen::Vector3d *g) const override {
        if (d) *d = getDistance(p);
        if (g) *g = Eigen::Vector3d(p.x() >= x0 ? 1.0 : -1.0, 0.0, 0.0);
        return true;
      }
      bool hasData() const override { return true; }
    };
    // Terrain: flat 0, with one 2 u ridge whose position the case chooses.
    // 5.0 u tall against a route flying at z = 3, so the ridge is a genuine
    // clearance violation and not a margin graze.
    double ridge_lo = 1e9, ridge_hi = 1e9, ridge_ymax = 1e9;
    const auto terrain = [&](double x, double y) -> float {
      return (x >= ridge_lo && x <= ridge_hi && y <= ridge_ymax) ? 5.0f : 0.0f;
    };

    SlabField slab(1.0);
    slab.on = false;
    path_planner::search::PathSearcher as;
    as.setObstacleMargin(0.6);
    as.setSDF(&slab, Eigen::Vector3d(-50.0, -50.0, -50.0),
              Eigen::Vector3d(400.0, 400.0, 400.0), 0.4, 0.1);
    as.setTerrainHeightmap(terrain, 2.0);

    const double relief = as.startTerrainReliefArc();
    expect(std::abs(relief - 3.0) < 1e-9,
           "the takeoff allowance is 5 x the 0.60 u margin");

    // A straight 60 u run at z = 3. Two vertices only: every violation below
    // is strictly INSIDE a segment, which is the case a vertex-only check
    // would wave through.
    const std::vector<Eigen::Vector3d> line = {{0.0, 0.0, 3.0},
                                               {60.0, 0.0, 3.0}};
    Eigen::Vector3d hit;

    // (1) THE RAW/FINAL SPLIT. A ridge at x in [40, 42] is terrain, not
    // geometry -- the raw stage must pass it (the lift sweep is what repairs
    // it) and the final stage must refuse it. One polyline, two answers: that
    // difference IS the split, and a mutation collapsing either direction
    // shows up here and nowhere else.
    ridge_lo = 40.0; ridge_hi = 42.0;
    expect(as.polylineObstacleClear(line, &hit),
           "the RAW stage passes a terrain-violating seed -- the sweep has "
           "not run yet");
    expect(!as.polylineClear(line, &hit, 0.0),
           "...and the FINAL stage refuses the same polyline");
    expect(hit.x() >= 40.0 - 1e-6 && hit.x() <= 42.0 + 1e-6,
           "...naming a point on the ridge, not the first vertex");

    // (2) The terrain allowance is an ARC BUDGET, and it is short. Same
    // ridge, moved inside and then just outside the 3.0 u allowance.
    ridge_lo = 1.0; ridge_hi = 2.0;
    expect(as.polylineClear(line, &hit, relief),
           "a terrain violation wholly inside the takeoff allowance is "
           "permitted");
    expect(!as.polylineClear(line, &hit, 0.0),
           "...and the SAME violation is refused when no allowance applies");
    ridge_lo = 4.0; ridge_hi = 5.0;
    expect(!as.polylineClear(line, &hit, relief),
           "a terrain violation past the allowance is refused");

    // (3) OBSTACLES ARE NEVER EXEMPT -- not even wholly inside the takeoff
    // allowance, which is the one place a reader might expect otherwise.
    // This is the check that dies when the obstacle half is deleted; nothing
    // in the variant sweep did.
    ridge_lo = 1e9; ridge_hi = 1e9;           // terrain out of the way
    slab.on = true; slab.x0 = 1.0;            // arc 1.0, allowance 3.0
    expect(!as.polylineClear(line, &hit, relief),
           "an obstacle inside the takeoff allowance is still refused -- the "
           "allowance is for TERRAIN clearance only");
    expect(std::abs(hit.x() - 1.0) <= 0.6 + 1e-6,
           "...naming a point within the margin of the slab");
    expect(!as.polylineObstacleClear(line, &hit),
           "...and the RAW stage refuses it too: geometry cannot be lifted "
           "out of");
    slab.on = false;

    // (4) The arc is measured ALONG THE POLYLINE, not as a radius from the
    // start. The route goes out to y = 20, steps across, and comes back down
    // beside itself, so its far end sits 2 u from the start in SPACE and
    // 40 u along the PATH. The ridge is planted only where that return leg
    // is -- x in [1.5, 2.5] and low y, which the outbound leg (x = 0) and the
    // crossing leg (y = 20) both miss. A radius-based allowance would exempt
    // the violation for being 2.8 u from the start; an arc-based one spends
    // its 3.0 u in the first three metres of flight and has none left.
    const std::vector<Eigen::Vector3d> hook = {{0.0, 0.0, 3.0},
                                               {0.0, 20.0, 3.0},
                                               {2.0, 20.0, 3.0},
                                               {2.0, 0.0, 3.0}};
    ridge_lo = 1.5; ridge_hi = 2.5; ridge_ymax = 2.0;
    expect(!as.polylineClear(hook, &hit, relief),
           "the allowance is spent along the ROUTE, not inside a ball around "
           "the start");
    expect((hit - hook.front()).norm() < relief,
           "...and the point it refuses is CLOSER to the start than the "
           "allowance is long -- which is what makes this an arc rule");
    ridge_ymax = 1e9;

    // (5) The arc accumulates ACROSS segments rather than resetting at each
    // vertex. Vertices at 0/2/4; the ridge sits at arc ~4.5, on the third
    // segment. Per-segment accounting would see 0.5 u of it and exempt it.
    const std::vector<Eigen::Vector3d> steps = {{0.0, 0.0, 3.0},
                                                {2.0, 0.0, 3.0},
                                                {4.0, 0.0, 3.0},
                                                {60.0, 0.0, 3.0}};
    ridge_lo = 4.4; ridge_hi = 4.6;
    expect(!as.polylineClear(steps, &hit, relief),
           "the allowance is consumed across vertices, not restarted at "
           "each one");
    ridge_lo = 2.4; ridge_hi = 2.6;
    expect(as.polylineClear(steps, &hit, relief),
           "...while a violation genuinely inside the first 3.0 u still "
           "passes, whichever segment it falls on");

    // (6) Fail-closed on a degenerate input. "Not enough polyline to judge"
    // is not the same as "clear", and the searcher's return path treats a
    // false here as a refusal.
    ridge_lo = 1e9; ridge_hi = 1e9;
    const std::vector<Eigen::Vector3d> one = {{0.0, 0.0, 3.0}};
    expect(!as.polylineClear(one, &hit, 0.0),
           "a single-point polyline is refused, not called clear");
    expect(!as.polylineObstacleClear(one, &hit),
           "...by the raw stage as well");

    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_cutarc) {
    // [LEG-POLICY] cutAtArc's tag rule, pinned as a PURE FUNCTION. Its only
    // production consumer is the transition path, which does not read the
    // tags yet, so an off-by-one in the suffix would have sat here unnoticed
    // — a mutation was tried against the transition variants and neither
    // died. Nothing about that rule needs a mission to check it.
    //
    // A straight 4-vertex route, 3 edges, arc lengths 0/10/20/30, with the
    // last edge on a different leg so a shifted suffix is visible in the
    // VALUES and not only in the length.
    const std::vector<Eigen::Vector3d> route = {
        {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {20.0, 0.0, 0.0}, {30.0, 0.0, 0.0}};
    const std::vector<double> cap = {1.0, 2.0, 3.0, 4.0};
    const std::vector<size_t> tags = {0, 0, 1};   // edge i -> leg
    std::vector<Eigen::Vector3d> out;
    std::vector<double> ocap;
    std::vector<size_t> oleg;
    const auto cut = [&](double s_cut, const std::vector<size_t> &in) {
      out.clear(); ocap.clear(); oleg.clear();
      return chain.cutAtArc(route, cap, s_cut, &out, &ocap, in, &oleg);
    };
    const auto shows = [&](const std::vector<size_t> &want) {
      if (oleg.size() != want.size()) return false;
      for (size_t i = 0; i < want.size(); ++i)
        if (oleg[i] != want[i]) return false;
      return true;
    };

    // (1) inside an edge: the cut splits edge 0 and BOTH halves keep it, so
    // the surviving tail still starts on edge 0.
    expect(cut(5.0, tags), "a cut inside the first edge succeeds");
    expect(out.size() == 4 && oleg.size() + 1 == out.size(),
           "...one tag per surviving edge");
    expect(shows({0, 0, 1}), "...and the tail is the whole tag list");

    // (2) exactly on a vertex: nothing of edge 0 survives, so the tail starts
    // on edge 1. This is the boundary an off-by-one lands on either side of.
    expect(cut(10.0, tags), "a cut exactly on a vertex succeeds");
    expect(out.size() == 3 && shows({0, 1}),
           "...and the tail starts on the edge LEAVING that vertex");

    // (3) the coincident branch: the cut lands within the dedup tolerance of
    // the next vertex, so the code advances past the edge it consumed.
    expect(cut(19.9995, tags), "a cut a hair short of a vertex succeeds");
    expect(out.size() == 2 && shows({1}),
           "...and lands on the same tail as landing on the vertex would");

    // (4) near the end: one edge left, and it is the last one.
    expect(cut(29.0, tags), "a cut inside the last edge succeeds");
    expect(out.size() == 2 && shows({1}), "...leaving only that edge's tag");

    // (5) tags that do not describe this route are refused whole. Not
    // truncated, not padded — a wrong-length tag list is not evidence.
    expect(cut(5.0, {0, 0}), "a cut with a short tag list still cuts");
    expect(oleg.empty(), "...but publishes NO provenance for it");

    // (6) past the end there is nothing to chain over.
    expect(!cut(30.0, tags), "a cut at or past the total arc length fails");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_legmid) {
    // [LEG-POLICY] The optimizer's OTHER clean_path insertion. A route short
    // enough not to be subdivided arrives as two vertices, which is one MINCO
    // piece — too few — so a midpoint is planted, and the tag vector has to be
    // grown with it exactly as the lead-in case does. Nothing in the shipped
    // configuration reaches this: it needs a mission short enough that the
    // whole route is one undivided edge.
    const Eigen::Vector3d near_goal = start_pos + Eigen::Vector3d(20.0, 0.0, 0.0);
    const bool ok = pm->planGlobalTraj(
        mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos,
               start_vel, start_acc),
        {near_goal});
    expect(ok, "the short mission plans");
    const poly_traj::Trajectory &flight = pm->executionTrajectory().traj;
    const auto &route = pm->lastCommittedRoute();
    const auto &pl = pm->lastPieceLeg();
    std::cout << "[LEG-MID] route=" << route.size()
              << " pieces=" << flight.getPieceNum()
              << " piece_leg=" << pl.size() << "\n";
    expect(route.size() == 2,
           "the route really is a single undivided edge — the premise");
    expect(flight.getPieceNum() == 2,
           "...so a midpoint was planted and the trajectory has two pieces");
    // Not just "the sizes agree": 0 == 0 agrees too, and the first draft of
    // this variant reported that as a pass while the mission was not flying
    // at all.
    expect(!pl.empty() && pl.size() == static_cast<size_t>(flight.getPieceNum()),
           "the tag vector grew with it");
    if (pl.size() == 2)
      expect(pl[0] == 0 && pl[1] == 0,
             "...both halves of the split edge on the one leg there is");

    // A REFUSED plan must not leave this map standing. The entry gate returns
    // before anything is written, so without a reset at the top the accessor
    // would still describe the plan above — and both halves would be
    // individually well-formed, so no size check could catch the mismatch.
    // This assertion belongs HERE, where a successful plan has just left a
    // NON-EMPTY map: asserting it after a plan that legitimately produced
    // none passes without testing anything.
    expect(!pm->lastPieceLeg().empty(), "the map above is non-empty — the "
                                        "premise for the check below");
    expect(!pm->planGlobalTraj(path_manager::StartHead{}, {near_goal}),
           "an UNSPECIFIED head is refused at the entry gate");
    expect(pm->lastPieceLeg().empty(),
           "...and the refused call leaves NO piece map from the plan before "
           "it");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_legtags || with_legleadin) {
    // [LEG-POLICY] step 2: edge provenance survives the two transforms that
    // rewrite the route's point list after the search — corner fillets and
    // the piece-boundary subdivision. Tags are carried through both; nothing
    // is re-derived by projecting the final geometry back onto the legs.
    //
    // A corner at `mid` guarantees the fillet actually fires at the leg
    // junction, which is the one place a tag can be attributed to the wrong
    // leg: the fillet DELETES the junction vertex and replaces it with an arc
    // belonging to neither leg alone.
    // Several corner geometries, not one. The arc's sample count is
    // ceil(|P1-P2| / 3), so the corner angle decides whether it comes out odd
    // or even — and the even-N forcing that puts the split exactly on the
    // apex is invisible at a corner that was already even. One `mid` tested
    // the split's existence but not its placement.
    const std::vector<Eigen::Vector3d> mids =
        with_legleadin
            ? std::vector<Eigen::Vector3d>{{180.0, 80.0, 3.0}}
            : std::vector<Eigen::Vector3d>{
                  {180.0, 80.0, 3.0},   {180.0, 40.0, 3.0},
                  {150.0, 100.0, 3.0},  {200.0, 60.0, 4.0},
              };
    for (const auto &mid : mids) {
      const std::string at_mid =
          " [mid " + std::to_string((int)mid.x()) + "," +
          std::to_string((int)mid.y()) + "]";
      const bool ok = pm->planGlobalTraj(
          mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos,
                 start_vel, start_acc),
          {mid, goal[0]});
      expect(ok, "the two-leg mission plans" + at_mid);
      if (!ok) continue;

      const auto &route = pm->lastCommittedRoute();
      const auto &tags = pm->lastCommittedRouteEdgeLeg();
      expect(!tags.empty() && tags.size() + 1 == route.size(),
             "every route EDGE carries a leg, so tags are one shorter than "
             "vertices" + at_mid);
      expect(pm->lastCommittedRouteEpoch() != 0,
             "...stamped with the epoch they index into" + at_mid);
      if (tags.empty() || tags.size() + 1 != route.size()) continue;

      size_t transitions = 0, at = 0;
      bool monotone = true;
      for (size_t i = 0; i + 1 < tags.size(); ++i) {
        if (tags[i + 1] < tags[i]) monotone = false;
        if (tags[i + 1] != tags[i]) { ++transitions; at = i + 1; }
      }
      expect(monotone,
             "legs appear in flight order along the route (never backwards)" +
                 at_mid);
      expect(tags.front() == 0, "the route leaves on leg 0" + at_mid);
      expect(tags.back() == 1, "and arrives on leg 1" + at_mid);
      expect(transitions == 1,
             "a two-leg route changes hands exactly once — no leg is dropped "
             "and none reappears" + at_mid);

      // Where it changes hands. The junction vertex is `mid` itself when no
      // fillet is placed, and the arc apex when one is — either way it is the
      // route vertex CLOSEST to mid, because the arc is symmetric about the
      // corner and the apex is its nearest point to it. An off-by-one in the
      // subdivision, an arc attributed wholly to one side, or a split that
      // misses the apex all move the handover off that vertex, and none of
      // them needs the test to know the fillet radius or the edge lengths.
      size_t closest = 0;
      double best = std::numeric_limits<double>::max();
      for (size_t i = 0; i < route.size(); ++i) {
        const double d = (route[i] - mid).norm();
        if (d < best) { best = d; closest = i; }
      }
      std::cout << "[LEG-TAGS]" << at_mid << " route=" << route.size()
                << " epoch=" << pm->lastCommittedRouteEpoch()
                << " hands over at " << at << " (|.-mid|="
                << (route[at] - mid).norm() << "), nearest is " << closest
                << " (" << best << ")\n";
      expect(at == closest,
             "the handover sits on the vertex nearest the junction "
             "waypoint" + at_mid);

      // ...and the same ownership after the solve. Route edge i becomes MINCO
      // piece i, so the map is only usable if it is exactly as long as the
      // trajectory that actually came out — the optimizer withholds it
      // otherwise. This is what turns a flight time into a policy: find the
      // piece, read its leg.
      const poly_traj::Trajectory &flight = pm->executionTrajectory().traj;
      const auto &pl = pm->lastPieceLeg();
      if (with_legleadin) {
        // The lead-in plants an extra vertex just past the start, so the
        // trajectory carries one piece MORE than the route had edges. If the
        // tag vector is not grown alongside it, every tag from the start
        // onwards describes the wrong piece — and the size check makes the
        // optimizer withhold the map rather than publish the shift.
        expect(flight.getPieceNum() == static_cast<int>(route.size()),
               "the lead-in added a piece" + at_mid);
        expect(pl.size() >= 2 && pl[0] == pl[1] && pl[0] == 0,
               "...and both halves of the split first edge stay on leg 0" +
                   at_mid);
      } else {
        expect(flight.getPieceNum() ==
                   static_cast<int>(route.size()) - 1,
               "no insertion: one piece per route edge" + at_mid);
      }
      expect(!pl.empty() &&
                 pl.size() == static_cast<size_t>(flight.getPieceNum()),
             "one leg per MINCO piece of the trajectory that was stored" +
                 at_mid);
      if (!pl.empty() &&
          pl.size() == static_cast<size_t>(flight.getPieceNum())) {
        size_t p_trans = 0, p_count = 0;
        bool p_monotone = true;
        for (size_t i = 0; i + 1 < pl.size(); ++i) {
          if (pl[i + 1] < pl[i]) p_monotone = false;
          if (pl[i + 1] != pl[i]) { ++p_count; p_trans = i + 1; }
        }
        expect(p_monotone && p_count == 1 && pl.front() == 0 &&
                   pl.back() == 1,
               "the pieces change hands once, in flight order" + at_mid);
        // The piece boundary is where the flight passes the junction. Walk
        // the trajectory and find the piece holding the closest approach to
        // mid; it must be one of the two the handover separates. (Not an
        // exact index: the optimized curve rounds the corner, so the nearest
        // approach can fall either side of the boundary — but never pieces
        // away from it, which is what a shifted map would produce.)
        const double T = flight.getTotalDuration();
        double best_t = 0.0, best_d = std::numeric_limits<double>::max();
        for (int k = 0; k <= 2000; ++k) {
          const double t = T * k / 2000.0;
          const double d = (flight.getPos(t) - mid).norm();
          if (d < best_d) { best_d = d; best_t = t; }
        }
        double rem = best_t;
        const int pi = flight.locatePieceIdx(rem);
        std::cout << "[LEG-TAGS]" << at_mid << " pieces=" << pl.size()
                  << " hand over between " << (p_trans - 1) << " and "
                  << p_trans << "; closest approach to mid in piece " << pi
                  << " (" << best_d << ")\n";
        expect(std::abs(pi - static_cast<int>(p_trans)) <= 1,
               "the piece flying nearest the junction is the one the pieces "
               "change hands at" + at_mid);
      }
    }
    const Eigen::Vector3d mid = mids.front();
    const auto &route = pm->lastCommittedRoute();

    // The inherited-route branch runs no search at all, so it never reaches
    // the epoch reset that clears the per-leg captures. Before this was
    // handled, a chained re-solve over a supplied route read the PREVIOUS
    // plan's legs as though they described this one.
    const auto inherited = route;   // by value: the call overwrites route
    const auto inherited_cap = pm->lastCommittedCapRef();
    const auto inherited_tags = pm->lastCommittedRouteEdgeLeg();
    const uint64_t good_epoch = pm->lastCommittedRouteEpoch();
    const auto resolve = [&](const path_manager::PathManager::RouteProvenance
                                 *prov) {
      return pm->planGlobalTraj(
          mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos,
                 start_vel, start_acc),
          {mid, goal[0]}, ego_planner::TailBoundary{}, false, &inherited,
          inherited_cap.size() == inherited.size() ? &inherited_cap : nullptr,
          false, prov);
    };

    // Order matters: each refusal clears the captures, so the accepting case
    // has to run while there is still something to keep.
    path_manager::PathManager::RouteProvenance good{&inherited_tags,
                                                    good_epoch};
    expect(resolve(&good), "the same route re-solves as an inherited route");
    expect(pm->lastCommittedRouteEdgeLeg().size() == inherited_tags.size(),
           "provenance minted in the CURRENT epoch is accepted with it");
    expect(pm->legPolicySnapshots().size() == 2,
           "...and the per-leg captures it indexes are kept");

    // The epoch is the whole guard: same tags, one epoch stale. Nothing about
    // the tag vector itself says it describes a different search.
    path_manager::PathManager::RouteProvenance stale{&inherited_tags,
                                                     good_epoch + 1};
    expect(resolve(&stale), "a stale-epoch re-solve still plans");
    expect(pm->lastCommittedRouteEdgeLeg().empty(),
           "...but its tags are refused: they name legs from another search");
    expect(pm->legPolicySnapshots().empty(),
           "...and the captures they would have indexed are dropped with them");

    expect(resolve(nullptr), "a re-solve with no provenance still plans");
    expect(pm->lastCommittedRouteEdgeLeg().empty(),
           "a route that arrived from outside has NO provenance — not leg 0 "
           "by default");

    // A plan that is REFUSED at the entry gate must not leave the previous
    // plan's products standing behind the accessors. Those returns fire
    // before anything is written, so without a reset at the top the audit
    // would size a stale map against a trajectory it never came from — and
    // both halves would be individually well-formed, so no size check could
    // catch it. A default-constructed head is UNSPECIFIED, which is the
    // cheapest of those refusals to reach.
    expect(!pm->planGlobalTraj(path_manager::StartHead{}, {goal[0]}),
           "an UNSPECIFIED head is refused at the entry gate");
    expect(pm->lastPieceLeg().empty() &&
               pm->lastCommittedRouteEdgeLeg().empty() &&
               pm->lastCommittedRouteEpoch() == 0,
           "...and the refused call leaves NO provenance from the plan before "
           "it");
    expect(pm->lastCommittedRoute().empty() &&
               pm->lastCommittedCapRef().empty(),
           "...nor the committed route it never produced");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_headsrc) {
    // The PLUMBING, not the pure function. The policy matrix in
    // start_claim_test asserts applyHeadPolicy on hand-built objects and
    // passed while production re-derived the source from a boolean at the
    // far end of the call chain — TRAJECTORY_DERIVED arrived as
    // CHAIN_JUNCTION and silently lost its floor correction. These drive
    // the real entry points.
    const double floor_u = pm->cruiseFloorUnits();
    expect(floor_u > 0.0, "the cruise floor is available");
    const Eigen::Vector3d slow =
        Eigen::Vector3d(1.0, 0.0, 0.0) * (0.5 * floor_u);

    // 1. In ROUTE mode a TRAJECTORY_DERIVED head below the floor IS raised.
    //    This is the case the re-derivation broke: it is our own product,
    //    so it may be repaired, and the repaired plan must fly.
    const path_manager::PlanResult rd =
        chain.plan(mkHead(path_manager::StartStateSource::TRAJECTORY_DERIVED,
                          start_pos, slow, start_acc),
                   goal, {});
    expect(rd.hasTrajectory(),
           "a TRAJECTORY_DERIVED head below the floor flies");
    // The DECISION, and that it was reached at all. "!floored" alone is
    // ambiguous between "decided not to" and "never ran".
    expect(chain.lastHeadPolicy().evaluated,
           "...the head policy actually RAN");
    expect(chain.lastHeadPolicy().source ==
               path_manager::StartStateSource::TRAJECTORY_DERIVED,
           "...on the source it was given, not a re-derived one");
    expect(chain.lastHeadPolicy().floored,
           "...and the floor correction was APPLIED");

    // 2. The SAME state stated by an operator is refused, never raised.
    const path_manager::PlanResult sv =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR,
                          start_pos, slow, start_acc),
                   goal, {});
    expect(!sv.hasTrajectory(),
           "the same speed STATED is refused, not raised");
    // Which refusal depends on where the speed sits relative to the
    // transition model — 0.5x the floor is above the activation speed, so it
    // classifies TRANSITION_REQUIRED and the coordinator answers. Pinning a
    // particular reason here would pin that unrelated fact. The contract is
    // the ASYMMETRY: the identical state is repaired when we authored it and
    // refused when an operator stated it.
    expect(rd.hasTrajectory() && !sv.hasTrajectory(),
           "...and that asymmetry is the contract: same state, repaired as "
           "ours, refused as theirs");
    // NOT "!floored" — that state is refused by the classifier before the
    // head policy is ever reached, so !floored would pass because nothing
    // ran. The honest assertion is that nothing ran.
    expect(!chain.lastHeadPolicy().evaluated,
           "...and it was refused UPSTREAM: the head policy never ran");

    // A stated vector INSIDE the cruise band does reach the policy, and is
    // left alone there. This is the row that pins "stated is not touched".
    const Eigen::Vector3d cruising =
        Eigen::Vector3d(0.0, 1.0, 0.0) * (1.05 * floor_u);
    const path_manager::PlanResult svc =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR,
                          start_pos, cruising, start_acc),
                   goal, {});
    (void)svc;
    expect(chain.lastHeadPolicy().evaluated,
           "an in-band STATED_VECTOR reaches the head policy");
    expect(chain.lastHeadPolicy().source ==
               path_manager::StartStateSource::STATED_VECTOR,
           "...with its own source");
    expect(!chain.lastHeadPolicy().floored &&
               !chain.lastHeadPolicy().reaimed,
           "...and is neither floored nor re-aimed");

    // 3. A default-constructed head is refused rather than planned from.
    //    StartHead{} is UNSPECIFIED, so "required parameter" guarantees the
    //    CALL, not the VALUE.
    // Ordering matters here: the plan immediately above SUCCEEDED and left
    // evaluated=true behind. If resetPlanState() does not precede the
    // fail-closed entry checks, this refusal returns while the audit still
    // shows the PREVIOUS plan's answer — which is how a reader concludes a
    // refused mission had its head policy applied.
    expect(chain.lastHeadPolicy().evaluated,
           "the previous plan left an evaluated policy behind");
    const path_manager::PlanResult un =
        chain.plan(path_manager::StartHead{}, goal, {});
    expect(!un.hasTrajectory(), "an UNSPECIFIED head is refused");
    expect(un.reason == path_manager::PlanReason::INITIAL_STATE_UNSPECIFIED,
           "...as INITIAL_STATE_UNSPECIFIED");
    expect(!chain.lastHeadPolicy().evaluated,
           "...and the audit shows NOTHING RAN — not the previous plan's "
           "answer");
    expect(!chain.lastFlightVerdict().evaluated,
           "...the flight verdict is cleared too");

    // 4. A non-finite head is refused too.
    path_manager::StartHead nan_head =
        mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos,
               Eigen::Vector3d(std::nan(""), 0.0, 0.0), start_acc);
    const path_manager::PlanResult nn = chain.plan(nan_head, goal, {});
    expect(!nn.hasTrajectory(), "a non-finite head is refused");
    expect(nn.reason == path_manager::PlanReason::INITIAL_STATE_MALFORMED,
           "...as INITIAL_STATE_MALFORMED");
    // --- planOverRoute is PUBLIC and re-entrant ---------------------------
    // The audit state used to be cleared only in plan(), so a direct
    // re-call that returned at the input contract left the previous call's
    // answers readable.
    {
      std::vector<Eigen::Vector3d> route;
      std::vector<double> cap;
      double fe = 0.0;
      const auto ok_head =
          mkHead(path_manager::StartStateSource::TRAJECTORY_DERIVED,
                 start_pos, Eigen::Vector3d(1.8, 0.0, 0.0), start_acc);
      const bool committed =
          chain.commitRoute(ok_head, goal, false, &route, &cap, &fe);
      expect(committed, "a route commits for the re-entrancy check");
      if (committed) {
        chain.planOverRoute(route, cap, fe, ok_head, goal, false, {});
        expect(chain.lastHeadPolicy().evaluated,
               "a direct planOverRoute leaves an evaluated audit");

        // Now a call that dies at the input contract: a cap of the wrong
        // size. Everything must read NOT evaluated.
        std::vector<double> short_cap(cap.begin(), cap.end() - 1);
        const auto bad =
            chain.planOverRoute(route, short_cap, fe, ok_head, goal, false, {});
        expect(!bad.hasTrajectory(), "a mismatched cap is refused");
        expect(!chain.lastHeadPolicy().evaluated,
               "...and the head-policy audit is cleared, not stale");
        expect(!chain.lastFlightVerdict().evaluated,
               "...and so is the flight verdict");
        expect(chain.lastPhaseSpans().empty(),
               "...and so are the phase spans");

        // The prefix/source invariant must fire even on a route so short
        // that the auto-N fallback would otherwise return first. That
        // fallback only exists in AUTO mode, so the check has to run there
        // — with chain/segments fixed it never triggers and the ordering
        // this asserts is not exercised at all.
        // AUTO must be latched by a plan() call: planOverRoute never reads
        // the option (readSegmentsOption runs in plan()), so forcing the
        // parameter alone leaves auto_segments_ false and the fallback this
        // is meant to out-race never triggers.
        force("chain/segments", 0);
        chain.plan(ok_head, goal, {});       // latches auto_segments_
        std::vector<Eigen::Vector3d> tiny(route.begin(), route.begin() + 2);
        std::vector<double> tiny_cap(cap.begin(), cap.begin() + 2);
        const auto ho_head =
            mkHead(path_manager::StartStateSource::TRANSITION_HANDOFF,
                   start_pos, Eigen::Vector3d(1.8, 0.0, 0.0), start_acc,
                   true);
        const auto bad2 = chain.planOverRoute(tiny, tiny_cap, fe, ho_head,
                                              goal, false, {}, nullptr);
        expect(!bad2.hasTrajectory(),
               "a TRANSITION_HANDOFF head with NO prefix is refused");
        expect(bad2.reason ==
                   path_manager::PlanReason::TRANSITION_ADAPTER_UNSOUND,
               "...as TRANSITION_ADAPTER_UNSOUND, even on a route short "
               "enough that auto-N falls back first");
        force("chain/segments", 3);
      }
    }

    // --- the OTHER real policy call site ---------------------------------
    // PathManager::planGlobalTraj applies the same policy and has its own
    // audit; a regression reading only the chain's accessor pins only one
    // of the two.
    {
      const bool ok = pm->planGlobalTraj(
          mkHead(path_manager::StartStateSource::TRAJECTORY_DERIVED,
                 start_pos, Eigen::Vector3d(1.8, 0.0, 0.0), start_acc),
          goal);
      expect(ok, "a direct planGlobalTraj succeeds");
      expect(pm->lastHeadPolicy().evaluated,
             "...and PathManager's own audit says the policy ran");
      expect(pm->lastHeadPolicy().source ==
                 path_manager::StartStateSource::TRAJECTORY_DERIVED,
             "...on the source it was given");
      const bool bad = pm->planGlobalTraj(path_manager::StartHead{}, goal);
      expect(!bad, "an UNSPECIFIED head is refused there too");
      expect(!pm->lastHeadPolicy().evaluated,
             "...and that audit is cleared, not the previous call's answer");
    }

    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_capstart) {
    // A start speed stated EXACTLY at the planning cap must be CRUISE_VALID.
    // Eight of the ten shipped missions state exactly optimization/max_vel *
    // unit = 200.0 m/s, and the handoff ceiling comparison was a strict
    // vm > vmax with no tolerance — so those missions sat on the last bits
    // of the first-leg direction normalization (|dir| = 1 +- 1e-16 puts vm
    // at 200.0 +- 2e-14) and passed or classified TRANSITION_REQUIRED by
    // rounding. Nothing flipped that coin while the scalar form bypassed the
    // validator; unifying the two forms started flipping it, and
    // r5_extended_corridor came up tails in a live sweep.
    double mv = 2.0;
    if (node->has_parameter("optimization/max_vel"))
      node->get_parameter("optimization/max_vel", mv);
    const Eigen::Vector3d dir =
        Eigen::Vector3d(-0.0916, -0.9958, 0.0).normalized();
    const Eigen::Vector3d at_cap = dir * mv;

    // The VALIDATOR directly, because going through plan() only exercises
    // whichever way this particular direction happens to round — the first
    // attempt at this variant picked a direction that rounds DOWN, so it
    // passed with the strict comparison too and pinned nothing.
    //
    // The contract is: exactly at the cap passes, one ULP above the cap
    // still passes (that is arithmetic noise, not a faster aircraft), and a
    // real overspeed is still refused.
    expect(pm->stateEnvelopeProblem(at_cap).empty(),
           "a state exactly AT the handoff ceiling is accepted");
    const double one_ulp_over = std::nextafter(mv, 1e9);
    expect(pm->stateEnvelopeProblem(dir * one_ulp_over).empty(),
           "...and one ULP above it too — that is rounding, not overspeed");

    // ALL FOUR speed boundaries, three points each: exactly at it passes,
    // half an epsilon past it passes, two epsilons past it is refused. One
    // rule, one constant, four limits — the ceiling was fixed alone first
    // and the floor turned out to have the identical defect: the unit round
    // trip (FSM divides by initial_speed_unit_m, the gate multiplies back by
    // dynamics_unit_xy_m) puts the direction (1,1,0) at 2.8e-14 m/s BELOW a
    // floor commanded exactly, and (-18.3, -199.2, 0) — r5's real first-leg
    // aim — with it.
    {
      // Derived, never assumed: the test's unit and epsilon must be the ones
      // the RUNTIME uses, or the assertion drifts from the code the moment
      // either is retuned. That is the same class as the harness reading its
      // scenarios from a different tree than the binary.
      double um_xy = 100.0;
      if (node->has_parameter("optimization/dynamics_unit_xy_m"))
        node->get_parameter("optimization/dynamics_unit_xy_m", um_xy);
      const double eps_u =
          path_manager::PathManager::kSpeedBoundaryEpsMps / um_xy;
      const Eigen::Vector3d diag =
          Eigen::Vector3d(1.0, 1.0, 0.0).normalized();
      const double floor_u = pm->cruiseFloorUnits();
      expect(floor_u > 0.0, "the cruise floor is available to test against");

      // FLOOR. The diagonal is the direction that actually rounds under.
      expect(pm->stateEnvelopeProblem(diag * floor_u).empty(),
             "exactly AT the margin-backed cruise floor passes (diagonal — "
             "the direction that rounds under)");
      expect(pm->stateEnvelopeProblem(diag * (floor_u - 0.5 * eps_u)).empty(),
             "floor - 0.5 um/s passes");
      expect(!pm->stateEnvelopeProblem(diag * (floor_u - 2.0 * eps_u)).empty(),
             "floor - 2 um/s is refused — the rule is 1 um/s, not 'small'");
    }

    // The TOLERANCE ITSELF, both sides of it. Checking "1 ULP passes, 1%
    // fails" leaves everything from 0.1 to 1.9 m/s passing as well, so it
    // pins the sign of the fix and not its value — the earlier claim that
    // the mutation bracketed 1 um/s was wrong. kCapEpsMps is 1e-6 m/s and
    // the frame is 100 m per unit, so 1 um/s is 1e-8 u/s.
    const double half_eps_over = mv + 0.5e-8;    // cap + 0.5 um/s
    const double two_eps_over  = mv + 2.0e-8;    // cap + 2   um/s
    expect(pm->stateEnvelopeProblem(dir * half_eps_over).empty(),
           "cap + 0.5 um/s is INSIDE the tolerance and passes");
    const std::string just_over =
        pm->stateEnvelopeProblem(dir * two_eps_over);
    expect(!just_over.empty(),
           "cap + 2 um/s is OUTSIDE it and is refused — the tolerance is "
           "1 um/s, not 'some small number'");

    const std::string over = pm->stateEnvelopeProblem(dir * (mv * 1.01));
    expect(!over.empty(),
           "...and a genuine 1% overspeed is refused as well");
    expect(over.find("maximum") != std::string::npos ||
               over.find("cap") != std::string::npos,
           "...for the ceiling, by name");

    for (int form = 0; form < 2; ++form) {
      const bool as_vector = (form == 1);
      const path_manager::PlanResult r =
          as_vector
              ? chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, at_cap, start_acc, false), goal, {})
              : chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, at_cap, start_acc, false), goal, {});
      const std::string tag = as_vector ? " (vector form)" : " (scalar form)";
      expect(r.hasTrajectory(),
             "a start stated exactly AT the planning cap plans" + tag);
      expect(r.reason != path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED &&
                 r.reason !=
                     path_manager::PlanReason::TRANSITION_GENERATION_FAILED,
             "...and is not pushed into the transition regime by rounding" +
                 tag);
    }
    // The remaining two boundaries live in classifyStartState, which is
    // private — so they are exercised through plan() and read off the
    // REASON. Below the activation speed there is no transition model and
    // the answer is INITIAL_MODE_UNSUPPORTED; at or above it the state is
    // TRANSITION_REQUIRED and the mission goes somewhere else, whatever the
    // coordinator then decides.
    {
      const auto *dyn = pm->dynamicsParams();
      expect(dyn != nullptr, "the dynamics model is available");
      if (dyn) {
        double UM = 100.0;
        if (node->has_parameter("optimization/dynamics_unit_xy_m"))
          node->get_parameter("optimization/dynamics_unit_xy_m", UM);
        const double eps_u =
            path_manager::PathManager::kSpeedBoundaryEpsMps / UM;
        const double act_u = dyn->model_activation_speed_mps / UM;
        const Eigen::Vector3d diag =
            Eigen::Vector3d(1.0, 1.0, 0.0).normalized();
        const auto reason_at = [&](double mag_u) {
          return chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, diag * mag_u, start_acc, false), goal, {})
              .reason;
        };
        const auto UNSUP = path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED;
        expect(reason_at(act_u) != UNSUP,
               "exactly AT the transition activation speed is not "
               "UNSUPPORTED");
        expect(reason_at(act_u - 0.5 * eps_u) != UNSUP,
               "activation - 0.5 um/s is not UNSUPPORTED either");
        expect(reason_at(act_u - 2.0 * eps_u) == UNSUP,
               "activation - 2 um/s IS UNSUPPORTED — the same 1 um/s rule");

        const double max_u = dyn->speed_max_mps / UM;
        expect(reason_at(max_u) != UNSUP,
               "exactly AT the model maximum speed is not UNSUPPORTED");
        expect(reason_at(max_u + 0.5 * eps_u) != UNSUP,
               "model max + 0.5 um/s is not UNSUPPORTED either");
        expect(reason_at(max_u + 2.0 * eps_u) == UNSUP,
               "model max + 2 um/s IS UNSUPPORTED");
      }
    }

    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_reststart) {
    // A STATED rest start. Legal to say (parseStartClaim accepts it, so the
    // operator's words survive intact); refused here, BY NAME, and never
    // raised to the margin-backed cruise floor — a clamped rest start publishes a flight
    // that begins at 131.8 m/s when the mission asked for 0.
    //
    // The refusal must be model-INDEPENDENT. Justifying it with the stall
    // floor would leave it unrefused under optimization/dynamics_enable:
    // false, where the floor does not exist; a zero head has no direction in
    // any configuration.
    for (int pass = 0; pass < 2; ++pass) {
      const bool dyn_on = (pass == 0);
      force("optimization/dynamics_enable", dyn_on);
      // force() alone does NOT reach the optimizer: dynamics_enable_ is
      // latched by setParam at init, so the second pass silently ran with
      // dynamics still ON and the model-independence claim went untested.
      // A forced re-init is what re-reads the parameter surface.
      pm->initOptimizer(/*force_reinit=*/true);
      expect(pm->dynamicsParams() != nullptr ? dyn_on : !dyn_on,
             std::string("the dynamics model really is ") +
                 (dyn_on ? "ON" : "OFF") + " for this pass");
      // Both stated forms, since the contract is that they agree.
      const path_manager::PlanResult rs =
          chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, Eigen::Vector3d::Zero(), start_acc, false), goal, {});
      const path_manager::PlanResult rv =
          chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, Eigen::Vector3d::Zero(), start_acc, false), goal, {});
      const std::string tag = dyn_on ? " (dynamics ON)" : " (dynamics OFF)";
      expect(!rs.hasTrajectory(),
             "a stated rest start is REFUSED, not clamped to the floor" + tag);
      expect(rs.reason == path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED,
             "...as INITIAL_MODE_UNSUPPORTED, not UNSPECIFIED — the mission "
             "did say something" + tag);
      expect(!rv.hasTrajectory() && rv.reason == rs.reason,
             "...and the vector form of the same rest start agrees" + tag);
    }
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_nophasedirect) {
    // unsafedirect with ONE difference: chain/phase/enable is OFF. That
    // variant is the only one asserting the direct gate's refusal
    // direction, and it runs with the flag ON — so re-wrapping the gate in
    // "if (phase enabled)" would not have failed a single check anywhere in
    // the suite. The flag is the whole point of the comparison, so nothing
    // else may differ.
    force("chain/phase/enable", false);
    force("optimization/audit_envelope_peak_max", 0.01);
    const path_manager::PlanResult r =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc, false), goal, {});
    expect(!r.hasTrajectory(),
           "with phase OFF the direct product is still gated and refused");
    expect(r.reason == path_manager::PlanReason::DIRECT_FALLBACK_UNSAFE,
           "...as DIRECT_FALLBACK_UNSAFE");
    expect(pm->executionTrajectory().duration == 0.0 &&
               pm->executionTrajectory().start_time == 0.0,
           "...and the stored trajectory stops being executable");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_badspans) {
    // A real flight to judge: plan once, keep the stored trajectory.
    const path_manager::PlanResult r0 =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc, false), goal, {});
    expect(r0.hasTrajectory(), "fixture plan succeeds");
    const poly_traj::Trajectory traj = pm->executionTrajectory().traj;
    const double T = traj.getTotalDuration();
    using PK = path_manager::SegmentChainPlanner::PhaseKind;
    // Each span-contract violation must yield UNEVALUATED.
    expect(!chain.evaluateFlight(traj, {{T * 0.5, PK::CRUISE, "short"}},
                                 nullptr, 0)
                .evaluated,
           "last span not covering the flight -> UNEVALUATED");
    expect(!chain.evaluateFlight(
                  traj, {{T * 0.6, PK::CRUISE, "a"}, {T * 0.4, PK::CRUISE,
                                                      "b"}}, nullptr, 0)
                .evaluated,
           "non-increasing t_end -> UNEVALUATED");
    expect(!chain.evaluateFlight(
                  traj, {{T * 0.5, PK::CRUISE, "cruise"},
                         {T, PK::TRANSITION, "late-transition"}}, nullptr, 0)
                .evaluated,
           "TRANSITION after cruise -> UNEVALUATED");
    expect(!chain.evaluateFlight(
                  traj, {{T * 0.5, PK::TERMINAL, "terminal"},
                         {T, PK::CRUISE, "tail"}}, nullptr, 0)
                .evaluated,
           "TERMINAL not last -> UNEVALUATED");
    // The UNEVALUATED -> FAILED(+storage invalidated) verdict mapping is
    // pinned through the PUBLIC path only now (stitchedVerdictResult went
    // private with the coordinator): the transition coordinator variants
    // exercise it end-to-end via planOverRoute. This variant owns the
    // evaluateFlight span contract alone — an intentional coverage
    // relocation, recorded in the privatizing commit.
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_overrouteretry) {
    // Coordinator retry pattern, with the leak actually FORCED (review
    // find: piece-count equality on two clean calls never exercised the
    // merge decrement the RAII exists to undo).
    //   A: clean reference call
    //   B: one-shot mid-segment failure -> merge ladder decrements
    //      segments_ mid-plan; after return segments() must be the
    //      confirmed N again
    //   C: clean call — must reproduce A to solver determinism (duration
    //      bitwise, junction PVA), proving B leaked nothing.
    std::vector<Eigen::Vector3d> route;
    std::vector<double> cap;
    double fe_ms = 0.0;
    expect(chain.commitRoute(mkHead(path_manager::StartStateSource::TRAJECTORY_DERIVED, start_pos, start_vel, start_acc), goal, false, &route, &cap, &fe_ms),
           "commitRoute produces the route");
    const int n_confirmed = chain.segments();
    const path_manager::PlanResult ra = chain.planOverRoute(route, cap, fe_ms, mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc), goal, false, {});
    expect(ra.hasTrajectory(), "reference call succeeds");
    const poly_traj::Trajectory ref = pm->executionTrajectory().traj;

    force("chain/jitter/fail_segment", 2);  // one-shot: forces a merge
    const path_manager::PlanResult rb = chain.planOverRoute(route, cap, fe_ms, mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc), goal, false, {});
    expect(rb.hasTrajectory(), "merged call still delivers a trajectory");
    expect(node->get_parameter("chain/jitter/fail_segment").as_int() == 0,
           "fault injection consumed (the failure was actually injected)");
    // The MERGE must be what repaired it — not the single-shot fallback
    // (review find: at N=3 the protected phase boundaries exhausted the
    // ladder and the fallback produced a false positive here).
    expect(rb.outcome == path_manager::PlanOutcome::SUCCESS,
           "merge rescue stays SUCCESS (no fallback, no degrade)");
    expect(rb.reason != path_manager::PlanReason::SINGLE_PLAN_FALLBACK,
           "repair was the merge ladder, not the single-shot fallback");
    expect(chain.segments() == n_confirmed,
           "segments() restored to the confirmed N after the merge call");

    const path_manager::PlanResult rc = chain.planOverRoute(route, cap, fe_ms, mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc), goal, false, {});
    expect(rc.hasTrajectory(), "post-merge clean call succeeds");
    const poly_traj::Trajectory &out = pm->executionTrajectory().traj;
    std::cout << "overrouteretry: ref " << ref.getPieceNum() << " pieces "
              << ref.getTotalDuration() << " s vs post-merge "
              << out.getPieceNum() << " pieces " << out.getTotalDuration()
              << " s\n";
    expect(out.getPieceNum() == ref.getPieceNum(),
           "post-merge clean call reproduces the reference piece count");
    expect(std::abs(out.getTotalDuration() - ref.getTotalDuration()) < 1e-9,
           "duration reproduced within deterministic tolerance");
    bool junc_ok = true;
    for (int j = 1; j < ref.getPieceNum() && junc_ok; ++j)
      junc_ok = (out.getJuncPos(j) - ref.getJuncPos(j)).norm() < 1e-9 &&
                (out.getJuncVel(j) - ref.getJuncVel(j)).norm() < 1e-9 &&
                (out.getJuncAcc(j) - ref.getJuncAcc(j)).norm() < 1e-9;
    expect(junc_ok, "every junction P/V/A reproduced within deterministic "
                    "tolerance (no plan-state leak)");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_overroutebad) {
    std::vector<Eigen::Vector3d> route;
    std::vector<double> cap;
    double fe_ms = 0.0;
    expect(chain.commitRoute(mkHead(path_manager::StartStateSource::TRAJECTORY_DERIVED, start_pos, start_vel, start_acc), goal, false, &route, &cap, &fe_ms),
           "commitRoute produces a route to tamper with");
    // (a) truncated cap — the silent-abandonment case
    std::vector<double> cap_bad(cap.begin(), cap.end() - 1);
    const path_manager::PlanResult ra = chain.planOverRoute(route, cap_bad, fe_ms, mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc), goal, false, {});
    expect(!ra.hasTrajectory() &&
               ra.detail.find("cap size") != std::string::npos,
           "mismatched cap FAILS with the invariant named");
    // (b) head displaced off the route start
    const path_manager::PlanResult rb = chain.planOverRoute(route, cap, fe_ms, mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos + Eigen::Vector3d(1.0, 0.0, 0.0), start_vel, start_acc), goal, false, {});
    expect(!rb.hasTrajectory() &&
               rb.detail.find("head position") != std::string::npos,
           "head off the route start FAILS");
    // (c) NaN vertex
    std::vector<Eigen::Vector3d> route_nan = route;
    route_nan[route_nan.size() / 2].z() = std::nan("");
    const path_manager::PlanResult rc = chain.planOverRoute(route_nan, cap, fe_ms, mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc), goal, false, {});
    expect(!rc.hasTrajectory() &&
               rc.detail.find("non-finite route") != std::string::npos,
           "NaN route vertex FAILS");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_prefixfallback) {
    // The prefix itself is the transition claim. A caller of planOverRoute
    // must not need to duplicate it through setTransitionActive(true).
    std::vector<Eigen::Vector3d> route;
    std::vector<double> cap;
    double fe_ms = 0.0;
    const auto normal_head = mkHead(
        path_manager::StartStateSource::STATED_SPEED,
        start_pos, start_vel, start_acc);
    expect(chain.commitRoute(normal_head, goal, false, &route, &cap, &fe_ms),
           "prefix fallback fixture commits a route");
    path_manager::SegmentChainPlanner::TransitionPrefix prefix;
    Eigen::Matrix<double, 3, 6> coefficients =
        Eigen::Matrix<double, 3, 6>::Zero();
    coefficients.col(4) = start_vel;
    coefficients.col(5) = start_pos - 10.0 * start_vel;
    prefix.traj.emplace_back(10.0, coefficients);
    const auto handoff = mkHead(
        path_manager::StartStateSource::TRANSITION_HANDOFF,
        start_pos, start_vel, start_acc, true);
    force("chain/jitter/fail_segment", -1);
    const auto refused = chain.planOverRoute(
        route, cap, fe_ms, handoff, goal, false, {}, &prefix);
    expect(!refused.hasTrajectory() &&
               refused.detail.find("forbidden while a transition is active") !=
                   std::string::npos,
           "a supplied prefix prevents fallback without a legacy flag");
    expect(node->get_parameter("chain/jitter/fail_segment").as_int() == 0,
           "prefix request reaches and consumes the forced worker failures");
    expect(!chain.lastFlightVerdict().evaluated &&
               chain.lastPhaseSpans().empty(),
           "refused prefix fallback does not claim a direct-flight evaluation");

    force("chain/jitter/fail_segment", -1);
    const auto next = chain.planOverRoute(
        route, cap, fe_ms, normal_head, goal, false, {});
    expect(next.hasTrajectory() &&
               next.reason == path_manager::PlanReason::SINGLE_PLAN_FALLBACK,
           "a subsequent request without a prefix may use direct fallback");
    expect(node->get_parameter("chain/jitter/fail_segment").as_int() == 0 &&
               chain.lastFlightVerdict().evaluated &&
               chain.lastPhaseSpans().size() == 1 &&
               chain.lastPhaseSpans().front().kind ==
                   path_manager::PhaseKind::CRUISE,
           "next request owns its failure injection and direct-flight diagnostics");
    rclcpp::shutdown();
    std::cout << (failures == 0 ? "PASS" : "FAIL") << ": " << failures
              << " failed check(s)\n";
    return failures == 0 ? 0 : 1;
  }

  if (with_transfallback) {
    // Coordinator-style direct drive (plan() would clear the flag at its
    // resetPlanState): commit the route, assert the transition, then make
    // every worker fail so the repair path wants the single-shot fallback —
    // which must now be REFUSED, not a re-plan from the mission start.
    std::vector<Eigen::Vector3d> route;
    std::vector<double> cap;
    double fe_ms = 0.0;
    expect(chain.commitRoute(mkHead(path_manager::StartStateSource::TRAJECTORY_DERIVED, start_pos, start_vel, start_acc), goal, false, &route, &cap, &fe_ms),
           "commitRoute produces the route");
    chain.setTransitionActive(true);
    force("chain/jitter/fail_segment", -1);
    const path_manager::PlanResult r = chain.planOverRoute(route, cap, fe_ms, mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc), goal, false, {});
    expect(!r.hasTrajectory(),
           "transition-active: single-shot fallback refused (FAILED)");
    expect(r.detail.find("forbidden while a transition is active") !=
               std::string::npos,
           "reason states the fallback prohibition");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_handoffcap) {
    // The PRODUCTION declaration is part of the contract: force() would
    // declare the name itself, so a deleted declare_parameter() in
    // PathManager would go unnoticed (review find). Assert it exists
    // FIRST, then use plain set_parameter — which fails on undeclared
    // names — for the rest.
    expect(node->has_parameter("planning/handoff_max_vel_mps"),
           "PathManager declares the handoff cap parameter");
    auto sp = [&](double v) {
      return node->set_parameter(
                     rclcpp::Parameter("planning/handoff_max_vel_mps", v))
          .successful;
    };
    expect(sp(220.0), "set_parameter(220) accepted");
    const std::string ok210 =
        pm->stateEnvelopeProblem(Eigen::Vector3d(2.1, 0.0, 0.0));
    expect(ok210.empty(),
           "handoff cap 220: 210 m/s passes the speed check");
    expect(sp(190.0), "set_parameter(190) accepted");
    const std::string no195 =
        pm->stateEnvelopeProblem(Eigen::Vector3d(1.95, 0.0, 0.0));
    expect(!no195.empty() &&
               no195.find("explicit handoff cap") != std::string::npos,
           "handoff cap 190: 195 m/s refused, reason names the explicit cap");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_initceiling) {
    // 2.1 u/s = 210 m/s level: within the model's 230 m/s but above the
    // frame's max_vel 200 m/s. Must reject on the EFFECTIVE ceiling with
    // the frame cap named in the reason.
    const path_manager::PlanResult r = chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, Eigen::Vector3d(2.1, 0.0, 0.0), start_acc, false), goal, {});
    expect(!r.hasTrajectory(),
           "above-frame-cap commanded speed FAILED (no trajectory)");
    expect(r.reason == path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED,
           "reason is INITIAL_MODE_UNSUPPORTED");
    expect(r.detail.find("default planning cap") != std::string::npos,
           "reason names the DEFAULT planning cap (handoff param unset)");
    expect(node->get_parameter("chain/jitter/fail_segment").as_int() == -1,
           "fault injection still armed — no front-end/optimizer work ran");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_initnan) {
    const path_manager::PlanResult r = chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, Eigen::Vector3d(1.8, 0.0, 0.0), Eigen::Vector3d(0.0, std::nan(""), 0.0), false), goal, {});
    expect(!r.hasTrajectory(), "NaN commanded acceleration FAILED");
    // The reason moved from INITIAL_MODE_UNSUPPORTED to
    // INITIAL_STATE_MALFORMED, and that is more accurate rather than a
    // regression: the head's fail-closed entry check now catches a
    // non-finite PVA before classifyStartState runs. "Unsupported mode" is a
    // statement about the flight regime; a NaN is a statement about the
    // command being unreadable, which is exactly what MALFORMED names.
    // Still refused before any planning work — the third check below.
    expect(r.reason == path_manager::PlanReason::INITIAL_STATE_MALFORMED,
           "reason is INITIAL_STATE_MALFORMED — a NaN is unreadable input, "
           "not an unsupported regime");
    expect(node->get_parameter("chain/jitter/fail_segment").as_int() == -1,
           "fault injection still armed — no front-end/optimizer work ran");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_initaccfail) {
    // Velocity alone is lawful — 180 m/s level. The commanded acceleration
    // (0, 5, 0) u/s² = 500 m/s² lateral (~51 g) is not: the inverse-dynamics
    // stage of the PVA judgment must reject it before any planning.
    const path_manager::PlanResult r =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, Eigen::Vector3d(1.8, 0.0, 0.0), Eigen::Vector3d(0.0, 5.0, 0.0), true), goal, {});
    expect(!r.hasTrajectory(),
           "undeliverable commanded acceleration FAILED (no trajectory)");
    expect(r.reason == path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED,
           "reason is INITIAL_MODE_UNSUPPORTED");
    expect(node->get_parameter("chain/jitter/fail_segment").as_int() == -1,
           "fault injection still armed — no front-end/optimizer work ran");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_synthclamp) {
    // "Synthesized" means the DIRECTION is ours — level, along the first
    // leg — while the SPEED is the mission's own initial_speed_mps. So the
    // two halves get opposite treatment, and this variant pins both.
    //
    // Until the planner owned the initial phase, a sub-floor synthesized
    // start was repaired by the [STALL-FLOOR] clamp and flown, on the
    // reasoning that a synthesized state is our invention to fix. That
    // reasoning only ever covered the direction: raising the speed
    // publishes a flight that begins faster than the mission asked for,
    // which is the same fabrication as inventing a start for a mission
    // that stated none.
    //
    // Half 1: 50 m/s stated, floor ~132 m/s -> refused, not repaired.
    const path_manager::PlanResult r =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, Eigen::Vector3d(0.5, 0.0, 0.0), start_acc, false), goal, {});
    expect(!r.hasTrajectory(),
           "synthesized sub-floor start is REFUSED, not clamped and flown");
    // The REASON is no longer INITIAL_MODE_UNSUPPORTED, and that is the fix
    // rather than a regression. 50 m/s sits above the model activation speed
    // (40) and below the cruise floor (131.8): it is the TRANSITION regime.
    // The scalar form used to be judged by statedStartSpeedProblem, which
    // tested the margin-backed cruise floor and refused outright, so classifyStartState was
    // unreachable from it and a launch-regime start stated as a scalar could
    // never dispatch to the coordinator — while the identical speed stated
    // as a vector did. Now both reach it.
    //
    // So the assertion that matters is not which reason came back, it is
    // that the two stated forms of the SAME physical state agree. That is
    // the contract in one line, and it holds whatever the coordinator then
    // decides.
    const path_manager::PlanResult rv =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_VECTOR, start_pos, Eigen::Vector3d(0.5, 0.0, 0.0), start_acc, false), goal, {});
    expect(r.hasTrajectory() == rv.hasTrajectory() && r.reason == rv.reason,
           "the scalar and vector forms of the same start state get the SAME "
           "outcome — one quantity, one gate");
    expect(r.reason == path_manager::PlanReason::TRANSITION_GENERATION_FAILED,
           "...and a sub-cruise, above-activation start now REACHES the "
           "transition coordinator instead of being refused before it");
    // Half 2: a flyable stated speed still plans, and is still not
    // misread as a launch-regime state — the original coverage, kept.
    const path_manager::PlanResult r2 =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, Eigen::Vector3d(2.0, 0.0, 0.0), start_acc, false), goal, {});
    expect(r2.hasTrajectory(),
           "synthesized start above the floor plans normally");
    expect(r2.outcome == path_manager::PlanOutcome::SUCCESS,
           "single-shot on a below-threshold mission stays SUCCESS");
    expect(r2.reason != path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED,
           "no INITIAL_MODE_UNSUPPORTED misclassification on a flyable "
           "synthesized start");
    // Half 3: the [STALL-FLOOR] clamp is still LIVE and still correct for a
    // head this stack authored itself — an in-flight replan reads its start
    // off the current trajectory (neither commanded nor synthesized), and a
    // converged flight may legitimately dip below the margin-backed floor.
    // Refusing that would strand a flying vehicle over a rounding error.
    // This half is here because the reversal above removed the only variant
    // that reached the clamp at all; without it the clamp ships untested.
    const path_manager::PlanResult r3 =
        chain.plan(mkHead(path_manager::StartStateSource::TRAJECTORY_DERIVED, start_pos, Eigen::Vector3d(0.5, 0.0, 0.0), start_acc, false), goal, {});
    expect(r3.hasTrajectory(),
           "a trajectory-derived sub-floor head is still clamped and flies "
           "(the planner may repair a state it authored itself)");
    expect(r3.reason != path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED,
           "and is not refused as a stated initial state");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_unsafedirect) {
    // Phase requested on a below-threshold mission -> direct fallback. Under
    // the default budget the SAME flight passes the fitness gate and reports
    // DEGRADED; under an impossible peak budget (1%) it must be REFUSED —
    // FAILED(DIRECT_FALLBACK_UNSAFE), never handed to the FSM.
    const path_manager::PlanResult r1 =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc, false), goal, {});
    expect(r1.hasTrajectory(),
           "phase-mode direct fallback flies under the default gate");
    expect(r1.outcome == path_manager::PlanOutcome::DEGRADED,
           "direct fallback reports DEGRADED");
    force("optimization/audit_envelope_peak_max", 0.01);
    const path_manager::PlanResult r2 =
        chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc, false), goal, {});
    expect(!r2.hasTrajectory(), "unsafe direct fallback FAILED, not flown");
    expect(r2.reason == path_manager::PlanReason::DIRECT_FALLBACK_UNSAFE,
           "reason is DIRECT_FALLBACK_UNSAFE");
    rclcpp::shutdown();
    if (failures == 0) { std::cout << "PASS: 0 failed check(s)\n"; return 0; }
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  if (with_departop) start_vel = Eigen::Vector3d(-1.55, 0.41, 0.0);
  // initok: the r5 defect DIRECTION at a lawful γ = 7° (speed 161 m/s) —
  // commanded, so it passes the SAME gate that kills initfail, then the
  // standard flow (junction audit included) must hold. departop doubles as
  // the reverse-horizontal case: 160 m/s level opposite the route is IN the
  // envelope and must never be misclassified as INITIAL_MODE_UNSUPPORTED.
  if (with_initok) start_vel = Eigen::Vector3d(0.0, -1.6, 0.2);
  const bool vel_commanded = with_departop || with_initok;
  // Observe every optimization setting, including transient writes that a
  // final-value check misses. Baseline, route workers and hard-limit
  // fallbacks must all leave the shared mission parameter store untouched.
  std::vector<std::string> profile_keys;
  for (const auto &name : node->list_parameters({}, 0).names)
    if (name.rfind("optimization/", 0) == 0) profile_keys.push_back(name);
  const auto profile_pristine = node->get_parameters(profile_keys);
  size_t profile_parameter_writes = 0;
  const auto profile_parameter_probe = node->add_on_set_parameters_callback(
      [&](const std::vector<rclcpp::Parameter> &changes) {
        for (const auto &change : changes)
          // rclcpp also invokes this callback before inserting a first-use
          // declaration. Only an already declared key can be a mission write.
          if (change.get_name().rfind("optimization/", 0) == 0 &&
              node->has_parameter(change.get_name()))
            ++profile_parameter_writes;
        rcl_interfaces::msg::SetParametersResult accepted;
        accepted.successful = true;
        return accepted;
      });
  const auto check_profile_parameters = [&]() {
    expect(profile_parameter_writes == 0,
           "per-call profiles never write shared optimization parameters");
    expect(node->get_parameters(profile_keys) == profile_pristine,
           "shared optimizer parameters retain their pristine typed values");
  };
  const path_manager::PlanResult pres =
      chain.plan(mkHead(path_manager::StartStateSource::TRAJECTORY_DERIVED, start_pos, start_vel, start_acc, false), goal, mtail);
  check_profile_parameters();

  if (vel_commanded)
    expect(pres.reason != path_manager::PlanReason::INITIAL_MODE_UNSUPPORTED,
           "within-envelope commanded start not misclassified as "
           "INITIAL_MODE_UNSUPPORTED");
  const bool ok = pres.hasTrajectory();
  expect(ok, "chained plan returns success");
  if (!ok) {
    rclcpp::shutdown();
    std::cout << "FAIL: " << failures << " failed check(s)\n";
    return 1;
  }

  const poly_traj::Trajectory &chained = pm->executionTrajectory().traj;
  const poly_traj::Trajectory &baseline = pm->referenceTrajectory().traj;
  expect(chained.getPieceNum() > 0 && baseline.getPieceNum() > 0,
         "both chained and baseline trajectories are stored");

  // Continuity audit across EVERY junction of the stitched trajectory.
  double max_dp = 0.0, max_dv = 0.0, max_da = 0.0;
  int worst_junc = -1;
  for (int j = 1; j < chained.getPieceNum(); ++j) {
    const auto left = chained.getPiece(j - 1);
    const double dur = left.getDuration();
    const double dp = (chained.getJuncPos(j) - left.getPos(dur)).norm();
    const double dv = (chained.getJuncVel(j) - left.getVel(dur)).norm();
    const double da = (chained.getJuncAcc(j) - left.getAcc(dur)).norm();
    if (std::max({dp, dv, da}) > std::max({max_dp, max_dv, max_da}))
      worst_junc = j;
    max_dp = std::max(max_dp, dp);
    max_dv = std::max(max_dv, dv);
    max_da = std::max(max_da, da);
  }
  std::cout << "junctions audited: " << chained.getPieceNum() - 1
            << " (chain seams + internal MINCO joints)\n"
            << "  max |dP| = " << max_dp << " u\n"
            << "  max |dV| = " << max_dv << " u/s\n"
            << "  max |dA| = " << max_da << " u/s^2\n"
            << "  worst junction index: " << worst_junc << '\n';
  expect(max_dp < 1e-6, "position continuous at every junction (< 1e-6 u)");
  expect(max_dv < 1e-6, "velocity continuous at every junction (< 1e-6 u/s)");
  expect(max_da < 1e-6,
         "acceleration continuous at every junction (< 1e-6 u/s^2)");

  // Sanity: the split must not change the flight materially. (A terminal
  // helix deliberately extends the flight past the goal — gate those.)
  const double bt = baseline.getTotalDuration();
  const double ct = chained.getTotalDuration();
  std::cout << "baseline: " << baseline.getPieceNum() << " pieces, " << bt
            << " s | chained: " << chained.getPieceNum() << " pieces, " << ct
            << " s (" << 100.0 * (ct / bt - 1.0) << "% time)\n";
  expect((chained.getJuncPos(0) - start_pos).norm() < 1e-9,
         "chained trajectory starts at the mission start");
  if (!with_terminal) {
    expect(std::abs(ct / bt - 1.0) < 0.15,
           "chained flight time within 15% of the baseline");
    expect((chained.getJuncPos(chained.getPieceNum()) -
            baseline.getJuncPos(baseline.getPieceNum())).norm() < 1e-6,
           "chained and baseline end at the same resolved goal");
  } else {
    // The prescribed helix must exit level, unaccelerated, at the
    // configured AGL over the terrain under its exit point.
    const int M = chained.getPieceNum();
    const Eigen::Vector3d exit_p = chained.getJuncPos(M);
    const Eigen::Vector3d exit_v = chained.getJuncVel(M);
    const Eigen::Vector3d exit_a = chained.getJuncAcc(M);
    double ground = 0.0;
    pm->terrainElevation(exit_p.x(), exit_p.y(), &ground);
    const double want_agl = with_tinyturn ? 1.2 : 0.15;
    expect(std::abs(exit_p.z() - ground - want_agl) < 0.02,
           "terminal helix exits at the configured AGL");
    expect(std::abs(exit_v.z()) < 1e-9 && exit_a.norm() < 1e-9,
           "terminal helix exits level and unaccelerated");
    expect(ct > bt + (with_tinyturn ? 5.0 : 30.0),
           "terminal helix genuinely extends the flight");

    // Heading budget: exit heading vs the helix ENTRY heading (= the
    // baseline's arrival direction — the handoff contract) must differ by
    // exactly -2*pi*turns for a right helix, wrapped. Full turn closes to
    // 0; turns=0.05 must read -18 deg — the triangle branch once delivered
    // half of it, invisible to every continuity check.
    const Eigen::Vector3d in_v = baseline.getJuncVel(baseline.getPieceNum());
    double dth = std::atan2(exit_v.y(), exit_v.x()) -
                 std::atan2(in_v.y(), in_v.x());
    while (dth > M_PI) dth -= 2.0 * M_PI;
    while (dth < -M_PI) dth += 2.0 * M_PI;
    double want = -2.0 * M_PI * helix_turns;  // right turn
    while (want < -M_PI) want += 2.0 * M_PI;
    std::cout << "helix heading change " << dth * 180.0 / M_PI
              << " deg (want " << want * 180.0 / M_PI << ")\n";
    expect(std::abs(dth - want) < 0.01,
           "helix delivers the requested turn angle");

    if (!with_tinyturn) {
      // Constant-speed regression net: piece durations mismatched to their
      // sampled arcs once put a ±1.6% speed ripple and a spurious
      // tangential acceleration (~37% of centripetal) into the
      // "constant-speed" helix. Sample deep inside the hold phase.
      double v_min = std::numeric_limits<double>::infinity(), v_max = 0.0;
      double tang_max = 0.0, lat_max = 0.0;
      for (double tt = ct - 150.0; tt < ct - 5.0; tt += 0.1) {
        const Eigen::Vector3d vv = chained.getVel(tt);
        const Eigen::Vector3d aa = chained.getAcc(tt);
        const double s = vv.head<2>().norm();
        v_min = std::min(v_min, s);
        v_max = std::max(v_max, s);
        const Eigen::Vector2d vh = vv.head<2>().normalized();
        tang_max = std::max(tang_max,
                            std::abs(aa.head<2>().dot(vh)));
        lat_max = std::max(lat_max, aa.head<2>().norm());
      }
      const double cent = v_min * v_min / 58.0;  // v^2/R at default radius
      std::cout << "helix horizontal speed in [" << v_min << ", " << v_max
                << "] u/s; tangential acc max " << tang_max
                << " (centripetal " << cent << "), lateral acc max "
                << lat_max << "\n";
      expect((v_max - v_min) / std::max(1e-9, v_min) < 0.005,
             "helix speed ripple below 0.5% (constant-speed phase)");
      expect(tang_max < 0.02 * cent,
             "no spurious tangential acceleration (< 2% of centripetal)");
      expect(lat_max < 1.05 * cent + 0.02,
             "lateral acceleration bounded by v^2/R (turn radius honored)");
    }
  }

  if (with_route && !with_failtail && !with_arredge2) {
    // (failtail and arredge2 EXPECT the single-shot fallback, where the
    // slots follow single-plan semantics — this assert is for chain
    // successes.)
    // Route mode has no baseline solve: both container slots must carry the
    // SAME chained flight (the comparison channel mirrors it), and the
    // whole-trajectory junction sweep above already covered its seams.
    expect(std::abs(bt - ct) < 1e-9 &&
               baseline.getPieceNum() == chained.getPieceNum(),
           "route mode stores the chained flight in both slots");
  }
  if (with_failtail) {
    expect(pres.outcome == path_manager::PlanOutcome::DEGRADED,
           "all-fail fallback reports DEGRADED");
  }
  if (with_profilebaseline)
    expect(chain.lastPhaseSpans().size() == static_cast<size_t>(segments),
           "full baseline profile solves every segment, including duplicate last-wins ceiling");
  if (with_profilefallback) {
    expect(pres.detail.find("hard limits preserved conservatively") != std::string::npos,
           "forced fallback reports conservative hard-limit preservation");
    expect(chain.lastPhaseSpans().size() == 1,
           "hard-limit fallback records one evaluated direct span");
    expect(chained.getVel(0.5 * ct).norm() < 1.9,
           "hard-limit fallback actually uses the 1.8 speed ceiling");
  }
  if (with_phaseweight) {
    const double T = chained.getTotalDuration();
    double v_end = 0.0, n_end = 0.0, v_mid = 0.0, n_mid = 0.0;
    for (double tt = std::max(0.0, T - 6.0); tt < T - 1.0; tt += 0.2) {
      v_end += chained.getVel(tt).norm();
      n_end += 1.0;
    }
    for (double tt = T * 0.4; tt < T * 0.6; tt += 0.2) {
      v_mid += chained.getVel(tt).norm();
      n_mid += 1.0;
    }
    v_end /= std::max(1.0, n_end);
    v_mid /= std::max(1.0, n_mid);
    std::cout << "phaseweight: mid mean " << v_mid << " u/s, tail mean "
              << v_end << " u/s\n";
    expect(v_end < 1.9, "arrival profile slows the tail region (< 1.9)");
    expect(v_mid > 1.95, "cruise region keeps mission speed (> 1.95)");
  }
  if (with_phase && !with_phasefall && !with_departop && !with_initok &&
      !with_arredge2) {
    expect(pres.outcome == path_manager::PlanOutcome::SUCCESS,
           "phase handoffs pinned — SUCCESS, no degrade");
  }
  if (with_initok) {
    // The commanded start disagrees with the route heading, so the plan may
    // legitimately land on the connector rescue or the (gated) direct
    // fallback — the regression pins "proceeds", not the exact outcome.
    expect(pres.outcome != path_manager::PlanOutcome::FAILED,
           "lawful commanded start (γ = 7°): plan exists");
  }
  if (with_departop) {
    expect(pres.outcome != path_manager::PlanOutcome::FAILED,
           "opposite initial velocity: plan exists (SUCCESS or explicit "
           "DEGRADED direct)");
    // Worm detector on the head region: bounded total turn, no xy self-
    // intersection, bounded arc/chord (the 548 u worm fails all three).
    const double t_end = std::min(60.0, chained.getTotalDuration());
    std::vector<Eigen::Vector2d> xy;
    double turn_sum = 0.0, arc = 0.0;
    Eigen::Vector2d prev_dir(0, 0);
    for (double tt = 0.0; tt <= t_end; tt += 0.5) {
      const Eigen::Vector3d pp = chained.getPos(tt);
      if (!xy.empty()) {
        Eigen::Vector2d d = pp.head<2>() - Eigen::Vector2d(xy.back());
        arc += d.norm();
        if (d.norm() > 1e-6) {
          d.normalize();
          if (prev_dir.norm() > 0.5)
            turn_sum += std::abs(std::atan2(
                prev_dir.x() * d.y() - prev_dir.y() * d.x(),
                prev_dir.dot(d)));
          prev_dir = d;
        }
      }
      xy.emplace_back(pp.x(), pp.y());
    }
    bool self_cross = false;
    for (size_t i = 1; i + 2 < xy.size() && !self_cross; ++i)
      for (size_t j = i + 2; j + 1 < xy.size(); ++j) {
        const auto &a1 = xy[i - 1]; const auto &a2 = xy[i];
        const auto &b1 = xy[j]; const auto &b2 = xy[j + 1];
        const auto cross2 = [](const Eigen::Vector2d &u,
                               const Eigen::Vector2d &v) {
          return u.x() * v.y() - u.y() * v.x();
        };
        const double d1 = cross2(a2 - a1, b1 - a1);
        const double d2 = cross2(a2 - a1, b2 - a1);
        const double d3 = cross2(b2 - b1, a1 - b1);
        const double d4 = cross2(b2 - b1, a2 - b1);
        if (((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0))) {
          self_cross = true;
          break;
        }
      }
    const double chord =
        (xy.back() - xy.front()).norm() > 1e-6
            ? (xy.back() - xy.front()).norm() : 1e-6;
    std::cout << "departop head: turn " << turn_sum * 180.0 / M_PI
              << " deg, arc/chord " << arc / chord
              << (self_cross ? ", SELF-CROSS" : ", no cross") << "\n";
    expect(turn_sum < 4.2, "head total turn bounded (< ~240 deg)");
    expect(!self_cross, "head region has no self-intersection");
    expect(arc / chord < 3.5, "head arc/chord bounded (no worm loop)");
  }
  if (with_depedge) {
    expect(pres.outcome == path_manager::PlanOutcome::SUCCESS,
           "departure solve failure rescued by connector at the SAME "
           "handoff (phase intact)");
  }
  if (with_arredge) {
    expect(pres.outcome == path_manager::PlanOutcome::SUCCESS,
           "arrival solve failure rescued by moving the handoff earlier");
  }
  if (with_phasefall) {
    expect(pres.outcome == path_manager::PlanOutcome::DEGRADED &&
               pres.reason ==
                   path_manager::PlanReason::PHASE_BOUNDARY_FALLBACK,
           "impossible handoff arc -> DEGRADED(PHASE_BOUNDARY_FALLBACK)");
  }
  if (with_arredge2) {
    // [PHASE-N2] The shared handoff admits no arrival retry: the plan goes
    // DIRECT and says so. It must NOT come back SUCCESS (that would mean a
    // merged span wearing phase labels). The single-shot fallback owns the
    // stronger reason by the priority ladder — PHASE_BOUNDARY_FALLBACK
    // rides along in `detail`, which is where the policy has to be legible.
    expect(pres.outcome == path_manager::PlanOutcome::DEGRADED &&
               pres.reason == path_manager::PlanReason::SINGLE_PLAN_FALLBACK,
           "N=2 arrival failure -> DEGRADED(SINGLE_PLAN_FALLBACK), direct");
    expect(pres.detail.find("N=2") != std::string::npos,
           "reason names the N=2 shared-handoff policy, not a screening miss");
  }
  if (with_tailcap || (with_segdiff && with_tailacc))
    expect(chain.lastPhaseSpans().size() == static_cast<size_t>(segments),
           "the prescribed tail reaches the lowered arrival worker without fallback");
  if (with_tailfix) {
    const Eigen::Vector3d tv = chained.getJuncVel(chained.getPieceNum());
    const Eigen::Vector3d ta = chained.getJuncAcc(chained.getPieceNum());
    std::cout << "tailfix arrival: |dv|=" << (tv - mtail.vel).norm()
              << " |da|=" << (ta - mtail.acc).norm() << "\n";
    expect((tv - mtail.vel).norm() < 1e-8,
           "prescribed final velocity reached (1e-8)");
    expect((ta - mtail.acc).norm() < 1e-8,
           "prescribed final acceleration reached (1e-8)");
  }
  if (with_tailacc) {
    const Eigen::Vector3d tv = chained.getJuncVel(chained.getPieceNum());
    const Eigen::Vector3d ta = chained.getJuncAcc(chained.getPieceNum());
    expect((ta - mtail.acc).norm() < 1e-8,
           "acc-only prescription reached (1e-8)");
    expect(tv.norm() > 1.5, "velocity stays a free level entry near cruise");
  }
  if (with_auto) {
    // [AUTO-N] 13 baseline pieces / target 6 -> round to 2, which differs
    // from the argv/ctor default 3 — segments() proves resolveAutoSegments
    // actually sized the chain (a silent fall-through would leave 3).
    expect(chain.segments() == 2,
           "auto-N resolved 2 segments (13 pieces / target 6)");
  }
  if (with_autosmall) {
    // [AUTO-N] production target (35 since 2410bdb): the fixture is far below
    // so the mission must not split — the single-shot plan fills both slots.
    expect(std::abs(bt - ct) < 1e-9 &&
               baseline.getPieceNum() == chained.getPieceNum(),
           "auto-N below split threshold: single-shot plan flown");
  }
  if (with_failrestore) {
    // The sub-stall segment must have failed and the chain degraded to the
    // baseline (identical trajectory in the local slot).
    expect(std::abs(ct - bt) < 1e-9 &&
               chained.getPieceNum() == baseline.getPieceNum(),
           "unflyable segment fell back to the baseline");
  }
  if (with_twice || with_failrestore) {
    // A second plan in the SAME process must solve the same mission-wide
    // baseline even after a profiled segment failure.
    const double base1 = bt;
    const int base1_pieces = baseline.getPieceNum();
    const bool ok2 = chain.plan(mkHead(path_manager::StartStateSource::STATED_SPEED, start_pos, start_vel, start_acc, false), goal, {})
                         .hasTrajectory();
    expect(ok2, "second plan in the same process succeeds");
    const poly_traj::Trajectory &base2 = pm->referenceTrajectory().traj;
    expect(std::abs(base2.getTotalDuration() - base1) < 1e-9 &&
               base2.getPieceNum() == base1_pieces,
           "second baseline identical — mission-wide settings remain unchanged");
    check_profile_parameters();

  }
  if (with_profilefallback) {
    force("chain/seg2/params", std::vector<std::string>{});
    const auto next = chain.plan(mkHead(
        path_manager::StartStateSource::TRAJECTORY_DERIVED,
        start_pos, start_vel, start_acc, false), goal, mtail);
    expect(next.hasTrajectory(), "next unprofiled request succeeds after hard-limit fallback");
    if (next.hasTrajectory()) {
      const auto &flight = pm->executionTrajectory().traj;
      expect(flight.getVel(0.5 * flight.getTotalDuration()).norm() > 1.95,
             "next request returns to mission cruise speed without leaked cap");
    }
    check_profile_parameters();

  }

  rclcpp::shutdown();
  std::cout << (failures == 0 ? "PASS" : "FAIL") << ": " << failures
            << " failed check(s)\n";
  return failures == 0 ? 0 : 1;
}
