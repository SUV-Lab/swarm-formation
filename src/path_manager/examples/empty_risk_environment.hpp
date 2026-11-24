#pragma once

#include <mmp_mission_msgs/msg/risk_model_array.hpp>

// Explicit, source-free input for the example and its synthetic test worlds.
// Matches the source-free fixture in mmp_risk_model/tests/fixtures/empty.yaml.
inline mmp_mission_msgs::msg::RiskModelArray emptyExampleRiskEnvironment()
{
  mmp_mission_msgs::msg::RiskModelArray model;
  model.replace = true;
  model.unit_xy_m = 100.0;
  model.unit_z_m = 100.0;
  model.rcs_a = 0.3172;
  model.rcs_b = 0.1784;
  model.rcs_c = 1.003;
  model.sigma_ref_m2 = 1.0;
  model.fallback_v0_mps = 1.0;
  model.fallback_v1_mps = 5.0;
  model.height_width_m = model.radius_width_m = model.visibility_width_m = 5.0;
  model.center_rho_width = 0.001;
  model.plateau_rho_width = 0.01;
  model.clearance_m = 10.0;
  model.grounded = true;
  model.reference_length_configured = true;
  model.reference_length_m = 100.0;
  return model;
}
