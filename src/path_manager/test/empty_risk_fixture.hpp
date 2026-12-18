#pragma once

#include "../examples/empty_risk_environment.hpp"
#include <path_manager/path_manager.h>
#include <stdexcept>
#include <string>

inline void installEmptyRiskFixture(path_manager::PathManager &manager)
{
  std::string reason;
  if (!manager.setRiskModelsRuntime(emptyExampleRiskEnvironment(), &reason))
    throw std::runtime_error("Invalid empty test environment: " + reason);
}
