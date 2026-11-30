#pragma once

// Small competition-mode predicate shared by autonomous guards.

#include "pros/misc.hpp"

namespace guantrain {
// Competition mode only: each caller still applies its own readiness policy.
// Does not check drivetrain calibration, pose freshness or mechanism readiness.
inline bool autonomousEnabled() {
    return !pros::competition::is_disabled() && pros::competition::is_autonomous();
}
} // namespace guantrain
