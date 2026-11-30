#pragma once

#include "guantrain/util/math.hpp"
#include <cmath>

namespace guantrain::motion {
// kS: V; kV: V/(m/s); kA: V/(m/s^2). No motor or timing state.
struct WheelFeedforwardSI {
    double kS = 0, kV = 0, kA = 0;
    bool valid() const {
        return std::isfinite(kS) && kS >= 0 && std::isfinite(kV) && kV > 0 &&
               std::isfinite(kA) && kA > 0;
    }
    double calculate(double velocity, double acceleration) const {
        const double direction = velocity != 0 ? velocity : acceleration;
        const double friction = direction > 0 ? kS : direction < 0 ? -kS : 0;
        return friction + kV * velocity + kA * acceleration;
    }
};

// Robot-facing gains: V, V/(in/s), V/(in/s^2), matching the Brain SysID display.
struct WheelFeedforward {
    double kS = 0, kV = 0, kA = 0;
    WheelFeedforwardSI toSI() const {
        return {kS, kV / guantrain::math::metersPerInch, kA / guantrain::math::metersPerInch};
    }
    static WheelFeedforward fromSI(WheelFeedforwardSI gains) {
        return {gains.kS, gains.kV * guantrain::math::metersPerInch,
                gains.kA * guantrain::math::metersPerInch};
    }
};
} // namespace guantrain::motion
