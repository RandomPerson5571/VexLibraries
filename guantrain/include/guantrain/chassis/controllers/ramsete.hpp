#pragma once

// RAMSETE feedback controller; timing and hardware output belong to GuanTrain.
#include "guantrain/util/math.hpp"
#include "guantrain/chassis/controllers/trajectoryController.hpp"
#include <cmath>

namespace guantrain::motion {
   // b > 0 (in inverse square metres), 0 < zeta < 1.
   // A stationary reference produces zero output even with pose error.
   // actual/desired use world meters and CCW radians from +x. Reference body
   // speed is m/s and yaw rate is rad/s; the returned command uses those SI units.
   // Inputs and tuning are validated by the caller; no motor limits are applied.
   inline motion::Velocity ramseteCommand(const motion::Pose &actual, const motion::Pose &desired,
                                  double v_ref, double omega_ref,
                                  double b = 2.0, double zeta = 0.7)
   {
      const double dx = desired.x - actual.x;
      const double dy = desired.y - actual.y;
      const double c = std::cos(actual.theta);
      const double s = std::sin(actual.theta);
      // Rotate world position error into robot forward/left axes so the same
      // gains work at any field heading.
      const double ex = c * dx + s * dy;
      const double ey = -s * dx + c * dy;
      const double etheta = motion::wrapAngle(desired.theta - actual.theta);
      const double k = 2.0 * zeta * std::sqrt(omega_ref * omega_ref + b * v_ref * v_ref);

      return {v_ref * std::cos(etheta) + k * ex,
              omega_ref + k * etheta + b * v_ref * guantrain::math::sinc(etheta) * ey};
   }

// Explicit SI compatibility configuration for the numerical core.
struct RamseteConfigSI { double b = 2.0; double zeta = 0.7; };
// Public b uses inverse square inches; zeta is dimensionless.
struct RamseteConfig {
    double b = 2.0 * guantrain::math::metersPerInch * guantrain::math::metersPerInch;
    double zeta = 0.7;
    RamseteConfigSI toSI() const {
        return {b / (guantrain::math::metersPerInch * guantrain::math::metersPerInch), zeta};
    }
    static RamseteConfig fromSI(RamseteConfigSI value) {
        return {value.b * guantrain::math::metersPerInch * guantrain::math::metersPerInch, value.zeta};
    }
};

class RamseteController final : public TrajectoryController {
public:
    explicit RamseteController(RamseteConfig config = {}) : config_(config.toSI()) {}
    VelocityInchesDegrees calculatePublic(PoseInchesDegrees measured, const TrajectorySample& reference) const {
        return velocityFromSI(calculate(poseToSI(measured), reference));
    }
    Controller kind() const override { return Controller::Ramsete; }
    bool valid() const override {
        return std::isfinite(config_.b) && config_.b > 0 &&
               std::isfinite(config_.zeta) && config_.zeta > 0 && config_.zeta < 1;
    }
    Velocity calculate(Pose measured, const TrajectorySample& reference) const override {
        const auto si = trajectorySampleToSI(reference);
        return ramseteCommand(measured, si.pose, si.velocity.v, si.velocity.omega,
                              config_.b, config_.zeta);
    }
private:
    RamseteConfigSI config_;
};
} // namespace guantrain::motion
