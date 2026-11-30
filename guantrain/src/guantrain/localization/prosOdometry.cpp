#include "guantrain/chassis/localization/prosOdometry.hpp"
#include "guantrain/util/validation.hpp"
#include "guantrain/util/math.hpp"
#include "pros/error.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>
#include <stdexcept>

namespace guantrain::state {
namespace {
using guantrain::math::pi;
bool validWheel(const TrackingSensor& wheel) {
   return !wheel.sensor || (std::isfinite(wheel.diameter) && wheel.diameter > 0 &&
            (wheel.mount || std::isfinite(wheel.offset)) && std::isfinite(wheel.scale) && wheel.scale != 0);
}
double motorVelocity(pros::MotorGroup& motors, double speedPerRpm) {
   const auto readings = motors.get_actual_velocity_all();
   if (readings.empty()) return unavailable;
   double sum = 0;
   if (!guantrain::allFinite(readings)) return unavailable;
   for (double rpm : readings) sum += rpm;
   return sum / readings.size() * speedPerRpm;
}
} // namespace

ProsOdometry::ProsOdometry(ProsOdometryConfig config) : config_(config) {
   if (!config.imu || !config.forward.sensor || !validWheel(config.forward) ||
       !validWheel(config.secondForward) || !validWheel(config.lateral) ||
       !std::isfinite(config.imuSign) || std::abs(config.imuSign) != 1 ||
       !std::isfinite(config.imuGain) || config.imuGain <= 0 || !std::isfinite(config.imuHeadingOffset) ||
       (config.secondForward.sensor &&
        config.secondForward.sensor->get_port() == config.forward.sensor->get_port()) ||
       (config.lateral.sensor &&
        (config.lateral.sensor->get_port() == config.forward.sensor->get_port() ||
         (config.secondForward.sensor && config.lateral.sensor->get_port() == config.secondForward.sensor->get_port()))) ||
       ((config.leftMotors != nullptr) != (config.rightMotors != nullptr)) ||
       (config.leftMotors && (!std::isfinite(config.driveDiameter) || config.driveDiameter <= 0 ||
         !std::isfinite(config.driveTrackWidth) || config.driveTrackWidth <= 0 ||
         !std::isfinite(config.wheelTurnsPerMotorTurn) || config.wheelTurnsPerMotorTurn <= 0)))
      throw std::invalid_argument("Invalid PROS odometry hardware geometry");
   configureProjection();
}

void ProsOdometry::configureProjection() {
   // Each row measures cos(phi)*dx + sin(phi)*dy + arm*dtheta.
   std::array<double, 3> x{}, y{}, arm{};
   const TrackingSensor wheels[] = {config_.forward, config_.secondForward, config_.lateral};
   for (std::size_t i = 0; i < x.size(); ++i) {
      const auto& wheel = wheels[i];
      if (!wheel.sensor) continue;
      const auto mount = wheel.mount.value_or(i == 2 ? SensorMount{wheel.offset, 0, pi / 2}
                                                     : SensorMount{0, wheel.offset, 0});
      x[i] = std::cos(mount.yaw);
      y[i] = std::sin(mount.yaw);
      arm[i] = y[i] * mount.x - x[i] * mount.y;
      if (!std::isfinite(arm[i])) throw std::invalid_argument("Invalid tracking pod mount");
   }
   const bool parallelPair = config_.secondForward.sensor && std::abs(x[0] * y[1] - y[0] * x[1]) < 1e-10;
   if (parallelPair) {
      const double alignment = x[0] * x[1] + y[0] * y[1];
      if (std::abs(arm[0] - alignment * arm[1]) < 0.05)
         throw std::invalid_argument("Parallel forward pods need 5 cm of perpendicular separation");
   }
   // A single measured direction cannot resolve sideslip. Use dy=0 as the
   // missing observation, with the configured lateral uncertainty.
   if (!config_.lateral.sensor && (!config_.secondForward.sensor || parallelPair)) y[2] = 1;

   auto dot = [](const auto& a, const auto& b) {
      return std::inner_product(a.begin(), a.end(), b.begin(), 0.0);
   };
   // B = (U^T U)^-1 U^T maps pod travel to body travel with gyro yaw fixed.
   const double xx = dot(x, x), xy = dot(x, y), yy = dot(y, y);
   const double determinant = xx * yy - xy * xy;
   if (determinant < 1e-8) throw std::invalid_argument("Tracking pod axes cannot resolve body motion");
   double armX = 0, armY = 0;
   for (std::size_t i = 0; i < x.size(); ++i) {
      auto& b = projection_.podToBody[i];
      b = {(yy * x[i] - xy * y[i]) / determinant, (xx * y[i] - xy * x[i]) / determinant};
      armX += b[0] * arm[i];
      armY += b[1] * arm[i];
   }
   projection_.forwardOffsetY = -armX;
   projection_.lateralOffsetX = armY;
   projection_.lateralDelta = 0;

   // Project the lever arms orthogonally to translation to isolate wheel yaw.
   // A legacy parallel pair 5 cm apart has squared residual length .05^2 / 2.
   for (std::size_t i = 0; i < x.size(); ++i)
      wheelYawWeights_[i] = arm[i] - x[i] * armX - y[i] * armY;
   const double normSquared = dot(wheelYawWeights_, wheelYawWeights_);
   measuresWheelYaw_ = parallelPair || (config_.secondForward.sensor && config_.lateral.sensor &&
                                        normSquared >= 0.05 * 0.05 / 2);
   if (measuresWheelYaw_)
      for (auto& weight : wheelYawWeights_) weight /= normSquared;
}

bool ProsOdometry::positions(std::array<double, 3>& values) const {
   const TrackingSensor wheels[] = {config_.forward, config_.secondForward, config_.lateral};
   for (std::size_t i = 0; i < 3; ++i) {
      values[i] = 0;
      if (!wheels[i].sensor) continue;
      const std::int32_t position = wheels[i].sensor->get_position();
      if (position == PROS_ERR) return false;
      // Rotation sensors report centidegrees; motor encoder units are irrelevant.
      values[i] = position / 36000.0 * pi * wheels[i].diameter * wheels[i].scale;
   }
   return true;
}
bool ProsOdometry::baseline(std::uint32_t timestampMs) {
   ready_ = false;
   if (config_.imu->is_calibrating() || !positions(previous_)) return false;
   const double heading = config_.imu->get_rotation();
   if (!std::isfinite(heading) || heading == PROS_ERR_F) return false;
   timestampMs_ = timestampMs;
   ready_ = true;
   return true;
}

bool ProsOdometry::predict(Ekf& ekf, std::uint32_t timestampMs) {
   if (!ready_ || ekf.estimate().timestampMs != timestampMs_ || config_.imu->is_calibrating()) return false;
   std::array<double, 3> current;
   if (!positions(current)) return false;
   const double gyro = config_.imu->get_gyro_rate().z;
   const double heading = config_.imu->get_rotation();
   if (!std::isfinite(gyro) || gyro == PROS_ERR_F ||
       !std::isfinite(heading) || heading == PROS_ERR_F) return false;
   auto sample = projection_;
   sample.timestampMs = timestampMs;
   if (measuresWheelYaw_) sample.wheelYawDelta = 0;
   for (std::size_t i = 0; i < current.size(); ++i) {
      const double delta = current[i] - previous_[i];
      sample.forwardDelta += sample.podToBody[i][0] * delta;
      sample.lateralDelta += sample.podToBody[i][1] * delta;
      if (measuresWheelYaw_) sample.wheelYawDelta += wheelYawWeights_[i] * delta;
   }
   sample.gyroRate = guantrain::math::degreesToRadians(gyro * config_.imuSign * config_.imuGain);
   if (std::isfinite(heading) && heading != PROS_ERR_F)
      sample.imuHeading = guantrain::math::degreesToRadians(heading * config_.imuSign * config_.imuGain) + config_.imuHeadingOffset;
   motorForwardVelocity_ = motorAngularVelocity_ = unavailable;
   if (config_.leftMotors) {
      const double speedPerRpm = guantrain::math::wheelSpeedPerRpm(
          config_.driveDiameter, config_.wheelTurnsPerMotorTurn);
      const double left = motorVelocity(*config_.leftMotors, speedPerRpm);
      const double right = motorVelocity(*config_.rightMotors, speedPerRpm);
      motorForwardVelocity_ = (left + right) * 0.5;
      motorAngularVelocity_ = (right - left) / config_.driveTrackWidth;
      sample.motorForwardVelocity = motorForwardVelocity_;
      sample.motorAngularVelocity = motorAngularVelocity_;
   }
   const std::uint32_t gapMs = timestampMs - timestampMs_;
   if (!gapMs || gapMs > INT32_MAX) return false;
   const double dt = gapMs * 0.001;
   const bool predicted = dt <= ekf.config().maxStepSeconds && ekf.predict(sample);
   if (!predicted) {
      // Endpoint readings cannot identify the order of translation and rotation.
      // Keep position, align yaw to the IMU, and bound missed displacement uncertainty.
      auto estimate = ekf.estimate();
      estimate.mean[Heading] = sample.imuHeading;
      const double travel = ekf.config().maxSpeed * dt;
      estimate.covariance[X][X] += travel * travel;
      estimate.covariance[Y][Y] += travel * travel;
      estimate.covariance[X][Heading] = estimate.covariance[Heading][X] = 0;
      estimate.covariance[Y][Heading] = estimate.covariance[Heading][Y] = 0;
      estimate.covariance[Heading][Heading] = ekf.config().headingStd * ekf.config().headingStd;
      if (!ekf.reset(estimate.mean, estimate.covariance, timestampMs)) return false;
   }
   previous_ = current;
   timestampMs_ = timestampMs;
   return predicted;
}

} // namespace guantrain::state
