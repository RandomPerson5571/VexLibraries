#pragma once

// PROS sensor adapter that turns cumulative hardware readings into EKF motion intervals.

#include "guantrain/chassis/localization/ekf.hpp"
#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include <optional>

namespace guantrain::state {

// A null sensor disables an optional wheel. The primary forward wheel is
// required; signed scale handles sensor direction and any external gearing.
struct TrackingSensor {
   pros::Rotation* sensor = nullptr;
   double diameter = 0; // m
   double offset = 0; // forward wheel: body y; lateral wheel: body x, m
   double scale = 1; // signed wheel turns per sensor turn
   std::optional<SensorMount> mount{}; // full (x, y, axis yaw); overrides offset
};
// Requires an IMU and forward tracking wheel. A separated second forward
// wheel adds independent yaw; a lateral wheel adds sideward displacement.
// Motor groups are optional feedback and must be provided as a left/right pair.
struct ProsOdometryConfig {
   pros::Imu* imu = nullptr;
   TrackingSensor forward;
   TrackingSensor secondForward;
   TrackingSensor lateral;
   pros::MotorGroup* leftMotors = nullptr;
   pros::MotorGroup* rightMotors = nullptr;
   double driveDiameter = 0; // m; only needed for motor feedback
   double driveTrackWidth = 0; // m
   double wheelTurnsPerMotorTurn = 1;
   double imuSign = -1; // PROS clockwise -> mathematical CCW
   double imuHeadingOffset = 0; // rad; set using the field starting heading
   double imuGain = 1;
};

// Samples cumulative tracking positions and actual motor RPM without changing
// encoder units, resetting/taring hardware, or spawning background tasks.
class ProsOdometry {
public:
   // Referenced devices must outlive this adapter. Invalid hardware geometry
   // throws invalid_argument before sampling begins.
   explicit ProsOdometry(ProsOdometryConfig config);
   // Call after IMU calibration/encoder reset and Ekf::reset at the same time.
   bool baseline(std::uint32_t timestampMs);
   // A missed or rejected interval rebases the sensor clock and returns false.
   bool predict(Ekf& ekf, std::uint32_t timestampMs);
   // Latest feedback in m/s and rad/s; unavailable (NaN) when no usable motor
   // reading exists. These values are not command targets.
   double motorForwardVelocity() const { return motorForwardVelocity_; }
   double motorAngularVelocity() const { return motorAngularVelocity_; }


private:
   ProsOdometryConfig config_;
   OdometrySample projection_; // fixed geometry shared by every interval
   std::array<double, 3> wheelYawWeights_{};
   bool measuresWheelYaw_ = false;
   std::array<double, 3> previous_{};
   std::uint32_t timestampMs_ = 0;
   bool ready_ = false;
   double motorForwardVelocity_ = unavailable;
   double motorAngularVelocity_ = unavailable;
   void configureProjection();
   bool positions(std::array<double, 3>& values) const;
};

} // namespace guantrain::state
