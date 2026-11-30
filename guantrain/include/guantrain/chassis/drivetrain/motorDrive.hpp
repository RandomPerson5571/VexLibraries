#pragma once

// Converts differential-drive wheel velocities into validated native V5 motor commands.

#include "guantrain/chassis/motion.hpp"
#include "guantrain/chassis/controllers/feedforward.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include <vector>

namespace guantrain::motion {

// Dimensions and limits are SI. motorRpm must match the cartridge rating;
// wheelTurnsPerMotorTurn accounts for the external drivetrain gearing.
struct MotorDriveConfigSI {
    double wheelDiameterM = 0.06985;
    double trackWidthM = 0.3302;
    double motorRpm = 600;
    double wheelTurnsPerMotorTurn = 0.6; // blue cartridge -> 360 wheel RPM
    double maxWheelSpeedMps = 1.25; // measured safe speed; tune on hardware
    double maxWheelAccelerationMps2 = 3;
    bool useFeedforward = false;
    WheelFeedforwardSI leftFeedforward, rightFeedforward;
};

// Preferred robot-facing geometry and limits: inches, in/s, in/s².
struct MotorDriveConfig {
    double wheelDiameterIn = 2.75;
    double trackWidthIn = 13;
    double motorRpm = 600;
    double wheelTurnsPerMotorTurn = 0.6;
    double maxWheelSpeedIps = 1.25 / guantrain::math::metersPerInch;
    double maxWheelAccelerationIps2 = 3 / guantrain::math::metersPerInch;
    bool useFeedforward = false;
    WheelFeedforward leftFeedforward, rightFeedforward;
    MotorDriveConfigSI toSI() const {
        return {guantrain::math::inchesToMeters(wheelDiameterIn), guantrain::math::inchesToMeters(trackWidthIn),
                motorRpm, wheelTurnsPerMotorTurn, guantrain::math::inchesToMeters(maxWheelSpeedIps),
                guantrain::math::inchesToMeters(maxWheelAccelerationIps2),
                useFeedforward, leftFeedforward.toSI(), rightFeedforward.toSI()};
    }
    static MotorDriveConfig fromSI(const MotorDriveConfigSI& value) {
        return {guantrain::math::metersToInches(value.wheelDiameterM), guantrain::math::metersToInches(value.trackWidthM),
                value.motorRpm, value.wheelTurnsPerMotorTurn, guantrain::math::metersToInches(value.maxWheelSpeedMps),
                guantrain::math::metersToInches(value.maxWheelAccelerationMps2),
                value.useFeedforward, WheelFeedforward::fromSI(value.leftFeedforward),
                WheelFeedforward::fromSI(value.rightFeedforward)};
    }
};
struct WheelVelocityInches { double left = 0, right = 0; }; // in/s

// Native V5 motors. Wheel m/s is converted to cartridge motor RPM.
// With feedforward enabled, limited targets and their acceleration drive voltage
// through the side-specific model. Otherwise use the built-in motor velocity PID.
class MotorDrive {
public:
    static constexpr double maxVoltage = 12.0;
    static constexpr double trajectoryFeedforwardVoltage = 0.8 * maxVoltage;

    // Requires at least one distinct valid motor port per side. Invalid geometry,
    // duplicate ports or unsupported cartridge RPM throws invalid_argument.
    MotorDrive(pros::MotorGroup& left, pros::MotorGroup& right, MotorDriveConfigSI config);
    MotorDrive(pros::MotorGroup& left, pros::MotorGroup& right, MotorDriveConfig config)
        : MotorDrive(left, right, config.toSI()) {}
    bool writeVelocity(WheelVelocityInches targets, double dtSeconds) {
        return writeVelocitySI({guantrain::math::inchesToMeters(targets.left),
                                guantrain::math::inchesToMeters(targets.right)}, dtSeconds);
    }
    TrajectoryDriveLimits limits() const {
        const auto value = limitsSI();
        return {guantrain::math::metersToInches(value.track_width_m),
                guantrain::math::metersToInches(value.max_wheel_speed_mps),
                guantrain::math::metersToInches(value.max_wheel_acceleration_mps2)};
    }
    // Explicit numerical-core compatibility interface. Targets are m/s and dtSeconds is the elapsed control interval. Applies
    // speed/acceleration limits; false reports invalid input or hardware failure.
    // An all-zero target stops immediately instead of slewing down gradually.
    bool writeVelocitySI(WheelVelocity targets, double dtSeconds);
    // Trajectory acceleration is supplied by the reference, in m/s².
    bool writeTrajectorySI(WheelVelocity targets, WheelVelocity reference,
                           WheelAcceleration referenceAcceleration, double dtSeconds);
    // Explicit volts for profiled reference feedforward plus voltage feedback.
    // Does not re-differentiate feedback or apply the wheel-velocity slew limiter.
    bool writeVoltage(double leftVolts, double rightVolts);
    bool setBrakeMode(pros::motor_brake_mode_e_t mode);
    // Applies the configured brake mode and resets slewing.
    // Returns false if any motor rejects its command.
    bool stop();
    // Clears remembered targets only; this does not send a motor command.
    void reset();
    // Reports the configured acceleration cap and the tighter of configured and geared speed.
    DriveLimits limitsSI() const;
    WheelVelocity previousTargetsSI() const { return previous_; }
    const MotorDriveConfigSI& configSI() const { return config_; }
private:
    std::vector<pros::Motor> motors_;
    std::size_t leftCount_;
    MotorDriveConfigSI config_;
    WheelVelocity previous_{};
    double speedPerRpm_;
};

// Limits the largest wheel-speed change to acceleration * dtSeconds, scaling
// both changes together. Units are m/s, m/s^2 and seconds; caller validates them.
WheelVelocity slewWheelVelocity(WheelVelocity desired, WheelVelocity previous,
                               double acceleration, double dtSeconds);

} // namespace guantrain::motion
