#pragma once

#include "guantrain/chassis/controllers/feedforward.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace guantrain::motion {
// Public units throughout: inches, degrees, seconds, volts. Independent of
// joystick commands. Tune feedback on the robot.
struct PointMoveConfig {
    double maxVelocityIps = 45;
    double maxAccelerationIps2 = 60;
    double distanceKp = 0.7; // V/in
    double distanceKd = 0.15; // V/(in/s)
    double headingKp = 0.10; // V/degree
    double headingKd = 0; // V/(degree/s), derivative on measurement
    double maxDistanceFeedbackVolts = 3;
    double maxHeadingVolts = 4;
    double staticFadeIps = 1;
    double positionToleranceIn = 0.1;
    double accelerationRampSeconds = 0.15;
    double settleSpeedIps = 0.5;
    std::uint32_t settleTimeMs = 50;
    double settleDistanceKp = 1.4; // V/in after the profile ends
};

struct ProfileReference { double position = 0, velocity = 0, acceleration = 0; };

inline double pointProfileVoltageSpeedLimit(WheelFeedforward gains, double voltage,
                                            double maxAcceleration, double rampSeconds) {
    // On the final acceleration ramp, t seconds before peak speed, acceleration
    // is jerk*t and velocity is peakVelocity - jerk*t*t/2. The dynamic voltage
    // peaks at t = kA/kV or at the start of that ramp. A shorter actual ramp
    // only reduces this peak, so the configured ramp gives a safe bound.
    const double t = std::min(rampSeconds, gains.kA / gains.kV);
    const double rampVolts = maxAcceleration * (t / rampSeconds) * (gains.kA - 0.5 * gains.kV * t);
    return (voltage - gains.kS - rampVolts) / gains.kV;
}

// Rest-to-rest S-curve with bounded speed, acceleration, and jerk.
class PointProfile {
public:
    PointProfile(double distance, double maxVelocity, double maxAcceleration,
                 double accelerationRampSeconds)
        : distance_(distance), jerk_(maxAcceleration / accelerationRampSeconds) {
        // Solve for the peak speed if there is no cruise. Short moves may
        // also run out of distance before reaching maximum acceleration.
        const double shortRamp = std::cbrt(distance / (2 * jerk_));
        const double peakWithoutCruise = shortRamp < accelerationRampSeconds
            ? jerk_ * shortRamp * shortRamp
            : 2 * distance / (accelerationRampSeconds +
                std::sqrt(accelerationRampSeconds * accelerationRampSeconds + 4 * distance / maxAcceleration));
        peakVelocity_ = std::min(maxVelocity, peakWithoutCruise);
        rampTime_ = std::min(accelerationRampSeconds, std::sqrt(peakVelocity_ / jerk_));
        peakAcceleration_ = jerk_ * rampTime_;
        constantAccelerationTime_ = std::max(0.0, peakVelocity_ / peakAcceleration_ - rampTime_);
        accelerateTime_ = 2 * rampTime_ + constantAccelerationTime_;
        cruiseTime_ = std::max(0.0, distance / peakVelocity_ - accelerateTime_);
    }

    double duration() const { return 2 * accelerateTime_ + cruiseTime_; }

    ProfileReference sample(double time) const {
        if (time <= 0) return {};
        if (time >= duration()) return {distance_, 0, 0};
        if (time < accelerateTime_) return accelerating(time);
        if (time < accelerateTime_ + cruiseTime_)
            return {peakVelocity_ * (time - 0.5 * accelerateTime_), peakVelocity_, 0};

        const auto mirrored = accelerating(duration() - time);
        return {distance_ - mirrored.position, mirrored.velocity, -mirrored.acceleration};
    }

private:
    ProfileReference rampFromRest(double time) const {
        const double acceleration = jerk_ * time;
        const double velocity = 0.5 * acceleration * time;
        return {velocity * time / 3, velocity, acceleration};
    }

    ProfileReference accelerating(double time) const {
        if (time < rampTime_) return rampFromRest(time);
        if (time >= rampTime_ + constantAccelerationTime_) {
            const auto mirrored = rampFromRest(accelerateTime_ - time);
            return {peakVelocity_ * (time - 0.5 * accelerateTime_) + mirrored.position,
                    peakVelocity_ - mirrored.velocity, mirrored.acceleration};
        }

        const auto start = rampFromRest(rampTime_);
        const double elapsed = time - rampTime_;
        return {start.position + elapsed * (start.velocity + 0.5 * peakAcceleration_ * elapsed),
                start.velocity + peakAcceleration_ * elapsed, peakAcceleration_};
    }

    double distance_, jerk_, peakVelocity_, rampTime_, peakAcceleration_;
    double constantAccelerationTime_, accelerateTime_, cruiseTime_;
};

inline double pointFeedforward(WheelFeedforward gains, double velocity,
                               double acceleration, double fadeIps) {
    // Friction follows reference velocity only and smoothly vanishes at rest.
    return gains.kS * std::clamp(velocity / fadeIps, -1.0, 1.0) +
           gains.kV * velocity + gains.kA * acceleration;
}
} // namespace guantrain::motion
