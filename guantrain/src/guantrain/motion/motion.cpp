#include "guantrain/chassis/motion.hpp"
#include "guantrain/util/math.hpp"
#include "guantrain/util/validation.hpp"
#include <algorithm>
#include <cmath>

namespace guantrain::motion {
double wrapAngle(double radians) {
    return guantrain::math::wrapAngle(radians);
}

bool isFinite(const Pose& pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta);
}

bool isFinite(const Velocity& velocity) {
    return std::isfinite(velocity.v) && std::isfinite(velocity.omega);
}

bool isFinite(const WheelVelocity& velocity) {
    return std::isfinite(velocity.left) && std::isfinite(velocity.right);
}

double peakWheelSpeed(WheelVelocity velocity) {
    return std::max(std::abs(velocity.left), std::abs(velocity.right));
}

bool validLimits(const DriveLimits& limits) {
    return guantrain::positiveFinite(limits.track_width_m) &&
           guantrain::positiveFinite(limits.max_wheel_speed_mps);
}

WheelVelocity toWheelVelocity(Velocity velocity, double track_width_m) {
    const double differential = velocity.omega * track_width_m / 2.0;
    return {velocity.v - differential, velocity.v + differential};
}

WheelVelocity limitWheelVelocity(WheelVelocity velocity, double max_speed_mps) {
    if (!isFinite(velocity) || !guantrain::positiveFinite(max_speed_mps)) return {};
    const double largest = peakWheelSpeed(velocity);
    if (largest > max_speed_mps) {
        velocity.left *= max_speed_mps / largest;
        velocity.right *= max_speed_mps / largest;
    }
    return velocity;
}

} // namespace guantrain::motion
