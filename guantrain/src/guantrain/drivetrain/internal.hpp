#pragma once

#include "guantrain/chassis/guanTrain.hpp"

namespace guantrain::detail {

inline void waitForNextTick(std::uint32_t& tick, std::uint32_t periodMs) {
    const std::uint32_t elapsed = pros::millis() - tick;
    if (elapsed > periodMs) tick += ((elapsed - 1) / periodMs) * periodMs;
    pros::Task::delay_until(&tick, periodMs);
}

inline motion::Pose estimatePose(const state::Estimate& estimate) {
    return {estimate.mean[state::X], estimate.mean[state::Y], estimate.mean[state::Heading]};
}

inline motion::Pose toSI(Pose pose) {
    return {math::inchesToMeters(pose.x), math::inchesToMeters(pose.y),
            math::wrapAngle(math::pi / 2 - math::degreesToRadians(pose.theta))};
}

inline Pose fromSI(motion::Pose pose) {
    return {math::metersToInches(pose.x), math::metersToInches(pose.y),
            math::radiansToDegrees(math::wrapAngle(math::pi / 2 - pose.theta))};
}

class Lock {
public:
    explicit Lock(pros::Mutex& mutex) : mutex_(mutex) { mutex_.take(TIMEOUT_MAX); }
    ~Lock() { mutex_.give(); }
    Lock(const Lock&) = delete;
    Lock& operator=(const Lock&) = delete;
private:
    pros::Mutex& mutex_;
};

} // namespace guantrain::detail
