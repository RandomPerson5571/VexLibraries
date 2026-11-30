#include "guantrain/chassis/drivetrain/motorDrive.hpp"
#include "guantrain/util/validation.hpp"
#include "guantrain/util/math.hpp"
#include "pros/error.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace guantrain::motion {
namespace {
std::vector<pros::Motor> makeMotors(pros::MotorGroup& left, pros::MotorGroup& right) {
    if (left.size() <= 0 || right.size() <= 0 || left.size() + right.size() > 21)
        throw std::invalid_argument("Invalid drivetrain motor count");
    std::vector<pros::Motor> motors;
    motors.reserve(left.size() + right.size());
    std::array<bool, 22> used{};
    for (auto* group : {&left, &right}) {
        for (int i = 0; i < group->size(); ++i) {
            const auto port = group->get_port(i);
            const int index = std::abs(port);
            if (index < 1 || index > 21 || used[index])
                throw std::invalid_argument("Invalid or duplicate drivetrain motor port");
            used[index] = true;
            motors.emplace_back(port);
        }
    }
    return motors;
}
}

MotorDrive::MotorDrive(pros::MotorGroup& left, pros::MotorGroup& right, MotorDriveConfigSI config)
    : motors_(makeMotors(left, right)), leftCount_(left.size()), config_(config),
      speedPerRpm_(guantrain::math::wheelSpeedPerRpm(config.wheelDiameterM, config.wheelTurnsPerMotorTurn)) {
    const double positive[] = {config.wheelDiameterM, config.trackWidthM, config.motorRpm,
        config.wheelTurnsPerMotorTurn, config.maxWheelSpeedMps, config.maxWheelAccelerationMps2};
    if (!guantrain::allPositiveFinite(positive))
        throw std::invalid_argument("Invalid motor geometry/limits");
    if (config.useFeedforward &&
        (!config.leftFeedforward.valid() || !config.rightFeedforward.valid()))
        throw std::invalid_argument("Invalid wheel feedforward gains");
    if (config.motorRpm != 100 && config.motorRpm != 200 && config.motorRpm != 600)
        throw std::invalid_argument("Motor RPM must match a V5 cartridge: 100, 200 or 600");
}

DriveLimits MotorDrive::limitsSI() const {
    return {config_.trackWidthM, std::min(config_.maxWheelSpeedMps,
        speedPerRpm_ * config_.motorRpm), config_.maxWheelAccelerationMps2};
}
bool MotorDrive::writeVoltage(double leftVolts, double rightVolts) {
    if (!std::isfinite(leftVolts) || !std::isfinite(rightVolts)) { stop(); return false; }
    for (std::size_t i = 0; i < motors_.size(); ++i) {
        const double rpm = motors_[i].get_actual_velocity();
        if (!std::isfinite(rpm) || rpm == PROS_ERR_F) { stop(); return false; }
    }
    for (std::size_t i = 0; i < motors_.size(); ++i) {
        const double volts = i < leftCount_ ? leftVolts : rightVolts;
        if (motors_[i].move_voltage(static_cast<int>(std::lround(
                std::clamp(volts, -maxVoltage, maxVoltage) * 1000))) == PROS_ERR) {
            stop(); return false;
        }
    }
    reset();
    return true;
}
void MotorDrive::reset() {
    previous_ = {};
}
bool MotorDrive::setBrakeMode(pros::motor_brake_mode_e_t mode) {
    bool ok = true;
    for (auto& motor : motors_) {
        if (motor.set_brake_mode(mode) == PROS_ERR) ok = false;
    }
    return ok;
}
bool MotorDrive::stop() {
    bool ok = true;
    for (auto& motor : motors_) {
        if (motor.brake() == PROS_ERR) ok = false;
    }
    reset();
    return ok;
}
WheelVelocity slewWheelVelocity(WheelVelocity desired, WheelVelocity previous,
                               double acceleration, double dtSeconds) {
    const double peak = peakWheelSpeed({desired.left - previous.left, desired.right - previous.right});
    const double fraction = peak > 0 ? std::min(1.0, acceleration * dtSeconds / peak) : 1;
    return {previous.left + fraction * (desired.left - previous.left),
            previous.right + fraction * (desired.right - previous.right)};
}
bool MotorDrive::writeVelocitySI(WheelVelocity targets, double dtSeconds) {
    if (!isFinite(targets) ||
        !std::isfinite(dtSeconds) || dtSeconds <= 0 || dtSeconds > 0.25) { stop(); return false; }
    if (targets.left == 0 && targets.right == 0) return stop();
    targets = slewWheelVelocity(limitWheelVelocity(targets, limitsSI().max_wheel_speed_mps),
                               previous_, config_.maxWheelAccelerationMps2, dtSeconds);
    std::array<int, 21> commands{};
    const int maxRpm = static_cast<int>(std::floor(limitsSI().max_wheel_speed_mps / speedPerRpm_));
    for (std::size_t i = 0; i < motors_.size(); ++i) {
        const double rpm = motors_[i].get_actual_velocity();
        if (!std::isfinite(rpm) || rpm == PROS_ERR_F) { stop(); return false; }
        const double target = i < leftCount_ ? targets.left : targets.right;
        if (config_.useFeedforward) {
            const double previous = i < leftCount_ ? previous_.left : previous_.right;
            const auto& gains = i < leftCount_ ? config_.leftFeedforward : config_.rightFeedforward;
            const double volts = gains.calculate(target, (target - previous) / dtSeconds);
            if (!std::isfinite(volts)) { stop(); return false; }
            commands[i] = static_cast<int>(std::lround(std::clamp(volts, -maxVoltage, maxVoltage) * 1000));
        } else {
            commands[i] = std::clamp(static_cast<int>(std::lround(target / speedPerRpm_)), -maxRpm, maxRpm);
        }
    }
    for (std::size_t i = 0; i < motors_.size(); ++i) {
        const auto result = config_.useFeedforward ? motors_[i].move_voltage(commands[i])
                                                 : motors_[i].move_velocity(commands[i]);
        if (result == PROS_ERR) { stop(); return false; }
    }
    previous_ = targets;
    return true;
}

bool MotorDrive::writeTrajectorySI(WheelVelocity targets, WheelVelocity reference,
                                   WheelAcceleration referenceAcceleration, double dtSeconds) {
    if (!config_.useFeedforward) return writeVelocitySI(targets, dtSeconds);
    if (!isFinite(targets) || !isFinite(reference) || !std::isfinite(referenceAcceleration.left) ||
        !std::isfinite(referenceAcceleration.right) ||
        !std::isfinite(dtSeconds) || dtSeconds <= 0 || dtSeconds > 0.25) { stop(); return false; }

    const auto feedforward = [](WheelFeedforwardSI gains, double speed, double acceleration) {
        constexpr double staticFadeMps = guantrain::math::metersPerInch; // 1 in/s
        const double friction = gains.kS * std::clamp(speed / staticFadeMps, -1.0, 1.0);
        return friction + gains.kV * speed + gains.kA * acceleration;
    };
    const auto& left = config_.leftFeedforward;
    const auto& right = config_.rightFeedforward;
    const double leftFeedforward = feedforward(left, reference.left, referenceAcceleration.left);
    const double rightFeedforward = feedforward(right, reference.right, referenceAcceleration.right);
    if (!std::isfinite(leftFeedforward) || !std::isfinite(rightFeedforward)) { stop(); return false; }
    // Keep the voltage reserve even when a control tick spans multiple samples.
    const double feedforwardScale = std::max(1.0, std::max(std::abs(leftFeedforward),
        std::abs(rightFeedforward)) / trajectoryFeedforwardVoltage);
    const double leftBase = leftFeedforward / feedforwardScale;
    const double rightBase = rightFeedforward / feedforwardScale;

    targets = limitWheelVelocity(targets, limitsSI().max_wheel_speed_mps);
    const double leftCorrection = left.kV * (targets.left - reference.left);
    const double rightCorrection = right.kV * (targets.right - reference.right);
    const auto availableScale = [](double base, double correction) {
        if (correction == 0) return 1.0;
        return (maxVoltage - std::copysign(1.0, correction) * base) / std::abs(correction);
    };
    // Scale the pair together so saturation preserves the steering correction.
    const double correctionScale = std::min({1.0, availableScale(leftBase, leftCorrection),
        availableScale(rightBase, rightCorrection)});
    return writeVoltage(leftBase + leftCorrection * correctionScale,
                        rightBase + rightCorrection * correctionScale);
}
} // namespace guantrain::motion
