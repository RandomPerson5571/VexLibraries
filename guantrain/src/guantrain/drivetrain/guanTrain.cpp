#include "internal.hpp"
#include "guantrain/util/validation.hpp"
#include "pros/error.h"
#include "pros/misc.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace guantrain {
using detail::Lock;

namespace {
std::optional<state::ProsOdometryConfig> odometryHardware(
        pros::MotorGroup& left, pros::MotorGroup& right, const GuanTrainConfig& config) {
    if (!config.odometry) return std::nullopt;
    auto hardware = config.odometry->toSI();
    const auto drive = config.motors.toSI();
    hardware.leftMotors = &left;
    hardware.rightMotors = &right;
    hardware.driveDiameter = drive.wheelDiameterM;
    hardware.driveTrackWidth = drive.trackWidthM;
    hardware.wheelTurnsPerMotorTurn = drive.wheelTurnsPerMotorTurn;
    return hardware;
}

bool validCurve(DriveCurve curve) {
    return std::isfinite(curve.deadband) && curve.deadband >= 0 && curve.deadband < 127 &&
           positiveFinite(curve.exponent);
}

double joystick(int input, DriveCurve curve, bool bypass) {
    const double value = std::clamp(input, -127, 127);
    if (bypass) return value;
    const double magnitude = std::max(0.0, std::abs(value) - curve.deadband) / (127 - curve.deadband);
    return std::copysign(127 * std::pow(magnitude, curve.exponent), value);
}
} // namespace

GuanTrain::GuanTrain(pros::MotorGroup& left, pros::MotorGroup& right, GuanTrainConfig config)
    : motors_(left, right, config.motors), config_(config),
      odometryConfig_(odometryHardware(left, right, config)),
      ekf_(config.ekf.toSI()), distanceReset_(config.distanceReset.toSI()),
      distanceFusion_(config.distanceFusion.toSI()) {
    const auto& point = config_.pointMove;
    const double positive[] = {point.maxVelocityIps, point.maxAccelerationIps2,
        point.maxDistanceFeedbackVolts, point.maxHeadingVolts, point.staticFadeIps,
        point.positionToleranceIn, point.accelerationRampSeconds, point.settleSpeedIps,
        config_.turnGain, config_.turnToleranceDeg};
    if (!allPositiveFinite(positive) || config_.turnToleranceDeg >= 180 ||
        !validCurve(config_.throttleCurve) || !validCurve(config_.steerCurve) ||
        config_.localizationPeriodMs == 0 || config_.localizationPeriodMs > 100 ||
        config_.maxPoseAgeMs < config_.localizationPeriodMs || config_.maxPoseAgeMs > 1000 ||
        !state::validDistanceResetConfig(distanceReset_) || !state::validDistanceFusionConfig(distanceFusion_))
        throw std::invalid_argument("Invalid GuanTrain configuration");
    for (double gain : {point.distanceKp, point.settleDistanceKp, point.distanceKd,
                        point.headingKp, point.headingKd, config_.turnDamping})
        if (!std::isfinite(gain) || gain < 0)
            throw std::invalid_argument("Invalid GuanTrain feedback gain");
    if (odometryConfig_) odometry_.emplace(*odometryConfig_);
}

GuanTrain::~GuanTrain() {
    {
        Lock lock(controlMutex_);
        shutdown_.store(true);
        stopLocked();
    }
    if (motionTask_) motionTask_->join();
    if (localizationTask_) localizationTask_->join();
}

bool GuanTrain::calibrate(bool calibrateImu) {
    if (!odometryConfig_) return false;
    Lock control(controlMutex_);
    stopLocked();
    Lock localization(localizationMutex_);
    localizationInitialized_ = localizationReady_ = false;
    const bool imuReady = !calibrateImu || odometryConfig_->imu->reset(true) != PROS_ERR;
    const bool ready = imuReady && resetEstimateLocked(startPose_);
    if (!localizationTask_)
        localizationTask_ = std::make_unique<pros::Task>([this] { localizationLoop(); }, "GuanTrain pose");
    if (!motionTask_)
        motionTask_ = std::make_unique<pros::Task>([this] { motionLoop(); }, "GuanTrain motion");
    return ready;
}

void GuanTrain::driveJoystick(double left, double right) {
    Lock lock(controlMutex_);
    if (pros::competition::is_autonomous() && !localizationReady()) {
        stopLocked();
        return;
    }
    if (owner_ != Owner::Driver) stopLocked();
    owner_ = Owner::Driver;
    constexpr double voltsPerUnit = motion::MotorDrive::maxVoltage / 127;
    if (!motors_.writeVoltage(left * voltsPerUnit, right * voltsPerUnit)) owner_ = Owner::Idle;
}

void GuanTrain::tank(int left, int right, bool bypass) {
    driveJoystick(joystick(left, config_.throttleCurve, bypass),
                  joystick(right, config_.throttleCurve, bypass));
}

void GuanTrain::arcade(int throttle, int turn, bool bypass, double bias) {
    double linear = joystick(throttle, config_.throttleCurve, bypass);
    double angular = joystick(turn, config_.steerCurve, bypass);
    const double overflow = std::max(0.0, std::abs(linear) + std::abs(angular) - 127);
    bias = std::isfinite(bias) ? std::clamp(bias, 0.0, 1.0) : 0.5;
    linear -= std::copysign(overflow * bias, linear);
    angular -= std::copysign(overflow * (1 - bias), angular);
    driveJoystick(linear + angular, linear - angular);
}

void GuanTrain::curvature(int throttle, int turn, bool bypass) {
    const double linear = joystick(throttle, config_.throttleCurve, bypass);
    const double angular = joystick(turn, config_.steerCurve, bypass) *
                           (linear == 0 ? 1.0 : std::abs(linear) / 127);
    const double scale = std::max(1.0, (std::abs(linear) + std::abs(angular)) / 127);
    driveJoystick((linear + angular) / scale, (linear - angular) / scale);
}

void GuanTrain::stopDriver() {
    Lock lock(controlMutex_);
    if (owner_ == Owner::Driver) stopLocked();
}

bool GuanTrain::setBrakeMode(pros::motor_brake_mode_e_t mode) {
    Lock lock(controlMutex_);
    return motors_.setBrakeMode(mode);
}

bool GuanTrain::driveVelocity(double leftIps, double rightIps, double dtSeconds) {
    Lock lock(controlMutex_);
    if (pros::competition::is_autonomous() && !localizationReady()) {
        stopLocked();
        return false;
    }
    if (owner_ != Owner::WheelVelocity) stopLocked();
    const bool ok = motors_.writeVelocity({leftIps, rightIps}, dtSeconds);
    owner_ = ok && (leftIps != 0 || rightIps != 0) ? Owner::WheelVelocity : Owner::Idle;
    return ok;
}
} // namespace guantrain
