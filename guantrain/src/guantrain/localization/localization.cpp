#include "../drivetrain/internal.hpp"
#include "pros/error.h"

#include <algorithm>
#include <cmath>

namespace guantrain {
using namespace detail;
namespace {
constexpr std::uint32_t wallBlendMs = 75;
}

bool GuanTrain::resetEstimateLocked(motion::Pose pose, const state::Covariance* covariance) {
    if (!odometryConfig_ || !motion::isFinite(pose)) return false;
    auto hardware = *odometryConfig_;
    const double rotation = hardware.imu->get_rotation();
    if (!std::isfinite(rotation) || rotation == PROS_ERR_F || hardware.imu->is_calibrating()) return false;
    hardware.imuHeadingOffset = pose.theta - math::degreesToRadians(rotation * hardware.imuSign * hardware.imuGain);
    state::ProsOdometry odometry(hardware);
    const auto now = pros::millis();
    const auto uncertainty = covariance ? *covariance : state::Ekf::diagonalCovariance({0.0004, 0.0004, 0.0012});
    if (!odometry.baseline(now) || !ekf_.reset({pose.x, pose.y, pose.theta}, uncertainty, now)) return false;
    odometry_ = std::move(odometry);
    controlOffset_ = {};
    correctionMs_ = now;
    for (auto& binding : distances_) {
        binding.lastReadMs = now;
        binding.packet.reset();
    }
    localizationInitialized_ = localizationReady_ = true;
    return true;
}

bool GuanTrain::estimateReadyLocked() const {
    return localizationReady_ && pros::millis() - ekf_.estimate().timestampMs <= config_.maxPoseAgeMs;
}

bool GuanTrain::localizationReady() {
    Lock lock(localizationMutex_);
    return estimateReadyLocked();
}

std::optional<state::Estimate> GuanTrain::estimateSI() {
    Lock lock(localizationMutex_);
    if (!estimateReadyLocked()) return std::nullopt;
    return ekf_.estimate();
}

std::optional<state::EstimateInchesDegrees> GuanTrain::estimate() {
    if (const auto snapshot = estimateSI()) return state::estimateFromSI(*snapshot);
    return std::nullopt;
}

std::optional<Pose> GuanTrain::getPose() {
    if (const auto snapshot = estimateSI()) return fromSI(estimatePose(*snapshot));
    return std::nullopt;
}

bool GuanTrain::setPose(Pose pose) {
    const auto si = toSI(pose);
    if (!odometryConfig_ || !motion::isFinite(si)) return false;
    Lock control(controlMutex_);
    if (!localizationTask_) {
        startPose_ = si;
        return true;
    }
    stopLocked();
    Lock localization(localizationMutex_);
    // Even after a sensor failure, a valid reset request can provide the
    // initial frame once the sensor-equipped worker has a baseline.
    if (!localizationInitialized_) startPose_ = si;
    return resetEstimateLocked(si);
}

bool GuanTrain::resetLocalPosition() {
    Lock control(controlMutex_);
    Lock localization(localizationMutex_);
    if (!estimateReadyLocked()) return false;
    stopLocked();
    return resetEstimateLocked({0, 0, ekf_.estimate().mean[state::Heading]});
}

std::vector<state::Innovation> GuanTrain::takeInnovations() {
    Lock lock(localizationMutex_);
    return ekf_.takeInnovations();
}

std::uint32_t GuanTrain::innovationDrops() {
    Lock lock(localizationMutex_);
    return ekf_.diagnosticDrops();
}

state::Vector GuanTrain::controlMean(const state::Estimate& estimate) const {
    const double ageMs = estimate.timestampMs - correctionMs_;
    const double remaining = std::max(0.0, 1.0 - ageMs / wallBlendMs);
    auto mean = estimate.mean;
    for (std::size_t i = 0; i < mean.size(); ++i) mean[i] += controlOffset_[i] * remaining;
    mean[state::Heading] = math::wrapAngle(mean[state::Heading]);
    return mean;
}

std::optional<state::Estimate> GuanTrain::controlEstimateSI() {
    Lock lock(localizationMutex_);
    if (!estimateReadyLocked()) return std::nullopt;
    auto estimate = ekf_.estimate();
    estimate.mean = controlMean(estimate);
    return estimate;
}

void GuanTrain::localizationLoop() {
    auto tick = pros::millis();
    while (!shutdown_.load()) {
        {
            Lock lock(localizationMutex_);
            if (!localizationInitialized_) {
                resetEstimateLocked(startPose_);
            } else {
                const auto now = pros::millis();
                const auto previous = ekf_.estimate().timestampMs;
                if (now != previous) {
                    localizationReady_ = odometry_->predict(ekf_, now);
                    if (localizationReady_) {
                        const auto predicted = ekf_.estimate();
                        fuseDistancesLocked(now);
                        const auto corrected = ekf_.estimate().mean;
                        if (predicted.mean != corrected) {
                            const auto before = controlMean(predicted);
                            for (std::size_t i = 0; i < before.size(); ++i) controlOffset_[i] = before[i] - corrected[i];
                            controlOffset_[state::Heading] = math::wrapAngle(controlOffset_[state::Heading]);
                            correctionMs_ = now;
                        } else if (now - correctionMs_ >= wallBlendMs) {
                            controlOffset_ = {};
                        }
                    }
                }
            }
        }
        waitForNextTick(tick, config_.localizationPeriodMs);
    }
}
} // namespace guantrain
