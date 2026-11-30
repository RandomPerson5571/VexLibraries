#pragma once

// Configuration and validation for optional periodic wall-range EKF updates.

#include "guantrain/chassis/localization/distanceCorrection.hpp"
#include <cstdint>
#include <cmath>

namespace guantrain::state {
inline constexpr std::uint32_t distanceHistoryMs = 150;
// Stable on-wire reason codes for ekf.distance.<port>.reason.
enum class DistanceResult : std::uint8_t {
    accepted = 0, invalidRange = 1, confidence = 2, slip = 3, speed = 4,
    turnRate = 5, geometry = 6, residual = 7, wallChanged = 8, nis = 9,
    history = 10, invalidConfig = 11, covariance = 12, duplicatePacket = 13,
    packetChanged = 14, capacity = 15
};

struct DistanceFusionConfig {
    bool enabled = false;
    std::uint32_t periodMs = 50; // Each sensor; avoid treating repeated readings as independent.
    double maxSpeed = 0.25; // m/s; optional hard cap in addition to timing noise.
    double maxAngularRate = 0.5; // rad/s
    double nisLimit = 9; // Squared normalized residual: 3 sigma.
    DistanceMeasurementConfig measurement;
    double maxResidual = 0; // Zero uses NIS alone. Positive values set a hard measured-minus-expected limit, meters.
    std::uint32_t latencyMs = 0; // Estimated time from acquisition to first observation by localization.
    double timingStdMs = 0; // Standard deviation of the acquisition time estimate.
    bool gateMotion = true; // Otherwise use the timing variance and innovation gates in motion.
    unsigned recoveryRejects = 0; // Consecutive stationary NIS failures; 0 disables recovery.
};

// Accepts polling periods from 10 to 1000 ms, positive finite motion/outlier
// limits, and a valid range-measurement configuration; it does not enable fusion.
inline bool validDistanceFusionConfig(const DistanceFusionConfig& config) {
    return config.latencyMs <= distanceHistoryMs && std::isfinite(config.timingStdMs) &&
           config.timingStdMs >= 0 && config.periodMs >= 10 && config.periodMs <= 1000 &&
           std::isfinite(config.maxSpeed) && config.maxSpeed > 0 &&
           std::isfinite(config.maxAngularRate) && config.maxAngularRate > 0 &&
           std::isfinite(config.nisLimit) && config.nisLimit > 0 &&
           std::isfinite(config.maxResidual) && config.maxResidual >= 0 &&
           (config.recoveryRejects == 0 || (config.recoveryRejects >= 2 && config.maxResidual > 0)) &&
           validDistanceMeasurementConfig(config.measurement);
}
} // namespace guantrain::state
