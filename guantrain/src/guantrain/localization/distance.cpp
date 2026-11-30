#include "../drivetrain/internal.hpp"

#include "pros/error.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

// PROS exposes the latest range and confidence separately. The SDK stamp lets
// us identify a new packet without comparing its clock to PROS time.
extern "C" std::uint32_t vexDeviceGetTimestampByIndex(std::uint32_t index);

namespace guantrain {
using namespace detail;
namespace {
// Pure geometry: validate a finite wall hit, then propagate range and heading
// uncertainty into the corrected coordinate. No sensor reads or motor writes.
std::optional<state::Estimate>
calculateDistanceReset(const std::vector<state::Wall>& walls, state::wall_reset::Wall wall,
                       const state::Estimate& current, state::SensorMount mount, double distance,
                       int confidence, const state::DistanceResetConfig& config) {
    using namespace state;
    if (!rectangularWallMap(walls)) return std::nullopt;
    const auto [minX, maxX, minY, maxY] = wallBounds(walls);
    const bool xAxis = wall == wall_reset::Wall::east || wall == wall_reset::Wall::west;
    double wallPosition;
    switch (wall) {
    case wall_reset::Wall::east:
        wallPosition = maxX;
        break;
    case wall_reset::Wall::west:
        wallPosition = minX;
        break;
    case wall_reset::Wall::north:
        wallPosition = maxY;
        break;
    case wall_reset::Wall::south:
        wallPosition = minY;
        break;
    default:
        return std::nullopt;
    }
    for (std::size_t i = 0; i < walls.size(); ++i) {
        const auto& segment = walls[i];
        if (segment.obstacle) continue;
        if (std::abs((xAxis ? segment.x1 : segment.y1) - wallPosition) > 1e-9 ||
            std::abs((xAxis ? segment.x2 : segment.y2) - wallPosition) > 1e-9) {
            continue;
        }
        const auto coordinate = distanceCoordinate(walls, i, current.mean[Heading], mount, distance,
                                                   true, config.minIncidenceCos);
        if (!coordinate) {
            continue;
        }
        const double theta = current.mean[Heading], c = std::cos(theta), s = std::sin(theta);
        const double beamX = std::cos(theta + mount.yaw), beamY = std::sin(theta + mount.yaw);
        const double sensorOffsetX = c * mount.x - s * mount.y;
        const double sensorOffsetY = s * mount.x + c * mount.y;
        // The other coordinate must place the return on the finite wall segment.
        const double tangent = xAxis ? current.mean[Y] + sensorOffsetY + distance * beamY
                                     : current.mean[X] + sensorOffsetX + distance * beamX;
        const double segmentStart =
            xAxis ? std::min(segment.y1, segment.y2) : std::min(segment.x1, segment.x2);
        const double segmentEnd =
            xAxis ? std::max(segment.y1, segment.y2) : std::max(segment.x1, segment.x2);
        if (tangent < segmentStart + config.wallEndpointMargin ||
            tangent > segmentEnd - config.wallEndpointMargin) {
            continue;
        }
        const auto axis = xAxis ? X : Y;
        auto mean = current.mean;
        mean[axis] = coordinate->coordinate;
        // Propagate heading uncertainty through the inverse range geometry.
        const double derivative =
            xAxis ? sensorOffsetY + distance * beamY : -sensorOffsetX - distance * beamX;
        const double projection = xAxis ? beamX : beamY;
        const double confidenceScale = distance <= 0.2 ? 1 : std::min(4.0, 63.0 / confidence);
        const double sigma =
            (config.distanceStd + config.distanceRelativeStd * distance) * confidenceScale;
        auto covariance = current.covariance;
        for (std::size_t j = 0; j < stateSize; ++j) {
            if (j != axis) {
                covariance[axis][j] = covariance[j][axis] =
                    derivative * current.covariance[Heading][j];
            }
        }
        covariance[axis][axis] = derivative * derivative * current.covariance[Heading][Heading] +
                                 projection * projection * sigma * sigma;
        auto corrected = current;
        corrected.mean = mean;
        corrected.covariance = covariance;
        return corrected;
    }
    return std::nullopt;
}
} // namespace

bool GuanTrain::setWallsSI(const std::vector<state::Wall>& walls) {
    Lock lock(localizationMutex_);
    if (walls.size() > 64) {
        return false;
    }
    for (const auto& wall : walls) {
        if (!std::isfinite(wall.x1) || !std::isfinite(wall.y1) || !std::isfinite(wall.x2) ||
            !std::isfinite(wall.y2) || std::hypot(wall.x2 - wall.x1, wall.y2 - wall.y1) < 1e-6) {
            return false;
        }
    }
    walls_ = walls;
    return true;
}

bool GuanTrain::addDistanceSensorSI(pros::Distance& sensor, state::SensorMount mount) {
    Lock lock(localizationMutex_);
    const auto port = sensor.get_port();
    if (!odometryConfig_ || port < 1 || port > 21 ||
        !std::isfinite(mount.x) || !std::isfinite(mount.y) || !std::isfinite(mount.yaw)) {
        return false;
    }
    for (const auto& binding : distances_) {
        if (binding.sensor->get_port() == port) {
            return false;
        }
    }
    distances_.push_back({&sensor, mount, pros::millis(), std::nullopt});
    return true;
}

void GuanTrain::fuseDistancesLocked(std::uint32_t now) {
    if (!distanceFusion_.enabled || walls_.empty()) return;
    const auto& fusion = distanceFusion_;
    for (auto& binding : distances_) {
        const auto port = static_cast<unsigned>(binding.sensor->get_port());
        const auto sdkStamp = vexDeviceGetTimestampByIndex(port - 1);
        const auto pollMs = pros::millis();
        auto& packet = binding.packet;
        // Check on every localization tick so the slower fusion cadence does
        // not add a full polling period to the first-observed time.
        const bool continuous = packet && pollMs - binding.lastPacketCheckMs <= state::distanceHistoryMs;
        // After setup, a pose reset or a long gap, use the cached packet as a
        // baseline until the device updates.
        if (!packet || packet->sdkStamp != sdkStamp) {
            packet = DistancePacket{sdkStamp, pollMs, continuous};
        } else if (!continuous) {
            packet->pending = false;
        }
        binding.lastPacketCheckMs = pollMs;

        if (now - binding.lastReadMs < fusion.periodMs) continue;
        binding.lastReadMs = now;
        const auto packetAge = pollMs - packet->firstSeenMs;
        auto result = state::DistanceResult::duplicatePacket;
        if (packet->pending) {
            const auto measurementMs = packet->firstSeenMs - fusion.latencyMs;
            if (static_cast<std::int32_t>(measurementMs - now) > 0) {
                // Retry after odometry reaches the measurement time.
                binding.lastReadMs = now - fusion.periodMs;
                result = state::DistanceResult::history;
            } else {
                packet->pending = false;
                if (now - measurementMs > state::distanceHistoryMs) {
                    result = state::DistanceResult::history;
                } else {
                    const auto mm = binding.sensor->get();
                    const bool hasRange = mm != PROS_ERR && mm > 0 && mm != 9999;
                    const int confidence = hasRange && mm > 200 ? binding.sensor->get_confidence() : -1;
                    if (vexDeviceGetTimestampByIndex(port - 1) != sdkStamp) {
                        result = state::DistanceResult::packetChanged;
                    } else if (!hasRange && fusion.recoveryRejects == 0) {
                        result = state::DistanceResult::invalidRange;
                    } else {
                        result = ekf_.updateDistanceAt(measurementMs,
                            walls_, binding.mount, hasRange ? mm * 0.001 : state::unavailable, confidence, fusion, port);
                    }
                }
            }
        }
        if (config_.publishTelemetry) {
            auto publish = [&](const char* field, double value) {
                char topic[48];
                std::snprintf(topic, sizeof(topic), "ekf.distance.%u.%s", port, field);
                config_.publishTelemetry(topic, value, pollMs);
            };
            publish("valid", result == state::DistanceResult::accepted);
            publish("reason", static_cast<int>(result));
            publish("latency_ms", fusion.latencyMs);
            publish("packet_age_ms", packetAge);
        }
    }
}

bool GuanTrain::resetFromDistance(std::uint8_t port, state::wall_reset::Wall wall, bool clearRay) {
    using namespace state;
    if (!clearRay) {
        return false;
    }
    Lock control(controlMutex_);
    // Unlike continuous gated fusion, an explicit reset stops the robot and
    // replaces one coordinate after the caller confirms a clear wall return.
    Lock localization(localizationMutex_);
    if (!estimateReadyLocked() || walls_.empty()) {
        return false;
    }
    const DistanceBinding* binding = nullptr;
    for (const auto& candidate : distances_) {
        if (candidate.sensor->get_port() == port) {
            binding = &candidate;
        }
    }
    if (!binding) {
        return false;
    }
    const auto acquired = pros::millis();
    const auto mm = binding->sensor->get();
    const double distance = mm == PROS_ERR ? state::unavailable : mm * 0.001;
    const int confidence = mm > 200 && mm != PROS_ERR ? binding->sensor->get_confidence() : -1;
    if (!std::isfinite(distance) || distance < distanceReset_.minDistance ||
        distance > distanceReset_.maxDistance ||
        (distance > 0.2 && (confidence < distanceReset_.minConfidence || confidence > 63 || confidence <= 0))) {
        return false;
    }
    if (acquired != ekf_.estimate().timestampMs && !odometry_->predict(ekf_, acquired)) {
        localizationReady_ = false;
        return false;
    }
    // Bring odometry to the range acquisition time before replacing only the
    // wall-normal coordinate and its correlated uncertainty.
    const auto current = ekf_.estimate();
    const auto correction = calculateDistanceReset(walls_, wall, current, binding->mount, distance,
                                                   confidence, distanceReset_);
    if (!correction) {
        return false;
    }
    stopLocked();
    return resetEstimateLocked(estimatePose(*correction), &correction->covariance);
}

bool GuanTrain::setWalls(const std::vector<state::WallInches>& walls) {
    if (walls.size() > 64) return false;
    std::vector<state::Wall> si;
    si.reserve(walls.size());
    for (const auto& wall : walls) si.push_back(wall.toSI());
    return setWallsSI(si);
}

bool GuanTrain::addDistanceSensor(pros::Distance& sensor, state::SensorMountInchesDegrees mount) {
    return addDistanceSensorSI(sensor, mount.toSI());
}
} // namespace guantrain
