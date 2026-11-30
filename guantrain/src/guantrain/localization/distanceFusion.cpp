// Distance update adapted from the user-supplied mclib pose_filter.cpp.
// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
#include "guantrain/chassis/localization/ekf.hpp"
#include "guantrain/util/math.hpp"
#include <algorithm>
#include <cmath>
#include <optional>

namespace guantrain::state {
namespace {
struct Hit { double range; std::size_t wall; double along; double incidence; double length; };
double cross(double ax, double ay, double bx, double by) { return ax * by - ay * bx; }

double rangeStd(const DistanceMeasurementConfig& limits, double range, int confidence) {
    const double confidenceScale = range <= 0.2 ? 1 : std::min(4.0, 63.0 / confidence);
    return std::max(limits.distanceStd, limits.distanceRelativeStd * range) * confidenceScale;
}

// Field coordinates use meters and counterclockwise radians.
// Select the nearest finite intersection BEFORE rejecting corners/grazing rays:
// a bad nearer wall must never let a farther wall masquerade as the return.
std::optional<Hit> expectedRange(const std::vector<Wall>& walls, SensorMount mount,
                                const Vector& pose, const DistanceMeasurementConfig& config) {
    const double c = std::cos(pose[Heading]), s = std::sin(pose[Heading]);
    const double ox = pose[X] + c * mount.x - s * mount.y;
    const double oy = pose[Y] + s * mount.x + c * mount.y;
    const double dx = std::cos(pose[Heading] + mount.yaw);
    const double dy = std::sin(pose[Heading] + mount.yaw);
    std::optional<Hit> nearest;
    for (std::size_t i = 0; i < walls.size(); ++i) {
        const auto& w = walls[i];
        const double sx = w.x2 - w.x1, sy = w.y2 - w.y1;
        const double length = std::hypot(sx, sy), denominator = cross(dx, dy, sx, sy);
        if (!std::isfinite(length) || length < 1e-6 || std::abs(denominator) < 1e-10) continue;
        const double range = cross(w.x1 - ox, w.y1 - oy, sx, sy) / denominator;
        const double along = cross(w.x1 - ox, w.y1 - oy, dx, dy) / denominator;
        if (!std::isfinite(range) || range <= 0 || !std::isfinite(along) || along < 0 || along > 1) continue;
        if (!nearest || range < nearest->range || (range == nearest->range && w.obstacle))
            nearest = Hit{range, i, along, std::abs(denominator) / length, length};
    }
    if (!nearest || walls[nearest->wall].obstacle ||
        nearest->incidence < config.minIncidenceCos ||
        nearest->along * nearest->length < config.wallEndpointMargin ||
        (1 - nearest->along) * nearest->length < config.wallEndpointMargin) return std::nullopt;
    return nearest;
}
} // namespace

std::optional<wall_reset::CoordinateEstimate> wallPositionFromRange(
        const std::vector<Wall>& walls, SensorMount mount, const Vector& pose,
        double range, const DistanceMeasurementConfig& limits) {
    if (!std::isfinite(range) || range <= 0) return std::nullopt;
    const auto hit = expectedRange(walls, mount, pose, limits);
    if (!hit) return std::nullopt;
    return distanceCoordinate(walls, hit->wall, pose[Heading], mount, range, true, limits.minIncidenceCos);
}

std::optional<Innovation> Ekf::comparePod(std::uint32_t stamp, const WallReading& r, const Estimate& at) {
    if (!r.port || r.port > 21) return std::nullopt;
    const auto hit = expectedRange(r.walls, r.mount, at.mean, r.config.measurement);
    const double direction = std::cos(r.mount.yaw);
    std::optional<PodWallComparison::Endpoint> endpoint;
    if (hit && hit->incidence >= 0.995 && std::abs(direction) >= 0.9999) {
        const double sigma = rangeStd(r.config.measurement, r.range, r.confidence);
        const double timing = at.measuredForwardMps * r.config.timingStdMs * .001;
        endpoint = PodWallComparison::Endpoint{stamp, r.walls[hit->wall], r.range,
            sigma * sigma / (direction * direction) + timing * timing};
    }
    return podWall_.observe(r.port, endpoint, direction, history_, config_);
}

// Pair each eligible endpoint once; replay only reapplies the wall update.
std::optional<Innovation> Ekf::PodWallComparison::observe(unsigned port, std::optional<Endpoint> endpoint,
        double direction, const std::deque<Frame>& intervals, const EkfConfig& noise) {
    auto& baseline = baselines_[port];
    if (!endpoint) {
        baseline.reset();
        return std::nullopt;
    }
    const auto& now = *endpoint;
    const auto& wall = now.wall;
    const auto stamp = now.stamp;
    const auto previous = baseline;
    if (previous && static_cast<std::int32_t>(stamp - previous->stamp) <= 0) return std::nullopt;
    baseline = now;
    if (!previous || previous->wall != wall ||
        static_cast<std::int32_t>(previous->stamp - intervals.front().prior.timestampMs) < 0) return std::nullopt;

    double travel = 0, variance = previous->variance + now.variance, rotation = 0;
    for (std::size_t i = 1; i < intervals.size(); ++i) {
        const auto start = intervals[i-1].prior.timestampMs;
        const auto& m = intervals[i].motion;
        const auto duration = static_cast<std::int32_t>(m.timestampMs - start);
        const int overlap = std::min(duration, static_cast<std::int32_t>(stamp - start)) -
            std::max<std::int32_t>(0, static_cast<std::int32_t>(previous->stamp - start));
        if (overlap <= 0) continue;
        const double dt = .001 * overlap;
        const double yaw = m.gyroRate * dt;
        const double forward = m.forwardDelta * overlap / duration + m.forwardOffsetY * yaw;
        rotation += std::abs(yaw);
        travel += forward;
        double density = m.forwardOffsetY * m.forwardOffsetY * noise.gyroNoise;
        for (std::size_t j = 0; j < m.podToBody.size(); ++j)
            density += std::pow(m.podToBody[j][0], 2) * (j == 2 ? noise.lateralNoise : noise.forwardNoise);
        variance += density * dt + std::pow(noise.forwardTravelStdRatio * forward, 2) +
            std::pow(noise.turnPositionStdPerRad * yaw, 2);
    }
    if (rotation > .005 || !(variance > 0)) return std::nullopt;
    Innovation diagnostic;
    diagnostic.timestampMs = stamp;
    diagnostic.source = 24 + port;
    diagnostic.residual = (previous->range - now.range) / direction - travel;
    diagnostic.variance = variance;
    diagnostic.nis = diagnostic.residual * diagnostic.residual / variance;
    diagnostic.accepted = true; // Valid comparison; never used to correct pose.
    baseline.reset();
    return diagnostic;
}

DistanceResult Ekf::validateDistanceSample(double range, int confidence, const DistanceMeasurementConfig& limits) {
    if (!std::isfinite(range) || range <= 0) return DistanceResult::invalidRange;
    if (range > 0.2 && (confidence < limits.minConfidence || confidence <= 0 || confidence > 63))
        return DistanceResult::confidence;
    return DistanceResult::accepted;
}

DistanceResult Ekf::modelWall(const Estimate& at, const WallReading& reading, WallMeasurement& model) {
    const auto& [walls, mount, range, confidence, config, port, offsetMs] = reading;
    const auto& limits = config.measurement;
    const auto validity = validateDistanceSample(range, confidence, limits);
    if (validity != DistanceResult::accepted) return validity;
    if (config.gateMotion && at.slipping) return DistanceResult::slip;
    if (config.gateMotion && std::hypot(at.measuredForwardMps, at.measuredLateralMps) > config.maxSpeed)
        return DistanceResult::speed;
    if (config.gateMotion && std::abs(at.measuredYawRadps) > config.maxAngularRate)
        return DistanceResult::turnRate;
    const auto expected = expectedRange(walls, mount, at.mean, limits);
    if (!expected) return DistanceResult::geometry;
    const double residual = range - expected->range;
    if (config.maxResidual > 0 && std::abs(residual) >= config.maxResidual) return DistanceResult::residual;

    // Central differences use the same raycast for all three pose derivatives.
    // Require the same wall on both sides: derivatives across corners are invalid.
    Vector h{};
    constexpr double steps[] = {0.00127, 0.00127, 0.00174532925199433}; // 0.05 in, 0.1 deg
    for (std::size_t i = X; i <= Heading; ++i) {
        auto plus = at.mean, minus = at.mean;
        plus[i] += steps[i]; minus[i] -= steps[i];
        const auto hp = expectedRange(walls, mount, plus, limits);
        const auto hm = expectedRange(walls, mount, minus, limits);
        if (!hp || !hm || hp->wall != expected->wall || hm->wall != expected->wall)
            return DistanceResult::wallChanged;
        h[i] = (hp->range - hm->range) / (2 * steps[i]);
    }
    const double sigma = rangeStd(limits, range, confidence);
    // One uncertain measurement time affects translation and rotation together.
    // dh/dt = H * field-frame twist, including sensor offset and incidence angle.
    const double c = std::cos(at.mean[Heading]), s = std::sin(at.mean[Heading]);
    const double vx = c * at.measuredForwardMps - s * at.measuredLateralMps;
    const double vy = s * at.measuredForwardMps + c * at.measuredLateralMps;
    const double rangeRate = h[X] * vx + h[Y] * vy + h[Heading] * at.measuredYawRadps;
    const double timingSigma = 0.001 * std::hypot(config.timingStdMs, offsetMs) * rangeRate;
    model = {walls[expected->wall], h, residual, sigma * sigma + timingSigma * timingSigma};
    return DistanceResult::accepted;
}

bool Ekf::stationaryForRecovery(const Estimate& at) {
    return !at.slipping && std::hypot(at.measuredForwardMps, at.measuredLateralMps) <= 0.05 &&
           std::abs(at.measuredYawRadps) <= guantrain::math::degreesToRadians(5);
}

DistanceResult Ekf::applyWall(Estimate& at, Recovery& recovery, const Reading& reading,
                              Innovation& diagnostic, Innovation& paired) {
    const auto& config = reading->config;
    const auto port = reading->port;
    const auto stamp = at.timestampMs + reading->offsetMs;
    const auto recent = [stamp](const RejectedReading& entry) {
        return stamp - entry.stamp <= 2 * entry.reading->config.periodMs + 10;
    };
    std::erase_if(recovery, [&](const RejectedReading& entry) { return !recent(entry); });
    const auto fromPort = [port](const RejectedReading& entry) { return entry.reading->port == port; };
    WallMeasurement model;
    auto result = modelWall(at, *reading, model);
    diagnostic.source = 2 + port;
    if (result == DistanceResult::accepted) {
        result = correctDistance(at, model.jacobian, model.residual, model.variance, config.nisLimit, diagnostic);
    }
    if (result != DistanceResult::nis || !config.recoveryRejects ||
        port == 0 || port > 21 || !stationaryForRecovery(at)) {
        std::erase_if(recovery, fromPort);
        return result;
    }

    const auto consistent = [](const RejectedReading& prior, const WallMeasurement& latest) {
        return prior.wall == latest.wall && std::signbit(prior.residual) == std::signbit(latest.residual) &&
            std::abs(prior.residual - latest.residual) <= guantrain::math::metersPerInch;
    };
    auto previous = std::find_if(recovery.begin(), recovery.end(), fromPort);
    if (previous != recovery.end() && stamp == previous->stamp) return result;
    unsigned count = 1;
    if (previous != recovery.end()) {
        if (previous->reading->walls == reading->walls && consistent(*previous, model))
            count = previous->count + 1;
        recovery.erase(previous);
    }
    recovery.push_back({reading, model.wall, model.residual, stamp, count});

    // Widen position uncertainty only. The IMU remains the heading observation.
    constexpr double recoveryStd = 2 * guantrain::math::metersPerInch;
    Estimate widened = at;
    widened.covariance[X][X] += recoveryStd * recoveryStd;
    widened.covariance[Y][Y] += recoveryStd * recoveryStd;
    if (count >= 2) {
        for (const auto& other : recovery) {
            if (fromPort(other) || other.count < 2 || other.reading->walls != reading->walls) continue;
            WallMeasurement partner;
            if (modelWall(at, *other.reading, partner) != DistanceResult::accepted ||
                !consistent(other, partner)) continue;
            const auto& a = model.jacobian;
            const auto& b = partner.jacobian;
            if (std::abs(a[X] * b[X] + a[Y] * b[Y]) > 0.15 * std::hypot(a[X], a[Y]) * std::hypot(b[X], b[Y]))
                continue;
            // Apply both readings together. Recheck geometry and the absolute cap
            // after the first correction, and commit only if both are usable.
            Estimate trial = widened;
            Innovation partnerDiagnostic, currentDiagnostic;
            const auto otherPort = other.reading->port;
            partnerDiagnostic.source = 2 + otherPort;
            currentDiagnostic.source = diagnostic.source;
            constexpr double corroboratedGate = std::numeric_limits<double>::infinity();
            WallMeasurement revised;
            if (correctDistance(trial, b, partner.residual, partner.variance, corroboratedGate,
                                partnerDiagnostic) != DistanceResult::accepted ||
                modelWall(trial, *reading, revised) != DistanceResult::accepted || revised.wall != model.wall ||
                correctDistance(trial, revised.jacobian, revised.residual, revised.variance, corroboratedGate,
                                currentDiagnostic) != DistanceResult::accepted) continue;
            at = trial;
            paired = partnerDiagnostic;
            diagnostic = currentDiagnostic;
            std::erase_if(recovery, [=](const RejectedReading& entry) {
                return fromPort(entry) || entry.reading->port == otherPort;
            });
            return DistanceResult::accepted;
        }
    }
    if (count < config.recoveryRejects) return result;

    // Give persistent, plausible readings another chance under the wider prior.
    result = correctDistance(widened, model.jacobian, model.residual, model.variance, config.nisLimit, diagnostic);
    if (result != DistanceResult::covariance) at = widened;
    std::erase_if(recovery, fromPort);
    return result;
}
} // namespace guantrain::state
