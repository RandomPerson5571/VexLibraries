#include "internal.hpp"

#include "guantrain/util/validation.hpp"
#include "pros/misc.hpp"

#include <algorithm>
#include <cmath>

namespace guantrain {
using namespace detail;
using motion::FollowResult;
using motion::FollowStatus;

namespace {
constexpr std::uint32_t periodMs = 10;

bool validSpeed(double value) { return positiveFinite(value) && value <= 127; }

bool validPointParams(MoveToPointParams params) {
    return validSpeed(params.maxSpeed) && std::isfinite(params.minSpeed) && params.minSpeed >= 0 &&
           params.minSpeed <= params.maxSpeed && std::isfinite(params.earlyExitRange) && params.earlyExitRange >= 0;
}

bool validHeading(double heading) { return std::isfinite(math::degreesToRadians(heading)); }

double toHeading(double theta) { return math::wrapAngle(math::pi / 2 - math::degreesToRadians(theta)); }

double targetBearing(const motion::Pose& pose, double x, double y, bool forwards) {
    const double dx = x - pose.x, dy = y - pose.y;
    if (std::hypot(dx, dy) < 1e-8) return pose.theta;
    return std::atan2(dy, dx) + (forwards ? 0 : math::pi);
}

double initialTurn(double error, TurnDirection direction) {
    if (direction == TurnDirection::Clockwise && error > 0) return error - 2 * math::pi;
    if (direction == TurnDirection::Counterclockwise && error < 0) return error + 2 * math::pi;
    return error;
}

} // namespace

FollowResult GuanTrain::runPoseControl(int timeout, std::uint32_t token, const PoseStep& step) {
    FollowResult result;
    const auto start = pros::millis();
    auto tick = start;
    auto previous = start;
    std::optional<motion::Pose> previousPose;
    double progressIn = 0;
    while (true) {
        const auto now = pros::millis();
        const auto elapsed = now - start;
        result.elapsed_s = elapsed / 1000.0;
        if (!ownsMotion(token) || pros::competition::is_disabled()) {
            result.status = FollowStatus::Cancelled;
            return result;
        }
        if (elapsed >= static_cast<std::uint32_t>(timeout)) {
            result.status = FollowStatus::TimedOut;
            return result;
        }
        const auto snapshot = controlEstimateSI();
        if (!snapshot) {
            result.status = FollowStatus::InvalidPose;
            return result;
        }
        const auto pose = estimatePose(*snapshot);
        if (previousPose)
            progressIn += math::metersToInches(std::hypot(pose.x - previousPose->x, pose.y - previousPose->y));
        const auto delta = previousPose ? now - previous : periodMs;
        previousPose = pose;
        previous = now;
        const auto wheels = step(*snapshot, elapsed, result);
        if (!wheels) {
            result.status = FollowStatus::Completed;
            return result;
        }
        {
            Lock lock(controlMutex_);
            if (token != generation_) {
                result.status = FollowStatus::Cancelled;
                return result;
            }
            active_->progressIn = progressIn;
            if (!motors_.writeVelocitySI(*wheels, std::clamp<std::uint32_t>(delta, 1, 100) * 0.001)) {
                result.status = FollowStatus::OutputFailed;
                return result;
            }
        }
        waitForNextTick(tick, periodMs);
    }
}

FollowResult GuanTrain::moveToPoint(double x, double y, int timeout, MoveToPointParams params, bool async) {
    if (!motion::isFinite(toSI({x, y, 0})) || timeout <= 0 || !validPointParams(params)) return {};
    return submit([=, this](std::uint32_t token) {
        if (config_.motors.useFeedforward) return runPointMove(x, y, timeout, params, token);
        return runPositionMove({x, y, 0}, std::nullopt, timeout, params, token);
    }, Owner::Motion, async);
}

FollowResult GuanTrain::moveToPose(double x, double y, double theta, int timeout, MoveToPoseParams params, bool async) {
    if (!motion::isFinite(toSI({x, y, theta})) || timeout <= 0 || !validSpeed(params.maxSpeed) ||
        !std::isfinite(params.lead) || params.lead < 0 || params.lead >= 1) return {};
    return submit([=, this](std::uint32_t token) {
        return runPositionMove({x, y, theta}, params.lead, timeout, {params.forwards, params.maxSpeed}, token);
    }, Owner::Motion, async);
}

FollowResult GuanTrain::runPositionMove(Pose target, std::optional<double> lead, int timeout,
                                        MoveToPointParams params, std::uint32_t token) {
    const auto goal = toSI(target);
    const auto limits = driveLimitsSI();
    const double maxWheels = limits.max_wheel_speed_mps * params.maxSpeed / 127;
    const double maxSpeed = std::min(maxWheels, math::inchesToMeters(config_.pointMove.maxVelocityIps));
    const double posTolerance = math::inchesToMeters(config_.pointMove.positionToleranceIn);
    const double headingTolerance = math::degreesToRadians(config_.turnToleranceDeg);
    std::optional<std::uint32_t> settledAt;
    return runPoseControl(timeout, token, [&](const state::Estimate& snapshot, std::uint32_t elapsed,
                                             FollowResult& result) -> std::optional<motion::WheelVelocity> {
        const auto pose = estimatePose(snapshot);
        const double range = std::hypot(goal.x - pose.x, goal.y - pose.y);
        result.position_error_in = math::metersToInches(range);
        const bool positionReached = range <= posTolerance;
        const double facing = goal.theta + (params.forwards ? 0 : math::pi);
        const double offset = positionReached || !lead ? 0 : range * *lead;
        const double desired = positionReached ? (lead ? goal.theta : pose.theta)
            : targetBearing(pose, goal.x - offset * std::cos(facing),
                            goal.y - offset * std::sin(facing), params.forwards);
        const double error = math::wrapAngle(desired - pose.theta);
        result.heading_error_deg = std::abs(math::radiansToDegrees(error));
        if (params.minSpeed > 0 && result.position_error_in <= params.earlyExitRange) return std::nullopt;
        const bool settled = positionReached && (!lead || std::abs(error) <= headingTolerance) &&
            std::abs(snapshot.measuredForwardMps) <= math::inchesToMeters(config_.pointMove.settleSpeedIps);
        if (settled) {
            if (!settledAt) settledAt = elapsed;
            if (elapsed - *settledAt >= config_.pointMove.settleTimeMs) return std::nullopt;
        } else {
            settledAt.reset();
        }
        const double speed = positionReached ? 0 :
            std::min(maxSpeed, 3 * range) * std::max(0.0, std::cos(error));
        const motion::Velocity command{params.forwards ? speed : -speed,
            config_.turnGain * error - config_.turnDamping * snapshot.measuredYawRadps};
        return motion::limitWheelVelocity(motion::toWheelVelocity(command, limits.track_width_m), maxWheels);
    });
}

FollowResult GuanTrain::submitTurn(std::function<double(const motion::Pose&)> target,
                                   std::optional<DriveSide> pivot, int timeout, TurnParams params, bool async) {
    if (timeout <= 0 || !validSpeed(params.maxSpeed)) return {};
    return submit([=, this](std::uint32_t token) {
        const auto limits = driveLimitsSI();
        const double maxWheels = limits.max_wheel_speed_mps * params.maxSpeed / 127;
        const double tolerance = math::degreesToRadians(config_.turnToleranceDeg);
        std::optional<double> previousError;
        double error = 0;
        std::optional<std::uint32_t> settledAt;
        return runPoseControl(timeout, token, [&](const state::Estimate& snapshot, std::uint32_t elapsed,
                                                 FollowResult& result) -> std::optional<motion::WheelVelocity> {
            const auto pose = estimatePose(snapshot);
            const double shortest = math::wrapAngle(target(pose) - pose.theta);
            if (!previousError) {
                error = std::abs(shortest) <= tolerance ? shortest : initialTurn(shortest, params.direction);
            } else {
                error += math::wrapAngle(shortest - *previousError);
            }
            previousError = shortest;
            result.heading_error_deg = std::abs(math::radiansToDegrees(error));
            if (std::abs(error) <= tolerance && std::abs(snapshot.measuredYawRadps) <= math::degreesToRadians(8)) {
                if (!settledAt) settledAt = elapsed;
                if (elapsed - *settledAt >= config_.turnSettleMs) return std::nullopt;
            } else {
                settledAt.reset();
            }
            const double yaw = config_.turnGain * error - config_.turnDamping * snapshot.measuredYawRadps;
            const double speed = yaw * limits.track_width_m;
            const auto wheels = !pivot ? motion::WheelVelocity{-speed / 2, speed / 2}
                : *pivot == DriveSide::Left ? motion::WheelVelocity{0, speed}
                : motion::WheelVelocity{-speed, 0};
            return motion::limitWheelVelocity(wheels, maxWheels);
        });
    }, Owner::Motion, async);
}

FollowResult GuanTrain::turnToHeading(double theta, int timeout, TurnParams params, bool async) {
    if (!validHeading(theta)) return {};
    return submitTurn([heading = toHeading(theta)](const motion::Pose&) { return heading; },
                      std::nullopt, timeout, params, async);
}

FollowResult GuanTrain::turnToPoint(double x, double y, int timeout, TurnToPointParams params, bool async) {
    const auto target = toSI({x, y, 0});
    if (!motion::isFinite(target)) return {};
    return submitTurn([=](const motion::Pose& pose) { return targetBearing(pose, target.x, target.y, params.forwards); },
                      std::nullopt, timeout, {params.maxSpeed, params.direction}, async);
}

FollowResult GuanTrain::swingToHeading(double theta, DriveSide side, int timeout, TurnParams params, bool async) {
    if (!validHeading(theta)) return {};
    return submitTurn([heading = toHeading(theta)](const motion::Pose&) { return heading; },
                      side, timeout, params, async);
}

FollowResult GuanTrain::swingToPoint(double x, double y, DriveSide side, int timeout, TurnToPointParams params, bool async) {
    const auto target = toSI({x, y, 0});
    if (!motion::isFinite(target)) return {};
    return submitTurn([=](const motion::Pose& pose) { return targetBearing(pose, target.x, target.y, params.forwards); },
                      side, timeout, {params.maxSpeed, params.direction}, async);
}

FollowResult GuanTrain::follow(std::vector<PathPoint> path, double lookahead, int timeout, bool forwards,
                              bool async, double maxSpeed) {
    if (path.size() < 2 || !positiveFinite(lookahead) || timeout <= 0 || !validSpeed(maxSpeed)) return {};
    std::vector<double> distance(path.size());
    for (std::size_t i = 0; i < path.size(); ++i) {
        if (!std::isfinite(path[i].x) || !std::isfinite(path[i].y)) return {};
        if (i == 0) continue;
        const double length = std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
        distance[i] = distance[i - 1] + length;
        if (!std::isfinite(distance[i]) || distance[i] <= distance[i - 1]) return {};
    }
    return submit([this, path = std::move(path), distance = std::move(distance), lookahead, timeout,
                   forwards, maxSpeed](std::uint32_t token) {
        const auto limits = driveLimitsSI();
        const double maxWheels = limits.max_wheel_speed_mps * maxSpeed / 127;
        double progress = 0;
        std::size_t segment = 0;
        return runPoseControl(timeout, token, [&](const state::Estimate& snapshot, std::uint32_t,
                                                 FollowResult& result) -> std::optional<motion::WheelVelocity> {
            const auto siPose = estimatePose(snapshot);
            const auto pose = fromSI(siPose);
            // Follow segments in order. Restrict projection to the active
            // segment so nearby loops in the path cannot skip waypoints.
            for (; segment + 1 < path.size(); ++segment) {
                const auto a = path[segment], b = path[segment + 1];
                const double length = distance[segment + 1] - distance[segment];
                const double along = (pose.x - a.x) * ((b.x - a.x) / length) +
                                     (pose.y - a.y) * ((b.y - a.y) / length);
                progress = std::max(progress, distance[segment] + std::clamp(along, 0.0, length));
                if (along < length) break;
            }
            const auto goal = path.back();
            result.position_error_in = std::hypot(goal.x - pose.x, goal.y - pose.y);
            if (distance.back() - progress <= config_.pointMove.positionToleranceIn &&
                result.position_error_in <= config_.pointMove.positionToleranceIn) return std::nullopt;
            const auto sample = std::min(progress + lookahead, distance.back());
            const auto upper = std::upper_bound(distance.begin(), distance.end(), sample);
            const std::size_t next = std::min(static_cast<std::size_t>(upper - distance.begin()), path.size() - 1);
            const double fraction = (sample - distance[next - 1]) / (distance[next] - distance[next - 1]);
            const double x = std::lerp(path[next - 1].x, path[next].x, fraction);
            const double y = std::lerp(path[next - 1].y, path[next].y, fraction);
            const double error = math::wrapAngle(
                targetBearing(siPose, math::inchesToMeters(x), math::inchesToMeters(y), forwards) - siPose.theta);
            const double remaining = std::max(distance.back() - progress, result.position_error_in);
            const double speed = std::min(maxWheels, math::inchesToMeters(3 * remaining)) *
                                 std::max(0.0, std::cos(error));
            const double chord = math::inchesToMeters(std::max(0.25, std::hypot(x - pose.x, y - pose.y)));
            const double yaw = std::abs(error) > math::pi / 3 ? config_.turnGain * error
                                                          : 2 * speed * std::sin(error) / chord;
            return motion::limitWheelVelocity(
                motion::toWheelVelocity({forwards ? speed : -speed, yaw}, limits.track_width_m), maxWheels);
        });
    }, Owner::Motion, async);
}

} // namespace guantrain
