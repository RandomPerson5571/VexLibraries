#include "internal.hpp"
#include "guantrain/chassis/controllers/pointMove.hpp"
#include "pros/misc.hpp"

#include <algorithm>
#include <cmath>

namespace guantrain {
using namespace detail;
using motion::FollowResult;
using motion::FollowStatus;

FollowResult GuanTrain::runPointMove(double x, double y, int timeout, MoveToPointParams params, std::uint32_t token) {
    if (!ownsMotion(token) || pros::competition::is_disabled()) return {FollowStatus::Cancelled};
    const auto publish = config_.publishTelemetry;
    FollowResult result;
    const auto& tuning = config_.pointMove;
    const auto& motorConfig = motors_.configSI();
    const auto left = motion::WheelFeedforward::fromSI(motorConfig.leftFeedforward);
    const auto right = motion::WheelFeedforward::fromSI(motorConfig.rightFeedforward);
    const auto started = pros::millis();
    auto tick = started;
    auto lastTelemetry = started - 100;
    if (publish && std::isfinite(x) && std::isfinite(y)) {
        publish("point.target_x_in", x, started);
        publish("point.target_y_in", y, started);
    }
    auto snapshot = controlEstimateSI();
    if (!snapshot) return {FollowStatus::InvalidPose};
    auto pose = fromSI(estimatePose(*snapshot));
    const double startX = pose.x, startY = pose.y;
    const double length = std::hypot(x - startX, y - startY);
    const double cap = 12 * std::clamp(static_cast<double>(params.maxSpeed), 0.0, 127.0) / 127;
    const auto limits = driveLimits();
    double acceleration = std::min(tuning.maxAccelerationIps2, limits.max_wheel_acceleration_ips2);
    double velocity = std::min(tuning.maxVelocityIps,
        limits.max_wheel_speed_ips * std::clamp(static_cast<double>(params.maxSpeed), 0.0, 127.0) / 127);
    // Keep 20% of the available voltage for feedback, including while speeding up.
    const double feedforwardBudget = cap * 0.8;
    for (const auto gains : {left, right}) {
        acceleration = std::min(acceleration, std::max(0.0, (feedforwardBudget - gains.kS) / (2 * gains.kA)));
    }
    for (const auto gains : {left, right}) {
        velocity = std::min(velocity, motion::pointProfileVoltageSpeedLimit(
            gains, feedforwardBudget, acceleration, tuning.accelerationRampSeconds));
    }
    if (!std::isfinite(length) || velocity <= 0 || acceleration <= 0 ||
        !std::isfinite(velocity) || !std::isfinite(acceleration)) return {};
    if (length <= tuning.positionToleranceIn) return {FollowStatus::Completed};
    if (publish) publish("point.status", static_cast<int>(FollowStatus::Running), pros::millis());
    const double ux = (x - startX) / length, uy = (y - startY) / length;
    const motion::PointMovePlan plan{startX, startY, x, y, length, ux, uy, std::atan2(ux, uy), cap,
        params.forwards, params.minSpeed, params.earlyExitRange,
        {length, velocity, acceleration, tuning.accelerationRampSeconds},
        tuning, left, right};
    motion::PointMoveState state{math::degreesToRadians(pose.theta)};
    auto previousTime = started;
    auto status = FollowStatus::Cancelled;
    while (ownsMotion(token) && !pros::competition::is_disabled()) {
        const auto now = pros::millis();
        result.elapsed_s = (now - started) * 0.001;
        const auto elapsedMs = now - previousTime;
        if (elapsedMs == 0) { waitForNextTick(tick, 10); continue; }
        if (now - started >= static_cast<std::uint32_t>(timeout) || elapsedMs > 100) {
            status = FollowStatus::TimedOut;
            break;
        }
        snapshot = controlEstimateSI();
        if (!snapshot) {
            status = FollowStatus::InvalidPose;
            break;
        }
        pose = fromSI(estimatePose(*snapshot));
        const auto step = plan.step(state, {pose.x, pose.y, math::degreesToRadians(pose.theta)}, elapsedMs);
        result.position_error_in = std::abs(step.remaining);
        result.heading_error_deg = std::abs(step.headingError);
        if (step.complete) {
            status = FollowStatus::Completed;
            break;
        }
        const auto output = writeMotionVoltage(token, step.leftCommand, step.rightCommand, std::max(0.0, step.progress));
        if (output != FollowStatus::Running) {
            status = output;
            break;
        }
        if (publish && now - lastTelemetry >= 100) {
            lastTelemetry = now;
            publish("point.reference_position_in", step.reference.position, now);
            publish("point.reference_speed_ips", step.reference.velocity, now);
            publish("point.reference_acceleration_ips2", step.reference.acceleration, now);
            publish("point.progress_in", step.progress, now);
            publish("point.remaining_in", step.remaining, now);
            publish("point.heading_error_deg", step.headingError, now);
            publish("point.left_command_volts", step.leftCommand, now);
            publish("point.right_command_volts", step.rightCommand, now);
        }
        state = step.state;
        previousTime = now;
        waitForNextTick(tick, 10);
    }
    if (publish) publish("point.status", static_cast<int>(status), pros::millis());
    result.status = status;
    return result;
}

} // namespace guantrain
