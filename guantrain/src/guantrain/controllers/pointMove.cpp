#include "guantrain/chassis/controllers/pointMove.hpp"

namespace guantrain::motion {
namespace {
constexpr double pi = 3.14159265358979323846;
double wrap(double radians) { return std::remainder(radians, 2 * pi); }
}

PointMoveStep PointMovePlan::step(PointMoveState state, PointObservation pose, std::uint32_t elapsedMs) const {
    const double dt = elapsedMs / 1000.0;
    const double direction = forwards ? 1 : -1;
    const double progress = (pose.x - startX) * ux + (pose.y - startY) * uy;
    const double cross = ux * (pose.y - startY) - uy * (pose.x - startX);
    const double remaining = std::hypot(x - pose.x, y - pose.y);
    // Filter the projected velocity to damp braking without amplifying odometry jitter.
    const double rawVelocity = (progress - state.previousProgress) / dt;
    state.measuredVelocity += dt / (0.03 + dt) * (rawVelocity - state.measuredVelocity);
    const double headingRate = wrap(pose.theta - state.previousHeading) / dt * 180 / pi;
    // Correct cross-track drift while traveling; freeze the line heading
    // in the last inch so target-bearing noise cannot demand a spin at rest.
    const double correction = state.aligned && remaining > 1 ?
        std::clamp(std::atan2(cross, std::max(4.0, length - progress)), -pi / 6, pi / 6) : 0;
    const double headingError = wrap(bearing + (forwards ? 0 : pi) +
                                     correction - pose.theta) * 180 / pi;
    if (!state.aligned && std::abs(headingError) < 5) state.aligned = true;
    const bool atTarget = remaining <= tuning.positionToleranceIn;
    if (state.aligned) {
        state.profileTime = std::min(profile.duration(), state.profileTime + dt);
        // If odometry reaches the target early, stop advancing the reference and
        // damp the measured motion. Keep correcting if the robot slides past it.
        if (atTarget || (progress >= length && std::abs(cross) <= tuning.positionToleranceIn))
            state.profileTime = profile.duration();
    }
    const auto reference = state.aligned ? profile.sample(state.profileTime) : ProfileReference{};
    const bool profileFinished = state.aligned && state.profileTime >= profile.duration();
    const bool settled = profileFinished && atTarget &&
                         std::abs(state.measuredVelocity) <= tuning.settleSpeedIps;
    state.settledMs = settled ? state.settledMs + elapsedMs : 0;
    const bool earlyExit = minSpeed > 0 && (atTarget || remaining <= earlyExitRange || progress >= length);
    if ((settled && state.settledMs >= tuning.settleTimeMs) || earlyExit)
        return {state, reference, progress, remaining, headingError, 0, 0, true};

    const double distanceError = reference.position - progress;
    const double distanceKp = profileFinished ? tuning.settleDistanceKp : tuning.distanceKp;
    const double distanceFeedback = state.aligned ? std::clamp(direction *
        (distanceKp * distanceError +
         tuning.distanceKd * (reference.velocity - state.measuredVelocity)),
        -tuning.maxDistanceFeedbackVolts, tuning.maxDistanceFeedbackVolts) : 0;
    const double headingFeedback = std::clamp(tuning.headingKp * headingError -
        tuning.headingKd * headingRate, -tuning.maxHeadingVolts, tuning.maxHeadingVolts);
    // Near rest, a small endpoint error may need more voltage than PD alone
    // supplies. Fade the static compensation as the wheels start moving.
    const double endpointFriction =
        profileFinished && distanceKp > 0 && std::abs(distanceError) > tuning.positionToleranceIn
            ? std::copysign(std::max(0.0, 1.0 - std::abs(state.measuredVelocity) / tuning.staticFadeIps),
                            direction * distanceError)
            : 0;
    double leftVolts = pointFeedforward(left, direction * reference.velocity,
        direction * reference.acceleration, tuning.staticFadeIps) +
        left.kS * endpointFriction + distanceFeedback + headingFeedback;
    double rightVolts = pointFeedforward(right, direction * reference.velocity,
        direction * reference.acceleration, tuning.staticFadeIps) +
        right.kS * endpointFriction + distanceFeedback - headingFeedback;
    // Scale together to preserve steering when the requested voltage saturates.
    const double scale = std::max(1.0, std::max(std::abs(leftVolts), std::abs(rightVolts)) / cap);
    const double leftCommand = leftVolts / scale, rightCommand = rightVolts / scale;
    state.previousProgress = progress;
    state.previousHeading = pose.theta;
    return {state, reference, progress, remaining, headingError, leftCommand, rightCommand, false};
}
} // namespace guantrain::motion
