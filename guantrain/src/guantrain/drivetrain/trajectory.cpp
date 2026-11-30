#include "internal.hpp"
#include "guantrain/chassis/trajectory/trajectoryProvider.hpp"

#include "guantrain/chassis/controllers/ltvLqr.hpp"
#include "guantrain/chassis/controllers/trajectoryController.hpp"
#include "guantrain/util/competition.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace guantrain {
using namespace detail;

namespace {
bool validOptions(const TrajectoryFollowOptions& options) {
    return std::isfinite(options.periodSeconds) && options.periodSeconds >= 0.001 &&
           options.periodSeconds <= 0.1 && std::isfinite(options.timeoutSeconds) && options.timeoutSeconds > 0 &&
           options.timeoutSeconds <=
               static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max()) / 1000.0 &&
           std::isfinite(options.positionToleranceIn) && options.positionToleranceIn >= 0 &&
           std::isfinite(options.headingToleranceDeg) && options.headingToleranceDeg >= 0 &&
           std::isfinite(options.endpointCorrectionSeconds) && options.endpointCorrectionSeconds >= 0;
}

bool trajectoryEnabled(const TrajectoryFollowOptions& options) {
    if (options.runInDriverControl)
        return !pros::competition::is_disabled() && !pros::competition::is_autonomous();
    return guantrain::autonomousEnabled();
}

motion::Velocity correctEndpoint(const motion::Pose& pose, const motion::Pose& goal, const motion::DriveLimits& limits,
                                  bool positionReached, bool reverse) {
    constexpr double maxSpeed = guantrain::math::inchesToMeters(6);
    constexpr double maxYawRate = guantrain::math::degreesToRadians(60);
    const double dx = goal.x - pose.x, dy = goal.y - pose.y;
    const double bearing = std::atan2(dy, dx) + (reverse ? guantrain::math::pi : 0);
    const double headingError = motion::wrapAngle((positionReached ? goal.theta : bearing) - pose.theta);
    double yawRate = std::clamp(2.5 * headingError, -maxYawRate, maxYawRate);
    if (positionReached && yawRate != 0) {
        // At the final heading, request enough wheel speed to engage static feedforward.
        const double minYawRate = std::min(maxYawRate, 2 * guantrain::math::metersPerInch / limits.track_width_m);
        yawRate = std::copysign(std::max(minYawRate, std::abs(yawRate)), yawRate);
    }
    const double speed = positionReached ? 0 : std::min(maxSpeed, 2.5 * std::hypot(dx, dy)) *
                                               std::max(0.0, std::cos(headingError));
    return {reverse ? -speed : speed, yawRate};
}

double voltageLimitedScale(const motion::WheelFeedforwardSI& gains, double peakSpeed, double acceleration) {
    const double budget = motion::MotorDrive::trajectoryFeedforwardVoltage - gains.kS;
    const double speedVolts = gains.kV * peakSpeed;
    const double accelerationVolts = gains.kA * std::abs(acceleration);
    if (speedVolts + accelerationVolts == 0) return 1;
    if (budget <= 0) return 0;
    if (speedVolts + accelerationVolts <= budget) return 1;
    // Slowing the path by s scales speed by s and acceleration by s².
    return 2 * budget / (speedVolts + std::sqrt(speedVolts * speedVolts + 4 * accelerationVolts * budget));
}

// The caller has already validated the trajectory and its wheel-speed scale.
double limitReferenceScale(const motion::Trajectory& trajectory, double scale,
                           const motion::DriveLimits& limits, const motion::MotorDriveConfigSI& motors) {
    auto previous = motion::toWheelVelocity(motion::trajectorySampleToSI(trajectory.samples.front()).velocity,
                                            limits.track_width_m);
    for (std::size_t i = 1; i < trajectory.samples.size(); ++i) {
        const auto& current = trajectory.samples[i];
        const auto wheels = motion::toWheelVelocity(motion::trajectorySampleToSI(current).velocity,
                                                    limits.track_width_m);
        const double dt = current.time_s - trajectory.samples[i - 1].time_s;
        const double leftAcceleration = (wheels.left - previous.left) / dt;
        const double rightAcceleration = (wheels.right - previous.right) / dt;
        const double peakAcceleration = std::max(std::abs(leftAcceleration), std::abs(rightAcceleration));
        if (peakAcceleration > 0) {
            scale = std::min(scale, std::sqrt(limits.max_wheel_acceleration_mps2 / peakAcceleration));
        }
        if (motors.useFeedforward) {
            scale = std::min({scale,
                voltageLimitedScale(motors.leftFeedforward, std::max(std::abs(previous.left), std::abs(wheels.left)),
                                    leftAcceleration),
                voltageLimitedScale(motors.rightFeedforward, std::max(std::abs(previous.right), std::abs(wheels.right)),
                                    rightAcceleration)});
        }
        previous = wheels;
    }
    return scale;
}
} // namespace

motion::FollowResult GuanTrain::followRamsete(double x, double y, double theta,
    motion::RamseteConfig config, TrajectoryFollowOptions options, bool async,
    std::vector<Pose> waypoints) {
    waypoints.emplace_back(x, y, theta);
    auto controller = std::make_shared<motion::RamseteController>(config);
    return executeTrajectory(waypoints, std::move(controller), std::move(options), async);
}

motion::FollowResult GuanTrain::followRamsete(const motion::Trajectory& trajectory,
    motion::RamseteConfig config, TrajectoryFollowOptions options, bool async) {
    return ramsete(trajectory, config, std::move(options), async);
}

motion::FollowResult GuanTrain::followLtvLqr(double x, double y, double theta,
    motion::LtvConfig config, TrajectoryFollowOptions options, bool async,
    std::vector<Pose> waypoints) {
    waypoints.emplace_back(x, y, theta);
    auto controller = std::make_shared<motion::LtvController>(options.periodSeconds, config, driveLimits().max_wheel_speed_ips);
    return executeTrajectory(waypoints, std::move(controller), std::move(options), async);
}

motion::FollowResult GuanTrain::followLtvLqr(const motion::Trajectory& trajectory,
    motion::LtvConfig config, TrajectoryFollowOptions options, bool async) {
    return ltv(trajectory, config, std::move(options), async);
}

motion::FollowResult GuanTrain::ramsete(const motion::Trajectory& trajectory,
    motion::RamseteConfig config, TrajectoryFollowOptions options, bool async) {
    return executeTrajectory(trajectory, std::make_shared<motion::RamseteController>(config),
                             std::move(options), async);
}

motion::FollowResult GuanTrain::ltv(const motion::Trajectory& trajectory,
    motion::LtvConfig config, TrajectoryFollowOptions options, bool async) {
    return executeTrajectory(trajectory,
        std::make_shared<motion::LtvController>(options.periodSeconds, config,
                                              motors_.limits().max_wheel_speed_ips),
        std::move(options), async);
}

template <class Path>
motion::FollowResult GuanTrain::executeTrajectory(const Path& trajectory,
    std::shared_ptr<motion::TrajectoryController> controller,
    TrajectoryFollowOptions options, bool async) {
    const auto owner = controller->kind() == motion::Controller::Ramsete ? Owner::Ramsete : Owner::LtvLqr;
    return submit([this, trajectory, controller, options = std::move(options)](std::uint32_t token) {
        return runTrajectory(trajectory, controller, options, token);
    }, owner, async);
}

motion::FollowResult GuanTrain::runTrajectory(const std::vector<Pose>& targets,
    std::shared_ptr<motion::TrajectoryController> controller,
    TrajectoryFollowOptions options, std::uint32_t token) {
    const auto snapshot = controlEstimateSI();
    if (!snapshot) return {motion::FollowStatus::InvalidPose};
    if (!validOptions(options) || !controller->valid()) return {};
    if (!ownsMotion(token)) return {motion::FollowStatus::Cancelled};
    const auto start = estimatePose(*snapshot);
    std::vector<motion::TrajectoryWaypoint> points;
    points.reserve(targets.size() + 1);
    points.push_back({math::metersToInches(start.x), math::metersToInches(start.y),
                      math::radiansToDegrees(start.theta)});
    for (const auto& pose : targets)
        points.push_back({pose.x, pose.y, 90.0 - pose.theta});

    motion::SquigglesOptions spline;
    const auto limits = driveLimits();
    spline.constraints.trackWidth = limits.track_width_in;
    spline.constraints.maxVelocity = spline.constraints.maxWheelVelocity = limits.max_wheel_speed_ips;
    spline.constraints.maxAcceleration = spline.constraints.maxDeceleration =
        limits.max_wheel_acceleration_ips2;

    auto path = motion::SquigglesTrajectoryProvider(std::move(points), spline).generate();
    return runTrajectory(path, std::move(controller), std::move(options), token);
}

motion::FollowResult GuanTrain::runTrajectory(const motion::Trajectory& trajectory,
    std::shared_ptr<motion::TrajectoryController> controller,
    TrajectoryFollowOptions options, std::uint32_t token) {
    motion::FollowResult result;
    {
        Lock lock(controlMutex_);
        if (generation_ != token) {
            result.status = motion::FollowStatus::Cancelled;
            return result;
        }
        if (config_.publishTelemetry)
            config_.publishTelemetry("trajectory.status", static_cast<int>(motion::FollowStatus::Running),
                                     pros::millis());
    }
    const auto selectedController = controller->kind();
    const auto limits = driveLimitsSI();
    double scale = trajectory.speedScale(options.speedScale, limits);
    if (!validOptions(options) || scale == 0 || !controller->valid()) return result;
    scale = limitReferenceScale(trajectory, scale, limits, motors_.configSI());
    if (!std::isfinite(scale) || scale <= 0) return result;
    const auto start = pros::millis();
    auto previousMs = start;
    auto tick = start;
    const auto periodMs = static_cast<std::uint32_t>(std::lround(options.periodSeconds * 1000));
    auto lastTelemetry = start - 100;
    auto initialVelocity = motion::trajectorySampleToSI(trajectory.samples.front()).velocity;
    initialVelocity.v *= scale;
    initialVelocity.omega *= scale;
    auto previousReference = motion::toWheelVelocity(initialVelocity, limits.track_width_m);
    motion::WheelAcceleration referenceAcceleration{};
    const auto endpoint = motion::trajectorySampleToSI(trajectory.samples.back());
    std::optional<motion::Pose> previousPose;
    double progressIn = 0;
    bool correctingEndpoint = false;
    bool reverseEndpointApproach = false;
    while (true) {
        const auto now = pros::millis();
        result.elapsed_s = (now - start) / 1000.0;
        if ((options.cancel && options.cancel()) || !trajectoryEnabled(options)) {
            result.status = motion::FollowStatus::Cancelled;
            break;
        }
        const auto currentEstimate = controlEstimateSI();
        if (!currentEstimate) {
            result.status = motion::FollowStatus::InvalidPose;
            break;
        }
        const auto pose = estimatePose(*currentEstimate);
        if (previousPose)
            progressIn += math::metersToInches(std::hypot(pose.x - previousPose->x, pose.y - previousPose->y));
        previousPose = pose;
        result.position_error_in = std::hypot(pose.x - endpoint.pose.x, pose.y - endpoint.pose.y) / 0.0254;
        result.heading_error_deg = std::abs(motion::wrapAngle(pose.theta - endpoint.pose.theta)) * 180 / 3.141592653589793;
        const double time = result.elapsed_s * scale;
        if (result.elapsed_s >= options.timeoutSeconds) {
            result.status = motion::FollowStatus::TimedOut;
            break;
        }
        const bool positionReached = result.position_error_in <= options.positionToleranceIn;
        if (time >= endpoint.time_s) {
            if (positionReached && result.heading_error_deg <= options.headingToleranceDeg) {
                result.status = motion::FollowStatus::Completed;
                break;
            }
            if (options.endpointCorrectionSeconds == 0 ||
                result.elapsed_s >= endpoint.time_s / scale + options.endpointCorrectionSeconds) {
                result.status = motion::FollowStatus::EndError;
                break;
            }
            if (!correctingEndpoint) {
                const double goalBearing = std::atan2(endpoint.pose.y - pose.y, endpoint.pose.x - pose.x);
                reverseEndpointApproach = std::abs(motion::wrapAngle(goalBearing - pose.theta)) > guantrain::math::pi / 2;
                correctingEndpoint = true;
            }
        }
        auto reference = sampleTrajectory(trajectory.view(), time);
        reference.velocity.v *= scale;
        reference.velocity.omega *= scale;
        const auto velocity = correctingEndpoint
            ? correctEndpoint(pose, endpoint.pose, limits, positionReached, reverseEndpointApproach)
            : controller->calculate(pose, reference);
        double deltaSeconds =
            result.elapsed_s == 0 ? options.periodSeconds : (now - previousMs) / 1000.0;
        if (deltaSeconds <= 0) {
            deltaSeconds = options.periodSeconds;
        }
        if (!motion::isFinite(velocity)) {
            result.status = motion::FollowStatus::InvalidInput;
            break;
        }
        auto wheels = motion::toWheelVelocity(velocity, limits.track_width_m);
        const auto referenceSI = motion::trajectorySampleToSI(reference);
        auto referenceWheels = motion::toWheelVelocity(referenceSI.velocity, limits.track_width_m);
        if (correctingEndpoint) {
            constexpr double endpointAcceleration = guantrain::math::inchesToMeters(30);
            referenceWheels = motion::slewWheelVelocity(wheels, previousReference,
                std::min(endpointAcceleration, limits.max_wheel_acceleration_mps2), deltaSeconds);
            wheels = referenceWheels;
        }
        // Interpolated spline samples can change their acceleration abruptly.
        constexpr double accelerationFilterSeconds = 0.04;
        const double blend = deltaSeconds / (accelerationFilterSeconds + deltaSeconds);
        referenceAcceleration.left += blend *
            ((referenceWheels.left - previousReference.left) / deltaSeconds - referenceAcceleration.left);
        referenceAcceleration.right += blend *
            ((referenceWheels.right - previousReference.right) / deltaSeconds - referenceAcceleration.right);
        {
            Lock lock(controlMutex_);
            if (generation_ != token) {
                result.status = motion::FollowStatus::Cancelled;
                break;
            }
            // Recheck ownership under the same lock as the motor write. A driver
            // takeover between pose sampling and control calculation wins.
            active_->progressIn = progressIn;
            if (!motors_.writeTrajectorySI(wheels, referenceWheels, referenceAcceleration, deltaSeconds)) {
                result.status = motion::FollowStatus::OutputFailed;
                break;
            }
            if (config_.publishTelemetry && now - lastTelemetry >= 100) {
                lastTelemetry = now;
                const auto emit = [&](const char* topic, double value) {
                    config_.publishTelemetry(topic, value, now);
                };
                emit("trajectory.controller", static_cast<int>(selectedController));
                emit("trajectory.elapsed_s", result.elapsed_s);
                emit("trajectory.speed_scale", scale);
                emit("trajectory.endpoint_correction", correctingEndpoint);
                emit("trajectory.reference_x_m", referenceSI.pose.x);
                emit("trajectory.reference_y_m", referenceSI.pose.y);
                emit("trajectory.reference_heading_rad", referenceSI.pose.theta);
                emit("trajectory.reference_mps", referenceSI.velocity.v);
                emit("trajectory.reference_radps", referenceSI.velocity.omega);
                emit("trajectory.left_request_mps", wheels.left);
                emit("trajectory.right_request_mps", wheels.right);
            }
        }
        previousReference = referenceWheels;
        if (selectedController == motion::Controller::Ramsete) {
            ++result.ramsete_updates;
        } else {
            ++result.lqr_updates;
        }
        previousMs = now;
        waitForNextTick(tick, periodMs);
    }
    return result;
}

motion::FollowResult GuanTrain::ltv(motion::LqrTrajectory path, motion::LtvConfig config,
                                             const motion::FollowOptions& options,
                                             motion::CancelRequested cancel, bool async) {
    motion::TrajectoryConstraints constraints;
    constraints.trackWidth = options.limits.track_width_in;
    constraints.maxWheelVelocity = options.limits.max_wheel_speed_ips;
    // Generated LQR headers carry wheel limits; planner-wide metadata can instead
    // be supplied with Trajectory::fromLqr.
    constraints.maxVelocity = constraints.maxAngularVelocity =
        constraints.maxCentripetalAcceleration = 1e9;
    TrajectoryFollowOptions follow;
    follow.periodSeconds = options.period_s;
    follow.timeoutSeconds = options.timeout_s;
    follow.positionToleranceIn = options.position_tolerance_in;
    follow.headingToleranceDeg = options.heading_tolerance_deg;
    follow.cancel = std::move(cancel);
    return ltv(motion::Trajectory::fromLqr(path, constraints), config, std::move(follow), async);
}

} // namespace guantrain
