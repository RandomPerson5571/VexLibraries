#include "guantrain/chassis/trajectory/trajectoryProvider.hpp"
#include <algorithm>
#include <cmath>
#include <exception>

namespace guantrain::motion {
Trajectory trajectoryFromSquiggles(const std::vector<squiggles::ProfilePoint>& points,
                                  TrajectoryConstraints constraints) {
    Trajectory result;
    result.constraints = constraints;
    result.samples.reserve(points.size());
    double previousHeading = 0;
    for (const auto& point : points) {
        const auto& vector = point.vector;
        if (!std::isfinite(point.curvature) || !std::isfinite(vector.pose.yaw)) return {};
        const double heading = result.samples.empty() ? vector.pose.yaw :
            previousHeading + wrapAngle(vector.pose.yaw - previousHeading);
        previousHeading = heading;
        result.samples.push_back({point.time,
            {vector.pose.x / 0.0254, vector.pose.y / 0.0254, heading * 180 / guantrain::math::pi},
            {vector.vel / 0.0254, vector.vel * point.curvature * 180 / guantrain::math::pi}, {}});
    }
    return result.valid() ? result : Trajectory{};
}

Trajectory SquigglesTrajectoryProvider::generate() const {
    const auto& c = options_.constraints;
    const double values[] = {c.maxVelocity, c.maxAcceleration, c.maxDeceleration,
        c.maxCentripetalAcceleration, c.maxAngularVelocity, c.maxAngularAcceleration,
        c.maxWheelVelocity, c.trackWidth, c.samplePeriod, options_.maxJerkIps3};
    for (double value : values) if (!std::isfinite(value) || value <= 0) return {};
    if (c.samplePeriod < 0.005 || c.samplePeriod > 0.1 || waypoints_.size() < 2) return {};
    std::vector<squiggles::Pose> poses;
    for (const auto& waypoint : waypoints_) {
        if (!std::isfinite(waypoint.x_in) || !std::isfinite(waypoint.y_in) ||
            !std::isfinite(waypoint.heading_deg)) return {};
        squiggles::Pose pose(waypoint.x_in * 0.0254, waypoint.y_in * 0.0254,
            waypoint.heading_deg * guantrain::math::pi / 180 + (options_.reversed ? guantrain::math::pi : 0));
        if (!poses.empty() && pose.dist(poses.back()) < 1e-6) return {}; // No in-place turns.
        poses.push_back(pose);
    }
    try {
        const squiggles::Constraints linear(c.maxVelocity * 0.0254,
            c.maxAcceleration * 0.0254, options_.maxJerkIps3 * 0.0254, 1000,
            -c.maxDeceleration * 0.0254);
        auto wheel = linear;
        wheel.max_vel = c.maxWheelVelocity * 0.0254;
        auto model = std::make_shared<squiggles::TankModel>(c.trackWidth * 0.0254, wheel);
        squiggles::SplineGenerator generator(linear, model, c.samplePeriod);
        auto points = generator.generate(poses, options_.fast);
        if (points.size() < 2) return {};
        // Squiggles constrains linear/wheel dynamics. Stretch time uniformly to
        // also enforce angular and centripetal limits, preserving geometry.
        double scale = 1;
        for (std::size_t i = 0; i < points.size(); ++i) {
            const auto& p = points[i];
            const double v = p.vector.vel / 0.0254;
            const double omega = p.vector.vel * p.curvature * 180 / guantrain::math::pi;
            if (!std::isfinite(v) || !std::isfinite(omega) || !std::isfinite(p.time) ||
                !std::isfinite(p.vector.pose.x) || !std::isfinite(p.vector.pose.y) ||
                !std::isfinite(p.vector.pose.yaw) || (i == 0 && p.time != 0)) return {};
            if (std::abs(v) > 0) scale = std::min(scale, c.maxVelocity / std::abs(v));
            if (std::abs(omega) > 0) scale = std::min(scale, c.maxAngularVelocity / std::abs(omega));
            const auto wheels = toWheelVelocity({p.vector.vel, p.vector.vel * p.curvature}, c.trackWidth * 0.0254);
            const double peak = peakWheelSpeed(wheels) / 0.0254;
            if (peak > 0) scale = std::min(scale, c.maxWheelVelocity / peak);
            const double centripetal = std::abs(v * omega * guantrain::math::pi / 180);
            if (centripetal > 0) scale = std::min(scale, std::sqrt(c.maxCentripetalAcceleration / centripetal));
            if (i) {
                const auto& prev = points[i - 1];
                const double dt = p.time - prev.time;
                if (dt <= 0) return {};
                const double acceleration = (std::abs(v) - std::abs(prev.vector.vel / 0.0254)) / dt;
                if (acceleration != 0) scale = std::min(scale, std::sqrt(
                    (acceleration > 0 ? c.maxAcceleration : c.maxDeceleration) / std::abs(acceleration)));
                const double alpha = std::abs(omega - prev.vector.vel * prev.curvature * 180 / guantrain::math::pi) / dt;
                if (alpha > 0) scale = std::min(scale, std::sqrt(c.maxAngularAcceleration / alpha));
            }
        }
        if (!std::isfinite(scale) || scale <= 0) return {};
        // Leave a small margin for floating-point validation at active limits.
        scale *= 1 - 1e-9;
        for (auto& p : points) {
            p.time /= scale;
            p.vector.vel *= scale;
            if (options_.reversed) {
                p.vector.pose.yaw -= guantrain::math::pi;
                p.vector.vel = -p.vector.vel;
                p.curvature = -p.curvature;
            }
        }
        return trajectoryFromSquiggles(points, c);
    } catch (const std::exception&) {
        return {};
    }
}
} // namespace guantrain::motion
