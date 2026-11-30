#pragma once

// Adapters that produce owned trajectories from offline exports or waypoint generation.

#include "guantrain/chassis/trajectory.hpp"
#include "guantrain/detail/squiggles/squiggles.hpp"
#include <utility>

namespace guantrain::motion {

// Providers materialize owned, controller-independent samples before following.
// Do generation during initialization; it may allocate and take substantial time.
class TrajectoryProvider {
public:
    virtual ~TrajectoryProvider() = default;
    // Returns a value owning its sample arrays; check valid() before execution.
    virtual Trajectory generate() const = 0;
};

// Stores an owned offline path; generate() returns a copy of that path.
class OfflineTrajectoryProvider final : public TrajectoryProvider {
public:
    // Accepts either Trajectory::fromLqr/fromPlanner or a generated trajectory().
    explicit OfflineTrajectoryProvider(Trajectory trajectory) : trajectory_(std::move(trajectory)) {}
    Trajectory generate() const override { return trajectory_; }
private:
    Trajectory trajectory_;
};

// Explicit waypoint type avoids confusing stored inches/degrees with SI Pose.
struct TrajectoryWaypoint { double x_in, y_in, heading_deg; }; // CCW from +x
// Constraints follow the public inches/degrees/seconds convention. maxJerkIps3
// is inches/s^3; the adapter converts these values for the SI Squiggles library.
struct SquigglesOptions {
    TrajectoryConstraints constraints;
    double maxJerkIps3 = 6 / 0.0254;
    bool reversed = false; // Waypoints describe robot heading, even in reverse.
    bool fast = true;
};

// Adapter for native Squiggles output (meters, radians, seconds).
// Invalid output returns an empty trajectory; headings are unwrapped.
Trajectory trajectoryFromSquiggles(const std::vector<squiggles::ProfilePoint>& points,
                                  TrajectoryConstraints constraints);

class SquigglesTrajectoryProvider final : public TrajectoryProvider {
public:
    // Copies/moves the waypoint description now; generation is deferred until
    // generate(), so construction alone does not calculate a path.
    SquigglesTrajectoryProvider(std::vector<TrajectoryWaypoint> waypoints,
                                SquigglesOptions options = {})
        : waypoints_(std::move(waypoints)), options_(options) {}
    // Generation errors, degenerate waypoints, or invalid constraints return an
    // empty trajectory, rejected by the common follower with InvalidInput.
    Trajectory generate() const override;
private:
    std::vector<TrajectoryWaypoint> waypoints_;
    SquigglesOptions options_;
};
} // namespace guantrain::motion
