#pragma once

// Common feedback interface so a trajectory can use either LTV-LQR or RAMSETE.

#include "guantrain/chassis/trajectory.hpp"

namespace guantrain::motion {
// Feedback identity for drivetrain ownership and update diagnostics.
enum class Controller { LtvLqr, Ramsete };
// Measured pose and output velocity are SI. References use the common stored
// trajectory contract (inches/degrees/seconds), regardless of their provider.
class TrajectoryController {
public:
    virtual ~TrajectoryController() = default;
    // Check construction/tuning once before entering the timed follower loop.
    virtual Controller kind() const = 0;
    virtual bool valid() const = 0;
    // Stateless with respect to hardware: compute a body velocity command only.
    // The follower performs cancellation checks, wheel limiting and motor output.
    virtual Velocity calculate(Pose measured, const TrajectorySample& reference) const = 0;
};

} // namespace guantrain::motion
