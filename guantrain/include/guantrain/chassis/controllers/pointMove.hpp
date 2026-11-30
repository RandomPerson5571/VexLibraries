#pragma once

#include "guantrain/chassis/controllers/pointProfile.hpp"
#include <cstdint>

namespace guantrain::motion {
// Position in inches; heading clockwise in radians from field +Y.
struct PointObservation { double x, y, theta; };

struct PointMoveState {
    double previousHeading, previousProgress = 0, profileTime = 0;
    bool aligned = false;
    double measuredVelocity = 0;
    std::uint32_t settledMs = 0;
};

struct PointMoveStep {
    PointMoveState state;
    ProfileReference reference;
    double progress, remaining, headingError, leftCommand, rightCommand;
    bool complete;
};

struct PointMovePlan {
    double startX, startY, x, y, length, ux, uy, bearing, cap;
    bool forwards;
    double minSpeed, earlyExitRange;
    PointProfile profile;
    PointMoveConfig tuning;
    WheelFeedforward left, right;

    PointMoveStep step(PointMoveState state, PointObservation pose, std::uint32_t elapsedMs) const;
};
} // namespace guantrain::motion
