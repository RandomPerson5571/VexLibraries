# GuanTrain

GuanTrain is a differential-drive library for PROS V5. It includes joystick control, optional EKF localization, point and pose moves, turns, swings, polyline following, and RAMSETE and LTV-LQR trajectory control. Include `guantrain/api.hpp` to access the library.

## Install

The stable depot and versioned ZIP live together in `depot/`. Once those files are published on the repository’s `main` branch, run these commands in a PROS V5 project.

```sh
pros c add-depot GuanTrain https://raw.githubusercontent.com/RandomPerson5571/VexRobotics/main/libraries/guantrain/depot/stable.json
pros c apply GuanTrain
```

To install from a checkout or downloaded ZIP, use the local archive.

```sh
pros c fetch /path/to/GuanTrain@0.1.0.zip
pros c apply GuanTrain@0.1.0 --no-download
```

The template installs namespaced headers and C++ sources. It requires the PROS V5 kernel 4.2.1 or later in the 4.x series and a C++20 or newer toolchain. The consumer project compiles GuanTrain with its own toolchain. The template declares no other library dependencies.

## Driver control

Motor groups are the only required hardware. Use signed PROS ports for motor reversal, and configure the wheel diameter, track width, cartridge RPM, and external gearing for your chassis. An empty odometry configuration leaves both chassis tasks inactive and allows `tank`, `arcade`, `curvature`, and `driveVelocity`. Call driver commands at your normal controller-loop cadence.

```cpp
#include "guantrain/api.hpp"

pros::MotorGroup left({1, 2}, pros::MotorGears::blue);
pros::MotorGroup right({-3, -4}, pros::MotorGears::blue);

guantrain::GuanTrainConfig drivetrain() {
    guantrain::GuanTrainConfig config;
    config.motors.wheelDiameterIn = 2.75;
    config.motors.trackWidthIn = 13;
    config.motors.motorRpm = 600;
    config.motors.wheelTurnsPerMotorTurn = 0.6;
    return config;
}

guantrain::GuanTrain chassis(left, right, drivetrain());

void driveStep(int throttle, int steer) {
    chassis.arcade(throttle, steer);
}
```

## Autonomous and localization

Assign an IMU and a forward tracking wheel during construction. Additional tracking wheels and distance sensors are optional. Initialize the EKF with `calibrate()`. A valid `setPose()` call before calibration seeds the initial origin, and calling it afterward resets the active estimate. If the sensors are unavailable or the estimate is stale, `getPose()` returns an empty optional and pose-based commands report `InvalidPose`. An active motion stops when feedback is lost. Direct drive commands also require a fresh estimate whenever PROS reports autonomous mode.

```cpp
#include "guantrain/api.hpp"

pros::MotorGroup left({1, 2}, pros::MotorGears::blue);
pros::MotorGroup right({-3, -4}, pros::MotorGears::blue);
pros::Imu imu(5);
pros::Rotation trackingWheel(6);

guantrain::GuanTrainConfig drivetrain() {
    guantrain::GuanTrainConfig config;
    config.odometry.emplace();
    config.odometry->imu = &imu;
    config.odometry->forward = {&trackingWheel, 2.75}; // tracking wheel diameter, inches
    return config;
}

guantrain::GuanTrain chassis(left, right, drivetrain());

extern "C" void initialize() {
    chassis.setPose(0, 0, 0);
    chassis.calibrate();
}

extern "C" void autonomous() {
    using guantrain::motion::FollowStatus;
    if (chassis.moveToPoint(0, 24, 3000, {}, false).status != FollowStatus::Completed) return;
    chassis.turnToHeading(90, 2000, {}, false);
}
```

Chassis poses and waypoint motion arguments use inches and clockwise degrees from field +Y. Timed trajectory samples use inches and counterclockwise degrees from +X. The numerical APIs and SI snapshots document their units separately. GuanPlanner exports can supply the timed samples through `guantrain::motion::Trajectory`.

`moveToPoint` uses velocity feedback by default. Set `motors.useFeedforward` and supply measured wheel gains to use the profiled voltage controller. The library has its own turn, swing, move-to-pose, and polyline controllers. For geometric path following, pass a `std::vector<guantrain::PathPoint>` to `follow`; for timed paths use `followRamsete` or `followLtvLqr`.

Register a distance sensor with `addDistanceSensor` and describe the field with `setWalls`. Enable `distanceFusion.enabled` for periodic EKF wall corrections. `resetFromDistance` is also available for an explicit reset using a registered sensor and a confirmed clear ray. Distance sensor mounts use body-forward and body-left inches and counterclockwise yaw.

One PROS task updates localization and another executes queued motion. A blocking command waits on its ticket. Driver input, wheel output, pose resets, and `cancelAllMotions` preempt queued motion. `cancelMotion` cancels the active request and allows queued work to proceed. Every autonomous motor write and completion stop checks ownership under the control mutex.

## Build and verify

Run `make template` here to regenerate the versioned ZIP and stable index. Use a new `VERSION` for each published change so earlier archives remain available. Commit the ZIP and index together when publishing the depot.

`make check-template` checks the packaged bytes against the source. `make test` runs the EKF regression and the threaded chassis simulation. With PROS and its ARM toolchain on PATH, `make integration` also installs the archive over a loopback HTTP depot into a fresh project and links monolithic and hot/cold firmware. The test registers a temporary depot and removes it afterward. No hardware upload is part of the test.

Robot Squiggles is bundled under its MIT license. Its license is included in the template and its provenance is in [third_party/robotsquiggles](third_party/robotsquiggles).
