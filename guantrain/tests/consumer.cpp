#include "guantrain/api.hpp"

// Compile and link only. These entry points leave the drivetrain parked.
namespace {
pros::MotorGroup left({1}, pros::MotorGears::blue);
pros::MotorGroup right({-2}, pros::MotorGears::blue);
pros::Imu imu(3);
pros::Rotation forward(4);
pros::Distance range(5);

guantrain::GuanTrain driverOnly(left, right);

guantrain::GuanTrainConfig settings() {
    guantrain::GuanTrainConfig config;
    config.odometry.emplace();
    config.odometry->imu = &imu;
    config.odometry->forward = {&forward, 2.75};
    return config;
}
guantrain::GuanTrain localized(left, right, settings());
volatile bool exerciseMotion = false;
}

extern "C" void initialize() {
    driverOnly.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    localized.setPose(0, 0, 0);
    localized.calibrate(false);
    localized.addDistanceSensor(range, {});
    const auto path = guantrain::motion::SquigglesTrajectoryProvider({{0, 0, 0}, {12, 0, 0}}).generate();
    (void)path.valid();
}
extern "C" void disabled() { localized.cancelAllMotions(); }
extern "C" void competition_initialize() {}
extern "C" void autonomous() {
    if (!exerciseMotion) return;
    using guantrain::DriveSide;
    localized.moveToPoint(6, 0, 1000);
    localized.moveToPose(6, 8, 0, 1000);
    localized.turnToHeading(0, 1000);
    localized.turnToPoint(0, 0, 1000);
    localized.swingToHeading(90, DriveSide::Left, 1000);
    localized.swingToPoint(0, 0, DriveSide::Right, 1000);
    localized.follow({{0, 0}, {6, 0}}, 3, 1000);
    localized.followRamsete(12, 0, 90);
    localized.followLtvLqr(12, 0, 90);
    localized.waitUntilDone();
}
extern "C" void opcontrol() {
    if (!exerciseMotion) return;
    driverOnly.tank(0, 0);
    driverOnly.arcade(0, 0);
    driverOnly.curvature(0, 0);
    driverOnly.driveVelocity(0, 0, 0.01);
    driverOnly.stopDriver();
}
