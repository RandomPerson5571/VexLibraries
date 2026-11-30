#include "guantrain/api.hpp"

#include <cassert>
#include <cmath>
#include <future>
#include <iostream>
#include <stdexcept>

using guantrain::GuanTrain;
using guantrain::GuanTrainConfig;
using guantrain::motion::FollowResult;
using guantrain::motion::FollowStatus;

extern "C" std::uint32_t vexDeviceGetTimestampByIndex(std::uint32_t) {
    return sim::rangeStamp;
}

namespace {
void expect(FollowResult result, FollowStatus status, const char* label) {
    if (result.status != status) {
        std::cerr << label << " returned " << static_cast<int>(result.status)
                  << " (position error " << result.position_error_in
                  << ", heading error " << result.heading_error_deg
                  << ", elapsed " << result.elapsed_s << ")\n";
        std::abort();
    }
}

template<class Predicate>
bool within(unsigned ms, Predicate check) {
    const auto start = pros::millis();
    while (pros::millis() - start < ms) {
        if (check()) return true;
        pros::delay(2);
    }
    return check();
}

GuanTrainConfig sensors(pros::Imu& imu, pros::Rotation& forward) {
    GuanTrainConfig config;
    config.odometry.emplace();
    config.odometry->imu = &imu;
    config.odometry->forward = {&forward, 2.75};
    config.pointMove.positionToleranceIn = 0.5;
    return config;
}

void driverOnly() {
    sim::reset();
    sim::autonomous = false;
    pros::MotorGroup left({1, 5, 6}), right({-2});
    GuanTrainConfig config;
    config.throttleCurve = {5, 2};
    GuanTrain drive(left, right, config);
    assert(!drive.calibrate() && !drive.localizationReady() && !drive.getPose());
    assert(!drive.setPose(0, 0, 0) && !drive.estimateSI());
    drive.tank(127, 127);
    assert((sim::output() == std::array{12000, -12000}));
    drive.tank(5, 5);
    assert((sim::output() == std::array{0, 0}));
    drive.arcade(127, 127, true, 1);
    assert((sim::output() == std::array{12000, 12000}));
    drive.curvature(80, 0, true);
    assert(sim::output()[0] > 0 && sim::output()[1] < 0);
    const auto driverOutput = sim::output();
    expect(drive.moveToPoint(6, 0, 1000), FollowStatus::InvalidPose, "driver-only point");
    expect(drive.turnToHeading(0, 1000, {}, false), FollowStatus::InvalidPose, "driver-only turn");
    expect(drive.followRamsete(10, 0, 0), FollowStatus::InvalidPose, "driver-only RAMSETE");
    assert(sim::output() == driverOutput && sim::liveTasks == 0);
    drive.stopDriver();
    assert((sim::output() == std::array{0, 0}));
    assert(drive.driveVelocity(10, 10, 0.01));
    assert((sim::output() != std::array{0, 0}));
    sim::autonomous = true;
    drive.tank(127, 127);
    assert((sim::output() == std::array{0, 0}));
    assert(!drive.driveVelocity(10, 10, 0.01));
    drive.cancelAllMotions();
    assert((sim::output() == std::array{0, 0}));
    try {
        pros::MotorGroup duplicate({-1});
        GuanTrain bad(left, duplicate);
        assert(false);
    } catch (const std::invalid_argument&) {}
}

void autonomousWithoutDistanceSensors() {
    sim::reset();
    pros::MotorGroup left({1}), right({-2});
    pros::Imu imu(3);
    pros::Rotation forward(4);
    auto config = sensors(imu, forward);
    // Fusion can be enabled with zero registered sensors.
    config.distanceFusion.enabled = true;
    const auto reads = sim::rangeReads.load();
    GuanTrain drive(left, right, config);
    assert(drive.setPose(0, 0, 90));
    assert(drive.calibrate(false) && drive.localizationReady());
    assert(within(200, [] { return sim::liveTasks == 2; }));
    assert(std::abs(drive.getPose()->theta - 90) < 0.05);
    expect(drive.moveToPoint(12, 0, 3500, {}, false), FollowStatus::Completed, "point");
    assert(drive.waitUntilWithin({12, 0, 0}, 0.6));
    expect(drive.turnToHeading(0, 3500, {}, false), FollowStatus::Completed, "turn");
    expect(drive.swingToHeading(30, guantrain::DriveSide::Left, 3500, {}, false), FollowStatus::Completed, "swing");

    assert(drive.setPose(0, 0, 0));
    expect(drive.moveToPose(0, 8, 10, 4000, {}, false), FollowStatus::Completed, "move to pose");
    assert(drive.setPose(0, 0, 0));
    expect(drive.follow({{0, 0}, {0, 4}, {0, 10}}, 3, 3500, true, false), FollowStatus::Completed, "path");

    assert(drive.setPose(0, 0, 0));
    guantrain::TrajectoryFollowOptions follow;
    follow.endpointCorrectionSeconds = 1.2;
    follow.positionToleranceIn = 1.5;
    expect(drive.followRamsete(0, 12, 0, {}, follow), FollowStatus::Completed, "RAMSETE");
    assert(drive.trajectoryResult().ramsete_updates > 0);
    assert(drive.setPose(0, 0, 0));
    expect(drive.followLtvLqr(0, 12, 0, {}, follow, true), FollowStatus::Running, "async LTV-LQR");
    drive.waitUntilDone();
    expect(drive.trajectoryResult(), FollowStatus::Completed, "LTV-LQR");
    assert(drive.trajectoryResult().lqr_updates > 0);
    assert(sim::rangeReads == reads);

    expect(drive.moveToPoint(0, 100, 4000), FollowStatus::Running, "motion before localization failure");
    assert(within(200, [&] { return drive.owner() == GuanTrain::Owner::Motion; }));
    sim::validSensors = false;
    assert(within(200, [&] { return !drive.localizationReady(); }));
    assert(within(200, [&] { return !drive.isInMotion(); }));
    assert((sim::output() == std::array{0, 0}));
    expect(drive.moveToPoint(2, 0, 500), FollowStatus::InvalidPose, "failed pod/IMU");
    sim::autonomous = false;
    drive.tank(35, 35);
    assert((sim::output() != std::array{0, 0}));
    drive.stopDriver();
    sim::validSensors = true;
    assert(within(500, [&] { return drive.localizationReady(); }));
}

void cancellationAndOptionalWallReset() {
    sim::reset();
    pros::MotorGroup left({1}), right({-2});
    pros::Imu imu(3);
    pros::Rotation forward(4);
    pros::Distance range(5);
    auto config = sensors(imu, forward);
    config.distanceFusion.enabled = true;
    GuanTrain drive(left, right, config);
    assert(drive.calibrate(false));
    {
        std::lock_guard guard(sim::plant.mutex);
        sim::plant.hold = true;
    }
    auto active = std::async(std::launch::async, [&] {
        return drive.moveToPoint(0, 30, 5000, {}, false);
    });
    assert(within(300, [&] { return drive.owner() == GuanTrain::Owner::Motion; }));
    assert(within(300, [] { return sim::output()[0] > 0; }));
    expect(drive.turnToHeading(0, 800), FollowStatus::Running, "queued turn");
    drive.cancelMotion();
    assert(active.wait_for(std::chrono::seconds(1)) == std::future_status::ready);
    expect(active.get(), FollowStatus::Cancelled, "active cancellation");
    drive.waitUntilDone();
    assert((sim::output() == std::array{0, 0}));

    auto turning = std::async(std::launch::async, [&] { return drive.turnToHeading(90, 5000, {}, false); });
    assert(within(300, [&] { return drive.owner() == GuanTrain::Owner::Motion; }));
    auto queued = std::async(std::launch::async, [&] { return drive.moveToPoint(0, 10, 5000, {}, false); });
    pros::delay(20);
    sim::autonomous = false;
    drive.tank(63, 63);
    const auto driverOutput = sim::output();
    assert(turning.wait_for(std::chrono::seconds(1)) == std::future_status::ready);
    assert(queued.wait_for(std::chrono::seconds(1)) == std::future_status::ready);
    expect(turning.get(), FollowStatus::Cancelled, "driver takeover");
    expect(queued.get(), FollowStatus::Cancelled, "queue purge");
    assert(sim::output() == driverOutput && drive.owner() == GuanTrain::Owner::Driver);
    drive.stopDriver();

    assert(drive.setWalls({{-40, -20, 40, -20}, {40, -20, 40, 25},
                           {40, 25, -40, 25}, {-40, 25, -40, -20}}));
    const auto north = guantrain::state::wall_reset::Wall::north;
    assert(!drive.resetFromDistance(5, north, true));
    assert(drive.addDistanceSensor(range, {}));
    assert(!drive.addDistanceSensor(range, {}));
    assert(!drive.resetFromDistance(5, north));
    sim::rangeMm = 508;
    assert(drive.resetFromDistance(5, north, true));
    assert(std::abs(drive.getPose()->y - 5) < 0.05);
    assert(within(300, [&] {
        ++sim::rangeStamp;
        for (const auto& item : drive.takeInnovations())
            if (item.source == 7 && item.accepted) return true;
        return false;
    }));
    assert(drive.resetLocalPosition());
    assert(std::abs(drive.getPose()->y) < 0.05);

    expect(drive.moveToPoint(0, 20, 5000), FollowStatus::Running, "shutdown during motion");
    assert(within(300, [&] { return drive.owner() == GuanTrain::Owner::Motion; }));
}

void profiledPoint() {
    sim::reset();
    pros::MotorGroup left({1}), right({-2});
    pros::Imu imu(3);
    pros::Rotation forward(4);
    auto config = sensors(imu, forward);
    config.motors.useFeedforward = true;
    const double kV = 12 / (600 * sim::wheelMetersPerRpm / guantrain::math::metersPerInch);
    config.motors.leftFeedforward = config.motors.rightFeedforward = {0, kV, 0.002};
    GuanTrain drive(left, right, config);
    assert(drive.calibrate(false));
    expect(drive.moveToPoint(0, -8, 3500, {.forwards = false}, false),
           FollowStatus::Completed, "reverse profiled point");
    assert(drive.getPose()->y < -7.5);
}
} // namespace

int main() {
    driverOnly();
    autonomousWithoutDistanceSensors();
    assert(sim::liveTasks == 0);
    cancellationAndOptionalWallReset();
    assert(sim::liveTasks == 0 && (sim::output() == std::array{0, 0}));
    profiledPoint();
    assert(sim::liveTasks == 0);
    std::cout << "GuanTrain simulated hardware and task integration passed\n";
}
