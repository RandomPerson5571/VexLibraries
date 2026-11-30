#pragma once

#include "guantrain/chassis/controllers/ltvLqr.hpp"
#include "guantrain/chassis/controllers/pointProfile.hpp"
#include "guantrain/chassis/controllers/ramsete.hpp"
#include "guantrain/chassis/drivetrain/motorDrive.hpp"
#include "guantrain/chassis/localization/publicUnits.hpp"
#include "guantrain/chassis/trajectory.hpp"
#include "pros/distance.hpp"
#include "pros/rtos.hpp"

#include <atomic>
#include <deque>
#include <functional>
#include <memory>
#include <optional>

namespace guantrain {

// Robot-facing pose: inches, clockwise degrees from +Y.
struct Pose { double x = 0, y = 0, theta = 0; };
struct PathPoint { double x = 0, y = 0; }; // inches

struct DriveCurve {
    double deadband = 0; // joystick units (0 until 127)
    double exponent = 1; // 1 gives linear response outside the deadband
};

struct GuanTrainConfig {
    motion::MotorDriveConfig motors;
    std::optional<state::ProsOdometryConfigInchesDegrees> odometry;
    state::EkfConfigInchesDegrees ekf;
    state::DistanceResetConfigInches distanceReset;
    state::DistanceFusionConfigInchesDegrees distanceFusion;
    std::uint32_t localizationPeriodMs = 10;
    std::uint32_t maxPoseAgeMs = 100;
    motion::PointMoveConfig pointMove;
    DriveCurve throttleCurve, steerCurve;
    double turnGain = 3;             // rad/s per rad of heading error
    double turnDamping = 0.08;       // rad/s per rad/s of measured yaw
    double turnToleranceDeg = 2;
    std::uint32_t turnSettleMs = 60;
    // Fast, task-safe callback. It may run under a chassis lock and must not
    // call back into the chassis.
    void (*publishTelemetry)(const char*, double, std::uint32_t) noexcept = nullptr;
};

struct MoveToPointParams {
    bool forwards = true;
    double maxSpeed = 127;
    double minSpeed = 0;
    double earlyExitRange = 0; // inches, active when minSpeed > 0
};

struct MoveToPoseParams {
    bool forwards = true;
    double maxSpeed = 127;
    double lead = 0.6; // fraction of range to project behind the goal
};

enum class TurnDirection { Shortest, Clockwise, Counterclockwise };
enum class DriveSide { Left, Right };

struct TurnParams {
    double maxSpeed = 127;
    TurnDirection direction = TurnDirection::Shortest;
};

struct TurnToPointParams {
    bool forwards = true;
    double maxSpeed = 127;
    TurnDirection direction = TurnDirection::Shortest;
};

struct TrajectoryFollowOptions {
    double periodSeconds = 0.01;
    double timeoutSeconds = 15;
    double speedScale = 1;
    double positionToleranceIn = 0.03 / math::metersPerInch;
    double headingToleranceDeg = math::radiansToDegrees(0.05);
    motion::CancelRequested cancel;
    bool runInDriverControl = false;
    double endpointCorrectionSeconds = 0;
};

class GuanTrain {
public:
    enum class Owner { Idle, Driver, Motion, LtvLqr, Ramsete, WheelVelocity };

    // Motors and any configured sensors must outlive this object.
    GuanTrain(pros::MotorGroup& left, pros::MotorGroup& right, GuanTrainConfig config = {});
    ~GuanTrain();
    GuanTrain(const GuanTrain&) = delete;
    GuanTrain& operator=(const GuanTrain&) = delete;

    // A driver-only setup can omit this call. A sensor-equipped setup calls it
    // before autonomous. A failed baseline can recover on a later worker tick.
    bool calibrate(bool calibrateImu = true);
    bool localizationReady();
    std::optional<Pose> getPose();
    std::optional<state::EstimateInchesDegrees> estimate();
    std::optional<state::Estimate> estimateSI();
    bool setPose(Pose pose);
    bool setPose(double x, double y, double theta) { return setPose({x, y, theta}); }
    bool resetLocalPosition();
    std::vector<state::Innovation> takeInnovations();
    std::uint32_t innovationDrops();

    bool setWalls(const std::vector<state::WallInches>& walls);
    bool setWallsSI(const std::vector<state::Wall>& walls);
    bool addDistanceSensor(pros::Distance& sensor, state::SensorMountInchesDegrees mount);
    bool addDistanceSensorSI(pros::Distance& sensor, state::SensorMount mount);
    bool resetFromDistance(std::uint8_t port, state::wall_reset::Wall wall, bool clearRay = false);

    // Joystick input is in [-127, 127]. In arcade mode, bias=0 prioritizes
    // throttle under saturation and bias=1 prioritizes steering.
    void tank(int left, int right, bool disableDriveCurve = false);
    void arcade(int throttle, int turn, bool disableDriveCurve = false, double desaturateBias = 0.5);
    void curvature(int throttle, int turn, bool disableDriveCurve = false);
    void stopDriver();
    bool setBrakeMode(pros::motor_brake_mode_e_t mode);
    bool driveVelocity(double leftIps, double rightIps, double dtSeconds);

    // Pose motions require a fresh localization estimate. By default they
    // queue and return Running. Set async=false to wait for the ticket's result.
    motion::FollowResult moveToPoint(double x, double y, int timeout,
                                    MoveToPointParams params = {}, bool async = true);
    motion::FollowResult moveToPose(double x, double y, double theta, int timeout,
                                   MoveToPoseParams params = {}, bool async = true);
    motion::FollowResult turnToHeading(double theta, int timeout, TurnParams params = {}, bool async = true);
    motion::FollowResult turnToPoint(double x, double y, int timeout, TurnToPointParams params = {}, bool async = true);
    motion::FollowResult swingToHeading(double theta, DriveSide side, int timeout,
                                       TurnParams params = {}, bool async = true);
    motion::FollowResult swingToPoint(double x, double y, DriveSide side, int timeout,
                                     TurnToPointParams params = {}, bool async = true);
    // Pure pursuit over an owned polyline. Coordinates and lookahead use inches.
    motion::FollowResult follow(std::vector<PathPoint> path, double lookahead, int timeout,
                                bool forwards = true, bool async = true, double maxSpeed = 127);

    // Trajectories block by default. With async=true, return Running immediately;
    // waitUntilDone() waits for completion, then trajectoryResult() reads the outcome.
    // Controller tuning is independent of the path and shared execution options.
    // Either controller accepts offline or runtime-generated trajectories.
    // Pass a GuanPlanner trajectory() directly, or generate a Squiggles spline from
    // the current pose through the supplied waypoints (in order) to x, y, theta.
    // Coordinates are inches and all coordinate-call headings are clockwise from +y.
    /// @param trajectory Timed field poses and velocities, such as GuanPlanner's trajectory() export. Headings are degrees CCW from +x.
    /// @param config RAMSETE gain b in inverse square inches and dimensionless damping ratio zeta.
    /// @param options Control period, timeout, speed scale, endpoint tolerances and optional cancellation callback.
    /// @param async True to return Running once accepted. False to wait for the final FollowResult.
    motion::FollowResult followRamsete(const motion::Trajectory& trajectory,
        motion::RamseteConfig config = {}, TrajectoryFollowOptions options = {}, bool async = false);
    /// @param x Target field x coordinate in inches.
    /// @param y Target field y coordinate in inches.
    /// @param theta Target heading in degrees clockwise from field +y.
    /// @param config RAMSETE gain b in inverse square inches and dimensionless damping ratio zeta.
    /// @param options Control period, timeout, speed scale, endpoint tolerances and optional cancellation callback.
    /// @param async True to return Running once accepted. False to wait for the final FollowResult.
    /// @param waypoints Intermediate field poses in travel order, excluding start and goal. Use inches and degrees clockwise from +y.
    motion::FollowResult followRamsete(double x, double y, double theta,
        motion::RamseteConfig config = {}, TrajectoryFollowOptions options = {}, bool async = false,
        std::vector<Pose> waypoints = {});
    /// @param trajectory Timed field poses and velocities, such as GuanPlanner's trajectory() export. Headings are degrees CCW from +x.
    /// @param config LTV-LQR state tolerances (in, in, deg) and input tolerances (in/s, deg/s).
    /// @param options Control period, timeout, speed scale, endpoint tolerances and optional cancellation callback.
    /// @param async True to return Running once accepted. False to wait for the final FollowResult.
    motion::FollowResult followLtvLqr(const motion::Trajectory& trajectory,
        motion::LtvConfig config = {}, TrajectoryFollowOptions options = {}, bool async = false);
    /// @param x Target field x coordinate in inches.
    /// @param y Target field y coordinate in inches.
    /// @param theta Target heading in degrees clockwise from field +y.
    /// @param config LTV-LQR state tolerances (in, in, deg) and input tolerances (in/s, deg/s).
    /// @param options Control period, timeout, speed scale, endpoint tolerances and optional cancellation callback.
    /// @param async True to return Running once accepted. False to wait for the final FollowResult.
    /// @param waypoints Intermediate field poses in travel order, excluding start and goal. Use inches and degrees clockwise from +y.
    motion::FollowResult followLtvLqr(double x, double y, double theta,
        motion::LtvConfig config = {}, TrajectoryFollowOptions options = {}, bool async = false,
        std::vector<Pose> waypoints = {});
    /// @param trajectory Timed field poses and velocities, such as GuanPlanner's trajectory() export. Headings are degrees CCW from +x.
    /// @param config RAMSETE gain b in inverse square inches and dimensionless damping ratio zeta.
    /// @param options Control period, timeout, speed scale, endpoint tolerances and optional cancellation callback.
    /// @param async True to return Running once accepted. False to wait for the final FollowResult.
    motion::FollowResult ramsete(const motion::Trajectory& trajectory,
                                 motion::RamseteConfig config = {},
                                 TrajectoryFollowOptions options = {}, bool async = false);
    /// @param trajectory Timed field poses and velocities, such as GuanPlanner's trajectory() export. Headings are degrees CCW from +x.
    /// @param config LTV-LQR state tolerances (in, in, deg) and input tolerances (in/s, deg/s).
    /// @param options Control period, timeout, speed scale, endpoint tolerances and optional cancellation callback.
    /// @param async True to return Running once accepted. False to wait for the final FollowResult.
    motion::FollowResult ltv(const motion::Trajectory& trajectory,
                             motion::LtvConfig config = {},
                             TrajectoryFollowOptions options = {}, bool async = false);
    // Sample-only exports use the same LTV controller and private executor.
    /// @param trajectory Borrowed timed LQR samples, copied before following.
    /// @param config LTV-LQR state tolerances (in, in, deg) and input tolerances (in/s, deg/s).
    /// @param options Track width, wheel-speed limit, control period, timeout and endpoint tolerances.
    /// @param cancel Optional callback that returns true to stop following.
    /// @param async True to return Running once accepted. False to wait for the final FollowResult.
    motion::FollowResult ltv(motion::LqrTrajectory trajectory, motion::LtvConfig config,
                             const motion::FollowOptions& options,
                             motion::CancelRequested cancel = {}, bool async = false);
    // Snapshot of the latest trajectory outcome; read after waitUntilDone()
    // when an asynchronous follow was started.
    motion::FollowResult trajectoryResult();
    motion::TrajectoryDriveLimits driveLimits() const { return motors_.limits(); }
    motion::DriveLimits driveLimitsSI() const { return motors_.limitsSI(); }
    Owner owner();

    void waitUntil(double distance);
    bool waitUntilWithin(Pose target, double distance);
    void waitUntilDone();
    bool isInMotion();
    void cancelMotion();       // Cancels the active motion; queued work is retained.
    void cancelAllMotions();   // Cancels the active motion and clears the queue.

private:
    using Motion = std::function<motion::FollowResult(std::uint32_t)>;
    struct MotionTicket {
        Motion run;
        Owner owner;
        motion::FollowResult result;
        double progressIn = 0;
        std::atomic<bool> done{false};
    };

    struct DistancePacket {
        std::uint32_t sdkStamp;
        std::uint32_t firstSeenMs;
        bool pending;
    };
    struct DistanceBinding {
        pros::Distance* sensor;
        state::SensorMount mount;
        std::uint32_t lastReadMs = 0;
        std::optional<DistancePacket> packet;
        std::uint32_t lastPacketCheckMs = 0;
    };

    motion::MotorDrive motors_;
    GuanTrainConfig config_;
    std::optional<state::ProsOdometryConfig> odometryConfig_;
    state::Ekf ekf_;
    state::DistanceResetConfig distanceReset_;
    state::DistanceFusionConfig distanceFusion_;

    // Acquire controlMutex_ before localizationMutex_ when both are needed.
    pros::Mutex localizationMutex_;
    std::optional<state::ProsOdometry> odometry_;
    std::vector<DistanceBinding> distances_;
    std::vector<state::Wall> walls_;
    motion::Pose startPose_{0, 0, math::pi / 2};
    state::Vector controlOffset_{};
    std::uint32_t correctionMs_ = 0;
    bool localizationInitialized_ = false;
    bool localizationReady_ = false;

    pros::Mutex controlMutex_;
    std::deque<std::shared_ptr<MotionTicket>> queue_;
    std::shared_ptr<MotionTicket> active_;
    motion::FollowResult trajectoryResult_;
    Owner owner_ = Owner::Idle;
    std::uint32_t generation_ = 0;
    std::unique_ptr<pros::Task> localizationTask_;
    std::unique_ptr<pros::Task> motionTask_;
    std::atomic<bool> shutdown_{false};

    void stopLocked(bool clearQueue = true);
    void motionLoop();
    motion::FollowResult submit(Motion motion, Owner owner, bool async);
    bool ownsMotion(std::uint32_t token);
    motion::FollowStatus writeMotionVoltage(std::uint32_t token, double left, double right, double progress);
    void driveJoystick(double left, double right);
    motion::FollowResult runPointMove(double x, double y, int timeout, MoveToPointParams params, std::uint32_t token);

    // The step returns wheel speeds in m/s, or nullopt when it has settled.
    using PoseStep = std::function<std::optional<motion::WheelVelocity>(
        const state::Estimate&, std::uint32_t, motion::FollowResult&)>;
    motion::FollowResult runPoseControl(int timeout, std::uint32_t token, const PoseStep& step);
    motion::FollowResult submitTurn(std::function<double(const motion::Pose&)> target,
                                   std::optional<DriveSide> pivot, int timeout, TurnParams params, bool async);
    motion::FollowResult runPositionMove(Pose target, std::optional<double> lead, int timeout,
                                        MoveToPointParams params, std::uint32_t token);

    template <class Path>
    motion::FollowResult executeTrajectory(const Path& trajectory,
        std::shared_ptr<motion::TrajectoryController> controller,
        TrajectoryFollowOptions options, bool async);
    motion::FollowResult runTrajectory(const std::vector<Pose>& targets,
        std::shared_ptr<motion::TrajectoryController> controller,
        TrajectoryFollowOptions options, std::uint32_t token);
    motion::FollowResult runTrajectory(const motion::Trajectory& trajectory,
        std::shared_ptr<motion::TrajectoryController> controller,
        TrajectoryFollowOptions options, std::uint32_t token);

    void localizationLoop();
    void fuseDistancesLocked(std::uint32_t now);
    bool resetEstimateLocked(motion::Pose pose, const state::Covariance* covariance = nullptr);
    bool estimateReadyLocked() const;
    std::optional<state::Estimate> controlEstimateSI();
    state::Vector controlMean(const state::Estimate& estimate) const;
};

} // namespace guantrain
