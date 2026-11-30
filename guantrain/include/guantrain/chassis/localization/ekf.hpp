#pragma once

// Hardware-independent three-state planar pose estimator.

#include <array>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <vector>
#include "guantrain/chassis/localization/distanceFusion.hpp"

namespace guantrain::state {

// SI units throughout; world +x at theta=0, +y to the left, CCW positive.
constexpr std::size_t stateSize = 3;
// Indices are shared by mean vectors and covariance rows/columns. Position is
// meters, heading radians.
enum StateIndex : std::size_t { X, Y, Heading };
using Vector = std::array<double, stateSize>;
std::optional<wall_reset::CoordinateEstimate> wallPositionFromRange(
    const std::vector<Wall>& walls, SensorMount mount, const Vector& pose,
    double range, const DistanceMeasurementConfig& limits);
using Covariance = std::array<Vector, stateSize>;
// Optional measurements use NaN to distinguish missing data from a real zero.
constexpr double unavailable = std::numeric_limits<double>::quiet_NaN();

// Pre-gate scalar measurement diagnostic. Gain is the candidate K, even on rejection.
struct Innovation {
   std::uint32_t timestampMs = 0, sequence = 0, epoch = 0;
   unsigned source = 0; // 0 heading, 2+ smart-port distance
   double residual = 0, variance = 0, nis = 0;
   Vector gain{};
   bool accepted = false;
   std::array<double, 3> pose{}; // committed x, y, heading at this estimator step
};

// Copyable snapshot at timestampMs. Covariance entries use the product of the
// corresponding state units; slipping reports the estimator motion checks.
struct Estimate {
   Vector mean{};
   Covariance covariance{};
   std::uint32_t timestampMs = 0;
   bool slipping = false;
   // Latest odometry interval measurements for gating and drive telemetry.
   double measuredForwardMps = 0, measuredYawRadps = 0, measuredLateralMps = 0;
};

// Process/measurement tuning and plausibility gates. Limits reject impossible
// samples; noise values describe uncertainty rather than motor output caps.
struct EkfConfig {
   // Continuous noise densities: displacement m^2/s, gyro rad^2/s. Tune these from logged residuals on the robot.
   double forwardNoise = 0.0004;
   double lateralNoise = 0.0016;
   double gyroNoise = 0.0004;
   double modelPositionNoise = 0.000025;
   double headingStd = 0.035;
   // Covariance between interval gyro-angle error and IMU heading error,
   // specified as a correlation coefficient. Includes the sign in the update.
   double imuCorrelation = 0.5;
   double headingNisLimit = 9.0;
   double slipNoiseMultiplier = 12.0;
   double motorSlipVelocity = 0.25;
   double wheelSlipRate = 0.5;
   double lateralSlipVelocity = 0.2;
   double unusualAcceleration = 8.0;
   double unusualAngularRate = 5.0;
   double maxSpeed = 5.0; // hard body translation limit, m/s; tune to hardware
   double maxAngularRate = 20.0; // hard rotation limit, rad/s
   double maxStepSeconds = 0.25;
   double forwardTravelStdRatio = 0, lateralTravelStdRatio = 0;
   double turnPositionStdPerRad = 0; // Isotropic position stddev per radian of step yaw.
};

// One accepted interval of sensor motion. All deltas and offsets are SI;
// absent optional wheel or motor measurements retain the unavailable sentinel.
struct OdometrySample {
   std::uint32_t timestampMs = 0; // end of this interval, on the same clock as reset
   // Pod increments projected onto the body axes before gyro compensation.
   double forwardDelta = 0;
   double forwardOffsetY = 0; // add forwardOffsetY * yaw to forwardDelta
   double lateralDelta = unavailable;
   double lateralOffsetX = 0; // subtract lateralOffsetX * yaw from lateralDelta
   double gyroRate = 0; // rad/s, CCW; raw rate including bias
   double imuHeading = unavailable; // rad, aligned to the world frame
   double wheelYawDelta = unavailable; // independent forward pair; slip detection
   double motorForwardVelocity = unavailable; // m/s; feedback/slip only
   double motorAngularVelocity = unavailable; // rad/s; feedback/slip only
   // Body (forward, left) sensitivity to primary, secondary and lateral travel.
   // The third input models unobserved lateral travel on a forward-only setup.
   std::array<std::array<double, 2>, 3> podToBody{{{1, 0}, {0, 0}, {0, 1}}};
};

// Single-owner estimator: serialize calls, and copy estimate() under your task
// mutex when sharing it.
class Ekf {
public:
   explicit Ekf(EkfConfig config = {});
   // Establishes a finite initial state, covariance and clock baseline. Returns
   // false on invalid input rather than accepting an unusable estimator state.
   bool reset(const Vector& mean, const Covariance& covariance, std::uint32_t timestampMs);
   // Advances from the previous accepted timestamp using wheel/IMU data.
   // Callers must serialize prediction, correction and reset operations.
   bool predict(const OdometrySample& sample);
   // Current-time range in meters; world/body geometry is SI, CCW from +x.
   // Recovery can widen position uncertainty after repeated NIS rejections.
   bool updateDistance(const std::vector<Wall>& walls, SensorMount mount, double range,
                       int confidence, const DistanceFusionConfig& config = {}, unsigned sensorPort = 0);
   // Measurement time is on the prediction clock. Replay uses the nearest retained step.
   DistanceResult updateDistanceAt(std::uint32_t measurementMs, const std::vector<Wall>& walls,
                                   SensorMount mount, double range, int confidence,
                                   const DistanceFusionConfig& config, unsigned sensorPort = 0);
   std::vector<Innovation> takeInnovations();
   std::uint32_t diagnosticDrops() const { return diagnosticDrops_; }
   Estimate estimate() const { return current_; }
   const EkfConfig& config() const { return config_; }
   // Input entries are variances (squared units), not standard deviations.
   // Off-diagonal correlations are initialized to zero.
   static Covariance diagonalCovariance(const Vector& variances);

private:
   EkfConfig config_;
   Estimate current_{};
   struct WallReading {
      std::vector<Wall> walls;
      SensorMount mount;
      double range;
      int confidence;
      DistanceFusionConfig config;
      unsigned port;
      std::int32_t offsetMs; // Measurement time relative to the nearest prediction.
   };
   struct WallMeasurement {
      Wall wall{};
      Vector jacobian{};
      double residual = 0, variance = 0;
   };
   using Reading = std::shared_ptr<const WallReading>;
   struct RejectedReading {
      Reading reading;
      Wall wall;
      double residual;
      std::uint32_t stamp;
      unsigned count;
   };
   using Recovery = std::vector<RejectedReading>;
   struct Frame {
      Estimate prior; // Includes the IMU update, before wall readings at this step.
      OdometrySample motion;
      Recovery recoveryPrior;
      std::vector<Reading> readings;
   };
   std::deque<Frame> history_; // Strictly increasing millisecond steps within distanceHistoryMs.
   Recovery recovery_;
   class PodWallComparison {
   public:
      struct Endpoint {
         std::uint32_t stamp;
         Wall wall;
         double range, variance;
      };
      std::optional<Innovation> observe(unsigned port, std::optional<Endpoint> endpoint, double direction,
                                        const std::deque<Frame>& intervals, const EkfConfig& noise);
   private:
      std::array<std::optional<Endpoint>, 22> baselines_{};
   };
   PodWallComparison podWall_;
   std::optional<Innovation> comparePod(std::uint32_t stamp, const WallReading& reading, const Estimate& at);
   bool initialized_ = false;
   std::vector<Innovation> innovations_;
   std::uint32_t diagnosticSequence_ = 0, diagnosticEpoch_ = 0, diagnosticDrops_ = 0;
   void recordInnovation(Innovation value, const Estimate& at);
   void propagate(Estimate& estimate, const OdometrySample& sample, Innovation& diagnostic) const;
   static bool stationaryForRecovery(const Estimate& at);
   static DistanceResult validateDistanceSample(double range, int confidence, const DistanceMeasurementConfig& limits);
   static DistanceResult modelWall(const Estimate& at, const WallReading& reading, WallMeasurement& model);
   static DistanceResult applyWall(Estimate& at, Recovery& recovery, const Reading& reading,
                                   Innovation& diagnostic, Innovation& paired);
   static DistanceResult correctDistance(Estimate& at, const Vector& jacobian, double residual,
                                         double variance, double nisLimit, Innovation& diagnostic);
};

} // namespace guantrain::state
