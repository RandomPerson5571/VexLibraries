#include "guantrain/chassis/localization/ekf.hpp"
#include "guantrain/util/validation.hpp"
#include "guantrain/util/math.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace guantrain::state {
namespace {
using guantrain::math::wrapAngle;
std::int32_t elapsed(std::uint32_t a, std::uint32_t b) {
   return static_cast<std::int32_t>(a - b); // supports millis() rollover
}
bool optional(double value) { return std::isfinite(value) || std::isnan(value); }
Covariance identity() {
   Covariance result{};
   for (std::size_t i = 0; i < stateSize; ++i) result[i][i] = 1;
   return result;
}
Covariance sandwich(const Covariance& f, const Covariance& p) {
   Covariance fp{}, result{};
   for (std::size_t i = 0; i < stateSize; ++i)
      for (std::size_t j = 0; j < stateSize; ++j)
         for (std::size_t k = 0; k < stateSize; ++k) fp[i][j] += f[i][k] * p[k][j];
   for (std::size_t i = 0; i < stateSize; ++i)
      for (std::size_t j = 0; j < stateSize; ++j)
         for (std::size_t k = 0; k < stateSize; ++k) result[i][j] += fp[i][k] * f[j][k];
   return result;
}
void outer(Covariance& p, const Vector& g, double variance) {
   for (std::size_t i = 0; i < stateSize; ++i)
      for (std::size_t j = 0; j < stateSize; ++j) p[i][j] += g[i] * variance * g[j];
}
void symmetrize(Covariance& p) {
   for (std::size_t i = 0; i < stateSize; ++i) {
      p[i][i] = std::max(1e-12, p[i][i]);
      for (std::size_t j = 0; j < i; ++j) p[i][j] = p[j][i] = (p[i][j] + p[j][i]) * 0.5;
   }
}
bool validCovariance(const Covariance& p) {
   Covariance l{};
   for (std::size_t i = 0; i < stateSize; ++i) {
      if (!guantrain::allFinite(p[i])) return false;
      for (std::size_t j = 0; j <= i; ++j) {
         if (std::abs(p[i][j] - p[j][i]) > 1e-10) return false;
         double value = p[i][j];
         for (std::size_t k = 0; k < j; ++k) value -= l[i][k] * l[j][k];
         if (i == j) {
            if (value <= 0) return false;
            l[i][j] = std::sqrt(value);
         } else l[i][j] = value / l[j][j];
      }
   }
   return true;
}

// C = Cov(prior state error, measurement noise). Using C prevents counting
// the gyro-rate and orientation outputs as independent IMU evidence.
bool scalarUpdate(Estimate& e, const Vector& h, double residual, double r,
                  double gate, const Vector& c, Innovation& diagnostic, bool holdHeading = false) {
   Vector ph{}, gain{};
   double s = r;
   for (std::size_t i = 0; i < stateSize; ++i) {
      for (std::size_t j = 0; j < stateSize; ++j) ph[i] += e.covariance[i][j] * h[j];
      s += h[i] * (ph[i] + 2 * c[i]);
   }
   if (!std::isfinite(s) || s <= 1e-12) return false;
   const double nis = residual * residual / s;
   for (std::size_t i = 0; i < stateSize; ++i) gain[i] = (ph[i] + c[i]) / s;
   if (holdHeading) gain[Heading] = 0;
   diagnostic.timestampMs = e.timestampMs;
   diagnostic.residual = residual;
   diagnostic.variance = s;
   diagnostic.nis = nis;
   diagnostic.gain = gain;
   if (!std::isfinite(nis) || nis >= gate) return false;
   Covariance a = identity();
   for (std::size_t i = 0; i < stateSize; ++i) {
      for (std::size_t j = 0; j < stateSize; ++j) a[i][j] -= gain[i] * h[j];
   }
   Covariance p = sandwich(a, e.covariance);
   Vector ac{};
   for (std::size_t i = 0; i < stateSize; ++i)
      for (std::size_t j = 0; j < stateSize; ++j) ac[i] += a[i][j] * c[j];
   outer(p, gain, r);
   for (std::size_t i = 0; i < stateSize; ++i) {
      e.mean[i] += gain[i] * residual;
      for (std::size_t j = 0; j < stateSize; ++j)
         p[i][j] -= ac[i] * gain[j] + gain[i] * ac[j];
   }
   e.mean[Heading] = wrapAngle(e.mean[Heading]);
   symmetrize(p);
   e.covariance = p;
   diagnostic.accepted = true;
   return true;
}

// Exact planar exponential with small-angle limits, including derivatives.
struct Twist { double a, b, da, db; };
Twist twist(double t) {
   if (std::abs(t) < 1e-4) {
      const double t2 = t * t;
      return {guantrain::math::sinc(t), t / 2 - t * t2 / 24,
              -t / 3 + t * t2 / 30, 0.5 - t2 / 8 + t2 * t2 / 144};
   }
   return {guantrain::math::sinc(t), (1 - std::cos(t)) / t,
           (t * std::cos(t) - std::sin(t)) / (t * t),
           (t * std::sin(t) - 1 + std::cos(t)) / (t * t)};
}
} // namespace

Ekf::Ekf(EkfConfig config) : config_(config) {
   innovations_.reserve(128);
   const double positive[] = {config.forwardNoise, config.lateralNoise, config.gyroNoise,
      config.modelPositionNoise, config.headingStd, config.headingNisLimit,
      config.motorSlipVelocity, config.wheelSlipRate,
      config.lateralSlipVelocity, config.unusualAcceleration, config.unusualAngularRate,
      config.maxSpeed, config.maxAngularRate, config.maxStepSeconds};
   if (!guantrain::allPositiveFinite(positive))
      throw std::invalid_argument("EKF noise/limits must be positive");
   if (!std::isfinite(config.imuCorrelation) || std::abs(config.imuCorrelation) >= 1 ||
       !std::isfinite(config.slipNoiseMultiplier) || config.slipNoiseMultiplier < 1)
      throw std::invalid_argument("Invalid EKF configuration");
   for (double value : {config.forwardTravelStdRatio, config.lateralTravelStdRatio,
                        config.turnPositionStdPerRad})
      if (!std::isfinite(value) || value < 0)
         throw std::invalid_argument("Invalid EKF motion noise");
}

Covariance Ekf::diagonalCovariance(const Vector& variances) {
   Covariance p{};
   for (std::size_t i = 0; i < stateSize; ++i) p[i][i] = variances[i];
   return p;
}
bool Ekf::reset(const Vector& mean, const Covariance& covariance, std::uint32_t timestampMs) {
   if (!guantrain::allFinite(mean) || !validCovariance(covariance)) return false;
   current_ = {mean, covariance, timestampMs, false};
   current_.mean[Heading] = wrapAngle(mean[Heading]);
   podWall_ = {};
   recovery_.clear();
   history_.clear();
   history_.push_back({current_, {}, {}, {}});
   innovations_.clear();
   ++diagnosticEpoch_;
   initialized_ = true;
   return true;
}
void Ekf::propagate(Estimate& e, const OdometrySample& input, Innovation& diagnostic) const {
   const double dt = elapsed(input.timestampMs, e.timestampMs) * 0.001;
   const double yaw = input.gyroRate * dt;
   const double forward = input.forwardDelta + input.forwardOffsetY * yaw;
   const bool lateralPresent = std::isfinite(input.lateralDelta);
   const double lateral = lateralPresent ? input.lateralDelta - input.lateralOffsetX * yaw : 0;
   const double v = forward / dt, omega = yaw / dt;
   bool slip = std::abs(v - e.measuredForwardMps) / dt > config_.unusualAcceleration ||
               std::abs(omega) > config_.unusualAngularRate ||
               std::abs(lateral / dt) > config_.lateralSlipVelocity;
   if (std::isfinite(input.motorForwardVelocity))
      slip |= std::abs(input.motorForwardVelocity - v) > config_.motorSlipVelocity;
   if (std::isfinite(input.motorAngularVelocity))
      slip |= std::abs(input.motorAngularVelocity - omega) > config_.wheelSlipRate;
   if (std::isfinite(input.wheelYawDelta))
      slip |= std::abs(input.wheelYawDelta / dt - omega) > config_.wheelSlipRate;
   const double noiseScale = slip ? config_.slipNoiseMultiplier : 1;
   const Twist t = twist(yaw);
   const double c = std::cos(e.mean[Heading]), s = std::sin(e.mean[Heading]);
   const double lx = t.a * forward - t.b * lateral;
   const double ly = t.b * forward + t.a * lateral;
   const double dx = c * lx - s * ly, dy = s * lx + c * ly;
   const double fl = input.forwardOffsetY, ll = lateralPresent ? -input.lateralOffsetX : 0;
   const double dlx = t.da * forward + t.a * fl - t.db * lateral - t.b * ll;
   const double dly = t.db * forward + t.b * fl + t.da * lateral + t.a * ll;
   const double gx = c * dlx - s * dly, gy = s * dlx + c * dly;
   Covariance f = identity();
   f[X][Heading] = -dy;
   f[Y][Heading] = dx;
   e.covariance = sandwich(f, e.covariance);
   const Vector gf{c * t.a - s * t.b, s * t.a + c * t.b, 0};
   const Vector gl{-c * t.b - s * t.a, -s * t.b + c * t.a, 0};
   const Vector gg{gx, gy, 1};
   const double gyroVariance = config_.gyroNoise * dt * noiseScale;
   for (std::size_t i = 0; i < input.podToBody.size(); ++i) {
      const auto& axis = input.podToBody[i];
      const Vector g{gf[X] * axis[0] + gl[X] * axis[1],
                     gf[Y] * axis[0] + gl[Y] * axis[1], 0};
      const double noise = i == 2 ? config_.lateralNoise : config_.forwardNoise;
      outer(e.covariance, g, noise * dt * noiseScale);
   }
   outer(e.covariance, gg, gyroVariance);
   const double midHeading = e.mean[Heading] + yaw / 2;
   const double cm = std::cos(midHeading), sm = std::sin(midHeading);
   const double travel = std::hypot(forward, lateral);
   const double forwardStd = config_.forwardTravelStdRatio * travel;
   const double lateralStd = config_.lateralTravelStdRatio * travel;
   outer(e.covariance, {cm, sm, 0}, forwardStd * forwardStd);
   outer(e.covariance, {-sm, cm, 0}, lateralStd * lateralStd);
   const double turnStd = config_.turnPositionStdPerRad * yaw;
   const double positionVariance = config_.modelPositionNoise * dt * noiseScale + turnStd * turnStd;
   e.covariance[X][X] += positionVariance;
   e.covariance[Y][Y] += positionVariance;
   e.mean[X] += dx;
   e.mean[Y] += dy;
   e.mean[Heading] = wrapAngle(e.mean[Heading] + yaw);
   e.measuredForwardMps = v;
   e.measuredYawRadps = omega;
   e.measuredLateralMps = lateral / dt;
   e.timestampMs = input.timestampMs;
   e.slipping = slip;
   Vector headingCorrelation{};
   const double crossNoise = config_.imuCorrelation * std::sqrt(gyroVariance) * config_.headingStd;
   for (std::size_t i = 0; i < stateSize; ++i) headingCorrelation[i] = -gg[i] * crossNoise;
   if (std::isfinite(input.imuHeading)) {
      Vector h{};
      h[Heading] = 1;
      // The state prediction uses the noisy measured gyro as a control: its
      // error relative to true motion has the opposite sign to sensor noise.
      scalarUpdate(e, h, wrapAngle(input.imuHeading - e.mean[Heading]),
                   config_.headingStd * config_.headingStd,
                   config_.headingNisLimit, headingCorrelation, diagnostic);
   }
   symmetrize(e.covariance);
}

bool Ekf::predict(const OdometrySample& sample) {
   const double dt = elapsed(sample.timestampMs, current_.timestampMs) * 0.001;
   if (!initialized_ || dt <= 0 || dt > config_.maxStepSeconds ||
       !std::isfinite(sample.forwardDelta) || !std::isfinite(sample.forwardOffsetY) ||
       !std::isfinite(sample.lateralOffsetX) || !std::isfinite(sample.gyroRate) ||
       !optional(sample.lateralDelta) || !optional(sample.imuHeading) ||
       !optional(sample.wheelYawDelta) || !optional(sample.motorForwardVelocity) ||
       !optional(sample.motorAngularVelocity)) return false;
   for (const auto& sensitivity : sample.podToBody)
      if (!guantrain::allFinite(sensitivity)) return false;
   const double omega = sample.gyroRate;
   const double forward = sample.forwardDelta / dt + sample.forwardOffsetY * omega;
   const double lateral = std::isfinite(sample.lateralDelta)
       ? sample.lateralDelta / dt - sample.lateralOffsetX * omega : 0;
   if (std::hypot(forward, lateral) > config_.maxSpeed ||
       std::abs(omega) > config_.maxAngularRate ||
       (std::isfinite(sample.wheelYawDelta) &&
        std::abs(sample.wheelYawDelta / dt) > config_.maxAngularRate)) return false;
   Estimate next = current_;
   Innovation diagnostic;
   propagate(next, sample, diagnostic);
   if (!guantrain::allFinite(next.mean) || !validCovariance(next.covariance)) {
      diagnostic.accepted = false;
      recordInnovation(diagnostic, current_);
      return false;
   }
   current_ = next;
   if (!stationaryForRecovery(next)) recovery_.clear();
   while (!history_.empty() && sample.timestampMs - history_.front().prior.timestampMs > distanceHistoryMs)
      history_.pop_front();
   history_.push_back({next, sample, recovery_, {}});
   recordInnovation(diagnostic, current_);
   return true;
}

bool Ekf::updateDistance(const std::vector<Wall>& walls, SensorMount mount, double range,
                         int confidence, const DistanceFusionConfig& config, unsigned sensorPort) {
   return updateDistanceAt(current_.timestampMs, walls, mount, range, confidence, config, sensorPort)
          == DistanceResult::accepted;
}

DistanceResult Ekf::updateDistanceAt(std::uint32_t measurementMs, const std::vector<Wall>& walls,
                                     SensorMount mount, double range, int confidence,
                                     const DistanceFusionConfig& config, unsigned sensorPort) {
   if (!config.enabled || !validDistanceFusionConfig(config) || walls.empty() || walls.size() > 64 ||
       !std::isfinite(mount.x) || !std::isfinite(mount.y) || !std::isfinite(mount.yaw))
      return DistanceResult::invalidConfig;
   for (const auto& w : walls)
      if (!std::isfinite(w.x1) || !std::isfinite(w.x2) || !std::isfinite(w.y1) || !std::isfinite(w.y2) ||
          std::hypot(w.x2 - w.x1, w.y2 - w.y1) < 1e-6) return DistanceResult::invalidConfig;
   const auto sampleValidity = validateDistanceSample(range, confidence, config.measurement);
   if (!config.recoveryRejects && sampleValidity != DistanceResult::accepted) return sampleValidity;
   if (history_.empty() || elapsed(measurementMs, history_.front().prior.timestampMs) < 0 ||
       elapsed(current_.timestampMs, measurementMs) < 0) return DistanceResult::history;

   std::size_t index = history_.size() - 1;
   auto offset = [&](std::size_t i) { return std::abs(elapsed(history_[i].prior.timestampMs, measurementMs)); };
   while (index > 0 && offset(index - 1) <= offset(index)) --index;
   // A missing odometry interval must not silently move a reading tens of ms.
   if (offset(index) > 10) return DistanceResult::history;
   auto& frame = history_[index];
   if (frame.readings.size() >= 32) return DistanceResult::capacity;
   const auto offsetMs = elapsed(measurementMs, frame.prior.timestampMs);
   const auto reading = std::make_shared<WallReading>(
      WallReading{walls, mount, range, confidence, config, sensorPort, offsetMs});
   const auto insertion = std::upper_bound(frame.readings.begin(), frame.readings.end(), reading,
      [](const Reading& a, const Reading& b) {
         if (a->offsetMs != b->offsetMs) return a->offsetMs < b->offsetMs;
         return a->port < b->port;
      });

   Estimate at = frame.prior;
   Recovery recovery = frame.recoveryPrior;
   auto replayWalls = [&](auto first, auto last) {
      for (; first != last; ++first) {
         Innovation ignored, paired;
         if (applyWall(at, recovery, *first, ignored, paired) == DistanceResult::covariance) return false;
      }
      return true;
   };
   if (!replayWalls(frame.readings.begin(), insertion)) return DistanceResult::covariance;
   Innovation diagnostic, paired;
   const auto before = at;
   auto recordPodComparison = [&] {
      if (sampleValidity != DistanceResult::accepted) return;
      if (auto comparison = comparePod(measurementMs, *reading, before)) recordInnovation(*comparison, before);
   };
   const auto result = applyWall(at, recovery, reading, diagnostic, paired);
   if (result == DistanceResult::covariance) return result;
   // Fixed gates need no replay unless this sample can break a recovery streak.
   if (!config.recoveryRejects && result != DistanceResult::accepted &&
       result != DistanceResult::geometry && result != DistanceResult::residual &&
       result != DistanceResult::wallChanged && result != DistanceResult::nis) {
      recordPodComparison();
      return result;
   }

   // Commit only after every later prediction and wall update has succeeded.
   // A replayed gate rejection is valid and leaves that prediction in place.
   const Estimate measured = at;
   struct Prior { Estimate estimate; Recovery recovery; };
   std::vector<Prior> revisedPriors;
   if (!replayWalls(insertion, frame.readings.end())) return DistanceResult::covariance;
   revisedPriors.reserve(history_.size() - index - 1);
   for (std::size_t i = index + 1; i < history_.size(); ++i) {
      Innovation ignored;
      propagate(at, history_[i].motion, ignored);
      if (!guantrain::allFinite(at.mean) || !validCovariance(at.covariance)) return DistanceResult::covariance;
      if (!stationaryForRecovery(at)) recovery.clear();
      revisedPriors.push_back({at, recovery});
      if (!replayWalls(history_[i].readings.begin(), history_[i].readings.end()))
         return DistanceResult::covariance;
   }
   frame.readings.insert(insertion, reading);
   for (std::size_t i = 0; i < revisedPriors.size(); ++i) {
      history_[index + 1 + i].prior = revisedPriors[i].estimate;
      history_[index + 1 + i].recoveryPrior = std::move(revisedPriors[i].recovery);
   }
   current_ = at;
   recovery_ = std::move(recovery);
   recordPodComparison();
   recordInnovation(paired, measured);
   recordInnovation(diagnostic, measured);
   return result;
}

DistanceResult Ekf::correctDistance(Estimate& at, const Vector& h, double residual, double variance,
                                    double nisLimit, Innovation& diagnostic) {
   Estimate next = at;
   if (!scalarUpdate(next, h, residual, variance, nisLimit, {}, diagnostic, true))
      return std::isfinite(diagnostic.nis) && diagnostic.nis >= nisLimit
         ? DistanceResult::nis : DistanceResult::covariance;
   if (!guantrain::allFinite(next.mean) || !validCovariance(next.covariance)) {
      diagnostic.accepted = false;
      return DistanceResult::covariance;
   }
   at = next;
   return DistanceResult::accepted;
}

void Ekf::recordInnovation(Innovation value, const Estimate& at) {
   if (!(value.variance > 0) || !std::isfinite(value.nis)) return;
   value.sequence = diagnosticSequence_++;
   value.epoch = diagnosticEpoch_;
   if (innovations_.size() == 128) { ++diagnosticDrops_; return; }
   value.pose = at.mean;
   innovations_.push_back(value);
}
std::vector<Innovation> Ekf::takeInnovations() {
   auto result = innovations_;
   innovations_.clear();
   return result;
}

} // namespace guantrain::state
