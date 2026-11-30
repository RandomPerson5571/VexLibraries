#include "guantrain/chassis/localization/ekf.hpp"
#include <cassert>
#include <cmath>

using namespace guantrain::state;

namespace {
const std::vector<Wall> walls{{1, -2, 1, 2}, {-2, 1, 1, 1}};
const Covariance covariance = Ekf::diagonalCovariance({.01, .01, .01});

DistanceFusionConfig fusion() {
    DistanceFusionConfig config;
    config.enabled = true;
    config.maxSpeed = 5;
    config.maxAngularRate = 3.14;
    config.timingStdMs = 10;
    return config;
}

void step(Ekf& filter, std::uint32_t time, double speed, double rate = 0) {
    OdometrySample motion;
    const double dt = (time - filter.estimate().timestampMs) * .001;
    motion.timestampMs = time;
    motion.forwardDelta = speed * dt;
    motion.gyroRate = rate;
    motion.imuHeading = filter.estimate().mean[Heading] + rate * dt;
    assert(filter.predict(motion));
}

void straightApproach(double speed) {
    Ekf timed;
    assert(timed.reset({}, covariance, 0));
    for (unsigned t = 10; t <= 100; t += 10) step(timed, t, speed);
    const double rangeAt100 = 1 - speed * .100;
    Ekf reference = timed;
    assert(reference.updateDistance(walls, {}, rangeAt100, 63, fusion()));
    for (unsigned t : {110, 120, 130, 133}) {
        step(timed, t, speed);
        step(reference, t, speed);
    }
    Ekf uncompensated = timed;
    timed.takeInnovations();
    assert(timed.updateDistanceAt(100, walls, {}, rangeAt100, 63, fusion()) == DistanceResult::accepted);
    const auto rows = timed.takeInnovations();
    assert(rows.size() == 1 && rows[0].timestampMs == 100 && std::abs(rows[0].residual) < 1e-10);
    assert(timed.estimate().mean == reference.estimate().mean);
    assert(timed.estimate().covariance == reference.estimate().covariance);
    assert(uncompensated.updateDistance(walls, {}, rangeAt100, 63, fusion()));
    assert(std::abs(uncompensated.takeInnovations().back().residual - speed * .033) < 1e-10);
}

void outOfOrderAcrossRollover() {
    constexpr auto start = UINT32_MAX - 27;
    Ekf onTime, delayed;
    assert(onTime.reset({}, covariance, start) && delayed.reset({}, covariance, start));
    for (unsigned t = 10; t <= 80; t += 10) {
        OdometrySample motion;
        motion.timestampMs = start + t;
        motion.forwardDelta = .004;
        motion.gyroRate = .7;
        motion.imuHeading = .0007 * t;
        assert(delayed.predict(motion) && onTime.predict(motion));
        if (t == 20) assert(onTime.updateDistance(walls, {}, .96, 63, fusion(), 15));
        if (t == 40) {
            for (auto* f : {&onTime, &delayed})
                assert(f->updateDistance(walls, {0, 0, 1.57}, .98, 63, fusion(), 17));
        }
    }
    delayed.takeInnovations();
    // 22 ms is nearest the 20 ms frame; use exact time for equality below.
    auto quantized = delayed;
    assert(quantized.updateDistanceAt(start + 22, walls, {}, .96, 63, fusion(), 15) == DistanceResult::accepted);
    assert(quantized.takeInnovations().back().timestampMs == start + 20);
    assert(delayed.updateDistanceAt(start + 20, walls, {}, .96, 63, fusion(), 15) == DistanceResult::accepted);
    assert(delayed.estimate().mean == onTime.estimate().mean);
    assert(delayed.estimate().covariance == onTime.estimate().covariance);
    const auto rows = delayed.takeInnovations();
    assert(rows.size() == 1 && rows[0].source == 17 && rows[0].timestampMs == start + 20);
    const auto before = delayed.estimate();
    assert(delayed.updateDistanceAt(start + 81, walls, {}, .96, 63, fusion()) == DistanceResult::history);
    assert(delayed.estimate().mean == before.mean && delayed.estimate().covariance == before.covariance);
    for (unsigned t = 90; t <= 190; t += 10) step(delayed, start + t, .4);
    assert(delayed.updateDistanceAt(start + 20, walls, {}, .96, 63, fusion()) == DistanceResult::history);
    assert(delayed.reset({}, covariance, start + 190));
    assert(delayed.updateDistanceAt(start + 180, walls, {}, .96, 63, fusion()) == DistanceResult::history);
}

void sameFrameOutOfOrder() {
    auto cfg = fusion();
    cfg.maxResidual = .045;
    Ekf ordered;
    assert(ordered.reset({}, covariance, 0));
    for (unsigned t = 10; t <= 60; t += 10) step(ordered, t, 0);
    Ekf reversed = ordered;
    assert(ordered.updateDistanceAt(19, walls, {}, .965, 63, cfg, 15) == DistanceResult::accepted);
    assert(ordered.updateDistanceAt(22, walls, {}, .942, 63, cfg, 16) == DistanceResult::accepted);
    // The first arrival fails the residual gate until the earlier correction is replayed.
    assert(reversed.updateDistanceAt(22, walls, {}, .942, 63, cfg, 16) == DistanceResult::residual);
    assert(reversed.updateDistanceAt(19, walls, {}, .965, 63, cfg, 15) == DistanceResult::accepted);
    assert(reversed.estimate().mean == ordered.estimate().mean);
    assert(reversed.estimate().covariance == ordered.estimate().covariance);
}

void angularTimingNoise() {
    Ekf exact;
    assert(exact.reset({0,0,.70}, covariance, 0));
    step(exact, 10, 0, .5);
    const auto theta = exact.estimate().mean[Heading];
    const SensorMount mount{.1, .05, 0};
    const std::vector<Wall> wall{{1,-3,1,3}};
    const double sec = 1 / std::cos(theta);
    const double range = sec - mount.x + mount.y * std::tan(theta);
    const double drdt = .5 * (sec * std::tan(theta) + mount.y * sec * sec);
    Ekf jitter = exact;
    const auto cfg = fusion();
    auto noJitter = cfg;
    noJitter.timingStdMs = 0;
    assert(exact.updateDistance(wall, mount, range, 63, noJitter));
    assert(jitter.updateDistance(wall, mount, range, 63, cfg));
    const double extra = jitter.takeInnovations().back().variance - exact.takeInnovations().back().variance;
    assert(std::abs(extra - std::pow(.010 * drdt, 2)) < 1e-9);
}

void timingNoiseAndGates() {
    Ekf f;
    assert(f.reset({}, covariance, 0));
    step(f, 10, 1);
    step(f, 20, 1);
    auto cfg = fusion();
    cfg.maxResidual = .1;
    assert(f.updateDistanceAt(10, walls, {}, .98, 63, cfg) == DistanceResult::slip);
    assert(f.updateDistanceAt(20, walls, {}, .98, 0, cfg) == DistanceResult::confidence);
    assert(f.updateDistanceAt(20, walls, {}, .80, 63, cfg) == DistanceResult::residual);
    auto strict = cfg;
    strict.nisLimit = .0001;
    assert(f.updateDistanceAt(20, walls, {}, .95, 63, strict) == DistanceResult::nis);
    auto narrow = cfg;
    narrow.timingStdMs = 0;
    Ekf noJitter = f;
    assert(noJitter.updateDistance(walls, {}, .98, 63, narrow));
    assert(f.updateDistance(walls, {}, .98, 63, cfg));
    const double delta = f.takeInnovations().back().variance - noJitter.takeInnovations().back().variance;
    assert(std::abs(delta - .0001) < 1e-10);
    step(f, 30, 1, 3.2);
    assert(f.updateDistanceAt(30, walls, {}, .97, 63, cfg) == DistanceResult::turnRate);
}

DistanceFusionConfig innovationFusion() {
    auto cfg = fusion();
    cfg.gateMotion = false;
    cfg.maxResidual = .1778;
    cfg.measurement.distanceStd = .00635;
    cfg.measurement.distanceRelativeStd = 0;
    cfg.measurement.minIncidenceCos = std::cos(.2617993877991494);
    cfg.recoveryRejects = 6;
    return cfg;
}

void adaptiveGateAndValidity() {
    const auto cfg = innovationFusion();
    EkfConfig noise;
    noise.forwardTravelStdRatio = .01;
    noise.lateralTravelStdRatio = .025;
    noise.turnPositionStdPerRad = .0381;
    const auto tight = Ekf::diagonalCovariance({.000004, .000004, .000004});
    Ekf turning(noise), still(noise);
    assert(turning.reset({0, 0, -.25}, tight, 0) && still.reset({}, tight, 0));
    step(still, 50, 0);
    step(turning, 50, 0, 5);
    assert(turning.estimate().covariance[X][X] > still.estimate().covariance[X][X]);
    assert(turning.estimate().covariance[Y][Y] > still.estimate().covariance[Y][Y]);
    auto exactTiming = cfg;
    exactTiming.timingStdMs = 0;
    const double range = .973;
    assert(still.updateDistanceAt(50, walls, {}, range, 63, exactTiming, 1) == DistanceResult::nis);
    assert(turning.updateDistanceAt(50, walls, {}, range, 63, exactTiming, 1) == DistanceResult::accepted);
    assert(turning.updateDistanceAt(50, walls, {}, .70, 63, cfg, 1) == DistanceResult::residual);

    Ekf slanted;
    assert(slanted.reset({0, 0, .78539816339745}, covariance, 0));
    assert(slanted.updateDistanceAt(0, walls, {}, 1.4, 63, cfg, 1) == DistanceResult::geometry);
    assert(slanted.reset({}, covariance, 0));
    const std::vector<Wall> blocked{{1,-2,1,2}, {.4,-.25,.4,.25,true}};
    assert(slanted.updateDistanceAt(0, blocked, {}, .40, 63, cfg, 1) == DistanceResult::geometry);

    assert(slanted.reset({0, 0, .12}, covariance, 0));
    assert(slanted.updateDistance(walls, {0, .1, 0}, .97, 63, cfg));
    assert(slanted.estimate().mean[Heading] == .12);
    assert(slanted.estimate().covariance[Heading][Heading] == covariance[Heading][Heading]);
}

void stationaryRecovery() {
    const auto cfg = innovationFusion();
    const auto tight = Ekf::diagonalCovariance({.000004, .000004, .000004});
    Ekf filter;
    assert(filter.reset({}, tight, 0));
    for (unsigned i = 1; i <= 12; ++i) {
        const auto stamp = i * 33;
        step(filter, stamp, 0);
        // A range failure resets the streak; recovery occurs on the sixth fresh NIS failure.
        const auto result = filter.updateDistanceAt(stamp, walls, {}, i == 6 ? 0 : .91, 63, cfg, 1);
        assert(result == (i == 6 ? DistanceResult::invalidRange :
                          i == 12 ? DistanceResult::accepted : DistanceResult::nis));
        if (i == 5)
            assert(filter.updateDistanceAt(stamp, walls, {}, .91, 63, cfg, 1) == DistanceResult::nis);
    }
    assert(filter.estimate().mean[X] > .07);

    Ekf moving;
    assert(moving.reset({}, tight, 0));
    for (unsigned i = 1; i <= 8; ++i) {
        const auto stamp = i * 33;
        step(moving, stamp, .3);
        const auto result = moving.updateDistanceAt(stamp, walls, {}, 1 - .3 * stamp * .001 - .09, 63, cfg, 1);
        assert(result == DistanceResult::nis);
    }
}

void orthogonalRecoveryReplays() {
    const auto cfg = innovationFusion();
    const auto tight = Ekf::diagonalCovariance({.000004, .000004, .000004});
    const SensorMount north{0, 0, 1.5707963267948966};
    Ekf ordered, delayed;
    assert(ordered.reset({}, tight, 0) && delayed.reset({}, tight, 0));
    for (unsigned t = 10; t <= 90; t += 10) {
        step(ordered, t, 0);
        step(delayed, t, 0);
    }
    auto update = [&](Ekf& filter, unsigned t, unsigned port) {
        return filter.updateDistanceAt(t, walls, port == 1 ? SensorMount{} : north, .85, 63, cfg, port);
    };
    assert(update(ordered, 20, 1) == DistanceResult::nis);
    assert(update(ordered, 20, 2) == DistanceResult::nis);
    assert(update(ordered, 53, 1) == DistanceResult::nis);
    assert(update(ordered, 53, 2) == DistanceResult::accepted);
    assert(update(delayed, 20, 2) == DistanceResult::nis);
    assert(update(delayed, 53, 1) == DistanceResult::nis);
    assert(update(delayed, 53, 2) == DistanceResult::nis);
    assert(update(delayed, 20, 1) == DistanceResult::nis);
    assert(ordered.estimate().mean[X] > .14 && ordered.estimate().mean[Y] > .14);
    assert(ordered.estimate().mean == delayed.estimate().mean);
    assert(ordered.estimate().covariance == delayed.estimate().covariance);
    const auto rows = ordered.takeInnovations();
    assert(rows[rows.size() - 2].source == 3 && rows[rows.size() - 2].accepted);
    assert(rows.back().source == 4 && rows.back().accepted);
}
}

int main() {
    for (double range : {.200, .201, .300, .400}) {
        Ekf filter;
        assert(filter.reset({1 - range, 0, 0}, covariance, 0));
        auto config = fusion();
        config.measurement.distanceStd = .015;
        config.measurement.distanceRelativeStd = .05;
        assert(filter.updateDistance(walls, {}, range, range <= .2 ? -1 : 63, config, 18));
        const double sigma = range <= .300 ? .015 : .020;
        const auto wall = filter.takeInnovations().back();
        assert(std::abs(wall.variance - (.01 + sigma * sigma)) < 1e-12);
        step(filter, 10, 0);
        assert(filter.updateDistance(walls, {}, range, 63, config, 18));
        bool compared = false;
        for (const auto& row : filter.takeInnovations()) {
            if (row.source != 42) continue;
            compared = true;
            assert(std::abs(row.variance - (2 * sigma * sigma + .010 * filter.config().forwardNoise)) < 1e-12);
        }
        assert(compared);
    }
    Ekf pod;
    assert(pod.reset({}, covariance, 0));
    for (unsigned t = 10; t <= 90; t += 10) step(pod, t, .1);
    auto cfg = fusion();
    cfg.timingStdMs = 0;
    pod.updateDistanceAt(42, walls, {}, .996, 63, cfg, 18);
    pod.updateDistanceAt(75, walls, {}, .990, 63, cfg, 18);
    unsigned comparisons = 0;
    for (const auto& row : pod.takeInnovations()) {
        if (row.source != 42) continue;
        ++comparisons;
        const double variance = std::pow(.996 * cfg.measurement.distanceRelativeStd, 2) +
            std::pow(.990 * cfg.measurement.distanceRelativeStd, 2) + .033 * pod.config().forwardNoise;
        assert(row.timestampMs == 75 && std::abs(row.residual - .0027) < 1e-12);
        assert(std::abs(row.variance - variance) < 1e-12);
        assert(std::abs(row.nis - .0027 * .0027 / variance) < 1e-12);
    }
    assert(comparisons == 1);
    Ekf stationary;
    assert(stationary.reset({}, covariance, 0));
    assert(stationary.updateDistance(walls, {}, .88, 63, fusion()));
    assert(stationary.estimate().mean[X] > 0);
    for (double speed : {.25, .6, 1.0}) straightApproach(speed);
    outOfOrderAcrossRollover();
    sameFrameOutOfOrder();
    angularTimingNoise();
    timingNoiseAndGates();
    adaptiveGateAndValidity();
    stationaryRecovery();
    orthogonalRecoveryReplays();
}
