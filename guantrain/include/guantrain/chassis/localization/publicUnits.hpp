#pragma once

// Inch/degree robot boundary; estimator state equations and raw device adapters stay SI.
#include "guantrain/chassis/localization/prosOdometry.hpp"
#include "guantrain/util/math.hpp"

namespace guantrain::state {
inline constexpr double lengthSI = guantrain::math::metersPerInch;
inline constexpr double angleSI = guantrain::math::pi / 180;
inline constexpr std::array<double, stateSize> stateUnitSI{lengthSI,lengthSI,angleSI};

// Same state order as Estimate: in, in, deg.
// Heading remains CCW from +x. Covariance uses products of these units.
struct EstimateInchesDegrees {
    Vector mean{};
    Covariance covariance{};
    std::uint32_t timestampMs = 0;
    bool slipping = false;
    double measuredForwardIps = 0, measuredYawDegps = 0, measuredLateralIps = 0;
};
inline EstimateInchesDegrees estimateFromSI(const Estimate& value) {
    EstimateInchesDegrees result;
    result.timestampMs = value.timestampMs;
    result.measuredForwardIps = value.measuredForwardMps / lengthSI;
    result.measuredLateralIps = value.measuredLateralMps / lengthSI;
    result.measuredYawDegps = value.measuredYawRadps / angleSI;
    result.slipping = value.slipping;
    for (std::size_t i=0; i<stateSize; ++i) {
        result.mean[i] = value.mean[i] / stateUnitSI[i];
        for (std::size_t j=0; j<stateSize; ++j)
            result.covariance[i][j] = value.covariance[i][j] / (stateUnitSI[i]*stateUnitSI[j]);
    }
    return result;
}
inline Estimate estimateToSI(const EstimateInchesDegrees& value) {
    Estimate result;
    result.timestampMs = value.timestampMs;
    result.measuredForwardMps = value.measuredForwardIps * lengthSI;
    result.measuredLateralMps = value.measuredLateralIps * lengthSI;
    result.measuredYawRadps = value.measuredYawDegps * angleSI;
    result.slipping = value.slipping;
    for (std::size_t i=0; i<stateSize; ++i) {
        result.mean[i] = value.mean[i] * stateUnitSI[i];
        for (std::size_t j=0; j<stateSize; ++j)
            result.covariance[i][j] = value.covariance[i][j] * (stateUnitSI[i]*stateUnitSI[j]);
    }
    return result;
}
struct WallInches {
    double x1, y1, x2, y2;
    bool obstacle = false;
    Wall toSI() const { return {x1*lengthSI,y1*lengthSI,x2*lengthSI,y2*lengthSI,obstacle}; }
};
struct SensorMountInchesDegrees {
    double xIn = 0, yIn = 0, yawDeg = 0; // body-forward, body-left, CCW
    SensorMount toSI() const { return {xIn*lengthSI,yIn*lengthSI,yawDeg*angleSI}; }
};
// Centerline mounts in front, back, right, left order. Offsets are signed along each beam.
inline std::array<SensorMountInchesDegrees,4> cardinalSensorMounts(
    double frontIn, double backIn, double rightIn, double leftIn) {
    return {{{frontIn,0,0},{-backIn,0,180},{0,-rightIn,-90},{0,leftIn,90}}};
}
struct TrackingSensorInches {
    pros::Rotation* sensor = nullptr;
    double diameterIn = 0, offsetIn = 0, scale = 1;
    std::optional<SensorMountInchesDegrees> mount{};
    TrackingSensor toSI() const {
        TrackingSensor result{sensor, diameterIn * lengthSI, offsetIn * lengthSI, scale};
        if (mount) result.mount = mount->toSI();
        return result;
    }
};
struct ProsOdometryConfigInchesDegrees {
    pros::Imu* imu = nullptr;
    TrackingSensorInches forward, secondForward, lateral;
    pros::MotorGroup* leftMotors = nullptr;
    pros::MotorGroup* rightMotors = nullptr;
    double driveDiameterIn = 0, driveTrackWidthIn = 0, wheelTurnsPerMotorTurn = 1;
    double imuSign = -1, imuHeadingOffsetDeg = 0, imuGain = 1;
    ProsOdometryConfig toSI() const {
        return {imu,forward.toSI(),secondForward.toSI(),lateral.toSI(),leftMotors,rightMotors,
                driveDiameterIn*lengthSI,driveTrackWidthIn*lengthSI,wheelTurnsPerMotorTurn,
                imuSign,imuHeadingOffsetDeg*angleSI,imuGain};
    }
};
struct DistanceMeasurementConfigInches {
    int minConfidence = 20;
    double distanceStdIn = 0.008/lengthSI;
    double distanceRelativeStd = 0.02, minIncidenceCos = 0.35;
    double wallEndpointMarginIn = 0.03/lengthSI;
    DistanceMeasurementConfig toSI() const {
        return {minConfidence, distanceStdIn * lengthSI, distanceRelativeStd,
                minIncidenceCos, wallEndpointMarginIn * lengthSI};
    }
};
struct DistanceResetConfigInches : DistanceMeasurementConfigInches {
    double minDistanceIn = 0.02/lengthSI, maxDistanceIn = 2/lengthSI;
    DistanceResetConfig toSI() const {
        return {DistanceMeasurementConfigInches::toSI(), minDistanceIn * lengthSI, maxDistanceIn * lengthSI};
    }
};
struct DistanceFusionConfigInchesDegrees {
    bool enabled = false;
    std::uint32_t periodMs = 50;
    double maxSpeedIps = 0.25/lengthSI, maxAngularRateDegps = 0.5/angleSI, nisLimit = 9;
    DistanceMeasurementConfigInches measurement;
    double maxResidualIn = 0;
    std::uint32_t latencyMs = 0;
    double timingStdMs = 0;
    bool gateMotion = true;
    unsigned recoveryRejects = 0;
    DistanceFusionConfig toSI() const {
        return {enabled,periodMs,maxSpeedIps*lengthSI,maxAngularRateDegps*angleSI,nisLimit,measurement.toSI(),maxResidualIn*lengthSI,
                latencyMs,timingStdMs,gateMotion,recoveryRejects};
    }
};

// Noise densities use squared public units per second; headingStd uses degrees.
// Remaining physical gates use in/s, in/s² or deg/s. Dimensionless gates are unchanged.
struct EkfConfigInchesDegrees {
    double forwardNoise = 0.0004/(lengthSI*lengthSI);
    double lateralNoise = 0.0016/(lengthSI*lengthSI);
    double gyroNoise = 0.0004/(angleSI*angleSI);
    double modelPositionNoise = 0.000025/(lengthSI*lengthSI);
    double headingStd = 0.035/angleSI;
    double imuCorrelation = 0.5, headingNisLimit = 9, slipNoiseMultiplier = 12;
    double motorSlipVelocity = 0.25/lengthSI, wheelSlipRate = 0.5/angleSI;
    double lateralSlipVelocity = 0.2/lengthSI, unusualAcceleration = 8/lengthSI;
    double unusualAngularRate = 5/angleSI, maxSpeed = 5/lengthSI, maxAngularRate = 20/angleSI;
    double maxStepSeconds = 0.25;
    double forwardTravelStdRatio = 0, lateralTravelStdRatio = 0;
    double turnPositionStdInPerRad = 0;
    EkfConfig toSI() const {
        EkfConfig result;
        result.forwardNoise = forwardNoise*lengthSI*lengthSI;
        result.lateralNoise = lateralNoise*lengthSI*lengthSI;
        result.gyroNoise = gyroNoise*angleSI*angleSI;
        result.modelPositionNoise = modelPositionNoise*lengthSI*lengthSI;
        result.headingStd = headingStd*angleSI;
        result.imuCorrelation = imuCorrelation;
        result.headingNisLimit = headingNisLimit;
        result.slipNoiseMultiplier = slipNoiseMultiplier;
        result.motorSlipVelocity = motorSlipVelocity*lengthSI;
        result.wheelSlipRate = wheelSlipRate*angleSI;
        result.lateralSlipVelocity = lateralSlipVelocity*lengthSI;
        result.unusualAcceleration = unusualAcceleration*lengthSI;
        result.unusualAngularRate = unusualAngularRate*angleSI;
        result.maxSpeed = maxSpeed*lengthSI;
        result.maxAngularRate = maxAngularRate*angleSI;
        result.maxStepSeconds = maxStepSeconds;
        result.forwardTravelStdRatio = forwardTravelStdRatio;
        result.lateralTravelStdRatio = lateralTravelStdRatio;
        result.turnPositionStdPerRad = turnPositionStdInPerRad*lengthSI;
        return result;
    }
};
} // namespace guantrain::state
