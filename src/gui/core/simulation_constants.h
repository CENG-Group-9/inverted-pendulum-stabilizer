#pragma once
#include <array>
#include <numbers>

#include "core/protocol.h"

namespace pendulum::gui {
// Constants of the simulated rig, ported from the mobile app's simulation_constants.dart.
// Values marked "assumed" there are plausible estimates until the rig is measured.

inline constexpr double kGravityMetersPerSecondSquared = 9.81;

// Rod: aluminium, 6 mm diameter, uniform, no tip disc.
inline constexpr double kAluminiumDensityKilogramsPerCubicMeter = 2700.0;
inline constexpr double kRodDiameterMeters = 0.006;
inline constexpr double kRodMassKilograms = kAluminiumDensityKilogramsPerCubicMeter *
                                            std::numbers::pi * kRodDiameterMeters *
                                            kRodDiameterMeters / 4.0 * kRodLengthMeters;
inline constexpr double kPendulumMassKilograms = kRodMassKilograms;
inline constexpr double kPendulumCentreOfMassMeters = kRodLengthMeters / 2.0;
inline constexpr double kPendulumInertiaKilogramMetersSquared =
    kRodMassKilograms * kRodLengthMeters * kRodLengthMeters / 3.0;

// Pivot friction (assumed).
inline constexpr double kPivotViscousFrictionNewtonMeterSecondsPerRadian = 0.00025;
inline constexpr double kPivotCoulombFrictionNewtonMeters = 0.0002;
inline constexpr double kPivotCoulombSmoothingRadiansPerSecond = 0.05;

// Actuator: 12 V 1000 RPM gear motor (1:10, Hall encoder) on a BTS7960 driver.
inline constexpr double kMotorSupplyVolts = 12.0;
inline constexpr double kCommandedVoltageLimitVolts = 12.0;
inline constexpr double kMotorNoLoadAngularSpeedRadiansPerSecond =
    1000.0 * 2.0 * std::numbers::pi / 60.0;
inline constexpr double kMotorStallCurrentAmperes = 3.0; // assumed
inline constexpr double kMotorResistanceOhms = kMotorSupplyVolts / kMotorStallCurrentAmperes;
inline constexpr double kMotorBackEmfConstantVoltSecondsPerRadian =
    kMotorSupplyVolts / kMotorNoLoadAngularSpeedRadiansPerSecond;
inline constexpr double kMotorTorqueConstantNewtonMetersPerAmpere =
    kMotorBackEmfConstantVoltSecondsPerRadian;
inline constexpr double kPulleyRadiusMeters = 2.0e-3 * 20.0 / (2.0 * std::numbers::pi);
inline constexpr double kForcePerVoltNewtons =
    kMotorTorqueConstantNewtonMetersPerAmpere / (kMotorResistanceOhms * kPulleyRadiusMeters);
inline constexpr double kMotorBackEmfDampingNewtonSecondsPerMeter =
    kMotorTorqueConstantNewtonMetersPerAmpere * kMotorBackEmfConstantVoltSecondsPerRadian /
    (kMotorResistanceOhms * kPulleyRadiusMeters * kPulleyRadiusMeters);

// Gearbox dead band: this voltage is lost before the cart moves (assumed).
inline constexpr double kMotorDeadBandVolts = 0.4;
inline constexpr double kGearboxCoulombFrictionNewtons = kMotorDeadBandVolts * kForcePerVoltNewtons;

// Hall encoder: 11 pulses * 1:10 gearbox * 4 quadrature edges per output revolution.
inline constexpr int kMotorEncoderCountsPerRevolution = 11 * 10 * 4;
inline constexpr double kCartMetersPerEncoderCount =
    2.0 * std::numbers::pi * kPulleyRadiusMeters / kMotorEncoderCountsPerRevolution;

// Rotor inertia seen at the belt as extra cart mass (assumed rotor inertia).
inline constexpr double kMotorRotorInertiaKilogramMetersSquared = 1.0e-6;
inline constexpr double kMotorGearRatio = 10.0;
inline constexpr double kMotorReflectedMassKilograms = kMotorRotorInertiaKilogramMetersSquared *
                                                       kMotorGearRatio * kMotorGearRatio /
                                                       (kPulleyRadiusMeters * kPulleyRadiusMeters);

// Cart and rail.
inline constexpr double kCartMassKilograms = 0.3; // assumed
inline constexpr double kRailCoulombFrictionNewtons = 0.3; // assumed
inline constexpr double kRailViscousFrictionNewtonSecondsPerMeter = 0.5; // assumed
inline constexpr double kRailCoulombSmoothingMetersPerSecond = 0.005;
inline constexpr double kCartCoulombFrictionNewtons =
    kRailCoulombFrictionNewtons + kGearboxCoulombFrictionNewtons;
inline constexpr double kIdleDampingNewtonSecondsPerMeter = 5.0; // driver off (assumed)
inline constexpr double kEmergencyStopDampingNewtonSecondsPerMeter = 40.0; // shorted brake (assumed)

// Rail ends: limit switches with rubber bumpers.
inline constexpr double kLimitSwitchPositionMeters = kRailHalfTravelMeters;

// Sensing.
inline constexpr int kRodEncoderCountsPerRevolution = 600 * 4;
inline constexpr double kAngularVelocityFilterSeconds = 0.01;
inline constexpr double kCartVelocityFilterSeconds = 0.01;

// Kalman observer (stabilize mode).
inline constexpr double kObserverPositionNoiseMeters = 0.00005;
inline constexpr double kObserverAngleNoiseRadians = 0.004;
inline constexpr std::array<double, 5> kObserverProcessNoise{1e-12, 2.5e-6, 1e-10, 2.5e-5, 1.0};

// Timing.
inline constexpr double kIntegrationStepSeconds = 0.001;
inline constexpr double kTelemetryPeriodSeconds = 0.02;
inline constexpr double kMaximumCatchUpSeconds = 1.0;

// LQR weights: state is cart position, cart velocity, rod angle, rod rate; input is volts.
inline constexpr double kLqrPositionWeight = 600.0;
inline constexpr double kLqrVelocityWeight = 30.0;
inline constexpr double kLqrAngleWeight = 80.0;
inline constexpr double kLqrAngularVelocityWeight = 4.0;
inline constexpr double kLqrVoltageWeight = 0.35;

// Stabilize mode.
inline constexpr double kTargetRampMetersPerSecond = 0.8 * kRailHalfTravelMeters;
inline constexpr double kVoltageSlewVoltsPerSecond = 12.0 / 0.025;
inline constexpr double kRodFallAngleDegrees = 40.0;
inline constexpr double kHoldUprightMaximumAngleDegrees = 15.0;

// Swing-up (energy shaping).
inline constexpr double kCatchAngleDegrees = 15.0;
inline constexpr double kCatchEnergyLowestRatio = -0.15;
inline constexpr double kCatchEnergyHighestRatio = 0.03;
inline constexpr double kCatchMaximumCartSpeedMetersPerSecond = 0.3;
inline constexpr double kCatchMaximumCartPositionMeters = 0.3;
inline constexpr double kSwingEnergyGain = 8.0;
inline constexpr double kSwingEnergyOvershootRatio = 0.1;
inline constexpr double kSwingMaximumPumpAccelerationMetersPerSecondSquared = 2.0;
inline constexpr double kSwingKickAccelerationMetersPerSecondSquared = 3.0;
inline constexpr double kSwingCentringStiffnessPerSecondSquared = 4.0;
inline constexpr double kSwingCentringDampingPerSecond = 0.3;
inline constexpr double kSwingSoftWallStartMeters = 0.2;
inline constexpr double kSwingSoftWallStiffnessPerSecondSquared = 100.0;
inline constexpr double kSwingSoftWallDampingPerSecond = 4.0;
inline constexpr double kSwingMaximumAccelerationMetersPerSecondSquared = 5.0;
inline constexpr double kSwingRestAngularVelocityRadiansPerSecond = 0.15;
inline constexpr double kSwingFrictionBlendAccelerationMetersPerSecondSquared = 0.3;
inline constexpr double kSwingSoftSpeedMetersPerSecond = 0.4;
inline constexpr double kSwingMaximumSpeedMetersPerSecond = 0.6;
inline constexpr double kSwingApproachAngleRadians = 0.45;
inline constexpr double kSwingApproachBrakingGainPerSecond = 5.0;
inline constexpr double kSwingCatchArmAngleDegrees = 90.0;
inline constexpr double kSwingLowEnergyRatio = -0.5;
inline constexpr int kSwingLowEnergyBottomCrossings = 4;
inline constexpr double kSwingFallKickAngleRadians = 0.7;
inline constexpr double kSwingFallKickAccelerationMetersPerSecondSquared = 1.5;

// Gentle cart positioning (idle jog and the centring phase of hold_upright).
inline constexpr double kGentleMaximumSpeedMetersPerSecond = 0.3;
inline constexpr double kGentleMaximumAccelerationMetersPerSecondSquared = 0.6;
inline constexpr double kGentleBrakingAccelerationMetersPerSecondSquared = 0.4;
inline constexpr double kGentlePositionGainPerSecond = 3.0;
inline constexpr double kGentleSpeedGainPerSecond = 10.0;
inline constexpr double kGentleFrictionFeedForwardMeters = 0.003;
inline constexpr double kCentringDoneDistanceMeters = 0.005;
inline constexpr double kCentringDoneSpeedMetersPerSecond = 0.02;
inline constexpr double kCentringSettledAngleRadians = 0.1;
inline constexpr double kCentringSettledAngularVelocityRadiansPerSecond = 0.5;
inline constexpr double kCentringSettleTimeoutSeconds = 5.0;

// Direct drive in idle (the drive command); limits from the mobile app's drive_limits.dart.
inline constexpr double kDriveAccelerationLimitMetersPerSecondSquared = 0.6;
inline constexpr double kDriveEndFadeMarginMeters = 0.01;
inline constexpr double kDriveDeadManTimeoutSeconds = 0.3;
inline constexpr double kDriveHoldEngageSpeedMetersPerSecond = 0.02;
inline constexpr double kDriveFrictionBlendSpeedMetersPerSecond = 0.02;
inline constexpr double kDriveControllerAccelerationLimitMetersPerSecondSquared = 0.9;

// Watchdog: after the first heartbeat, motion stops when none arrives for this long (the GUI
// sends one every 0.2 s). The Dart simulator has no heartbeat handling; this value is assumed.
inline constexpr double kHeartbeatTimeoutSeconds = 1.0;
} // namespace pendulum::gui
