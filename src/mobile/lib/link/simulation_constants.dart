import 'dart:math' as math;

import '../protocol/physical_constants.dart';

/// Every physical and controller constant of the simulated rig, with its source.
/// "Datasheet" = part specification, "measured" = from the rig drawings, "assumed" = plausible
/// engineering estimate that should be replaced by a measurement when the rig is available.

// --- Rod (aluminium, 6 mm diameter, 330 mm long, uniform, no tip disc) ---

/// Aluminium density (handbook value for 6xxx alloys), kg/m^3.
const double aluminiumDensityKilogramsPerCubicMeter = 2700;

/// Mass of the 6 mm aluminium rod: density * pi * r^2 * L = 0.025 kg.
const double rodMassKilograms =
    aluminiumDensityKilogramsPerCubicMeter *
    math.pi *
    rodDiameterMeters *
    rodDiameterMeters /
    4 *
    rodLengthMeters;

/// The rod is the whole pendulum (no tip disc).
const double pendulumMassKilograms = rodMassKilograms;

/// Pivot to centre of mass of a uniform rod.
const double pendulumCentreOfMassMeters = rodLengthMeters / 2;

/// Moment of inertia of a slender uniform rod about its end: m L^2 / 3.
const double pendulumInertiaKilogramMetersSquared =
    rodMassKilograms * rodLengthMeters * rodLengthMeters / 3;

// --- Pivot friction (assumed: encoder shaft and bearing, a rod released from horizontal rings down in ~30 s) ---

const double pivotViscousFrictionNewtonMeterSecondsPerRadian = 0.00025;
const double pivotCoulombFrictionNewtonMeters = 0.0002;
const double pivotCoulombSmoothingRadiansPerSecond = 0.05;

// --- Actuator: JGB37-520 12 V 1000 RPM DC gear motor (1:10, Hall encoder) on a BTS7960 driver ---
// Listing (12 V, 1000 RPM, 1:10): https://ozrobotics.com/shop/encoder-reduction-motor-jgb37-520b-12v-dc-deceleration-motor-12v-1000rpm/
// No datasheet with stall torque / stall current was found; the values marked "assumption" are
// placeholders to be replaced by a bench measurement. Only the stall current is assumed: the
// no-load speed fixes Ke, an ideal motor has Kt = Ke, and the stall torque follows from them.

/// Supply voltage (datasheet nominal).
const double motorSupplyVolts = 12;

/// Firmware PWM limit on the motor voltage (assumption: 100 % duty, i.e. the full 12 V).
const double commandedVoltageLimitVolts = 12;

/// No-load speed of the output shaft at 12 V (listing: 1000 RPM).
const double motorNoLoadSpeedRevolutionsPerMinute = 1000;
const double motorNoLoadAngularSpeedRadiansPerSecond =
    motorNoLoadSpeedRevolutionsPerMinute * 2 * math.pi / 60;

/// Stall current (assumption, a similar GM37 listing quotes 2.4 A).
const double motorStallCurrentAmperes = 3;

/// Armature resistance from the supply voltage and the stall current (inductance ignored).
const double motorResistanceOhms = motorSupplyVolts / motorStallCurrentAmperes;

/// Back-EMF constant from the no-load speed at the supply voltage (listing).
const double motorBackEmfConstantVoltSecondsPerRadian =
    motorSupplyVolts / motorNoLoadAngularSpeedRadiansPerSecond;

/// Ideal motor: in SI units the torque constant equals the back-EMF constant (about 0.115 N*m/A).
const double motorTorqueConstantNewtonMetersPerAmpere =
    motorBackEmfConstantVoltSecondsPerRadian;

/// Stall torque at the output shaft, derived: Kt * stall current (about 0.34 N*m). Replace with a bench value.
const double motorStallTorqueNewtonMeters =
    motorTorqueConstantNewtonMetersPerAmpere * motorStallCurrentAmperes;

/// GT2 20-tooth pulley on the output shaft: pitch 2 mm * 20 teeth / (2 pi) = 6.37 mm (belt: GT2, 6 mm).
const double pulleyRadiusMeters = 2e-3 * 20 / (2 * math.pi);

/// Belt force per motor volt at stall: Kt * V / (R * r) per volt.
const double forcePerVoltNewtons =
    motorTorqueConstantNewtonMetersPerAmpere /
    (motorResistanceOhms * pulleyRadiusMeters);

/// Back-EMF acts like viscous damping on the cart while the driver drives or brakes the motor:
/// Kt * Ke / (R * r^2).
const double motorBackEmfDampingNewtonSecondsPerMeter =
    motorTorqueConstantNewtonMetersPerAmpere *
    motorBackEmfConstantVoltSecondsPerRadian /
    (motorResistanceOhms * pulleyRadiusMeters * pulleyRadiusMeters);

/// No-load top cart speed (about 0.67 m/s): Ke-limited, V / Ke * r.
const double maximumCartSpeedMetersPerSecond =
    motorNoLoadAngularSpeedRadiansPerSecond * pulleyRadiusMeters;

/// Gearbox friction / driver dead band: this voltage is lost before the cart moves (assumption, ~3 % of 12 V).
const double motorDeadBandVolts = 0.4;
const double gearboxCoulombFrictionNewtons =
    motorDeadBandVolts * forcePerVoltNewtons;

/// Hall encoder: 11 pulses per motor revolution (listing) * 1:10 gearbox * 4 quadrature edges
/// = 440 counts per output revolution (gear ratio and pulse count to be confirmed on the motor).
const int motorEncoderCountsPerRevolution = 11 * 10 * 4;
const double cartMetersPerEncoderCount =
    2 * math.pi * pulleyRadiusMeters / motorEncoderCountsPerRevolution;

/// Rotor inertia of a 520-size motor (assumption; the team should measure it). Gearbox inertia is ignored.
const double motorRotorInertiaKilogramMetersSquared = 1.0e-6;

/// Gearbox ratio of the output shaft (1:10).
const double motorGearRatio = 10;

/// Rotor inertia seen at the belt as extra cart mass: J * N^2 / r^2 (about 2.5 kg).
const double motorReflectedMassKilograms =
    motorRotorInertiaKilogramMetersSquared *
    motorGearRatio *
    motorGearRatio /
    (pulleyRadiusMeters * pulleyRadiusMeters);

// --- Cart and rail (20x40 V-slot, 3D-printed gantry plate on 4 V-wheels) ---

/// Plate, 4 V-wheels, belt clamp and the E6B2 angle encoder (about 0.1 kg) (assumption).
const double cartMassKilograms = 0.3;

/// V-wheel rolling friction on the aluminium profile (assumption); the gearbox adds its own
/// Coulomb friction above.
const double railCoulombFrictionNewtons = 0.3;
const double railViscousFrictionNewtonSecondsPerMeter = 0.5;
const double railCoulombSmoothingMetersPerSecond = 0.005;

/// Coulomb friction the cart sees in total (rail plus gearbox).
const double cartCoulombFrictionNewtons =
    railCoulombFrictionNewtons + gearboxCoulombFrictionNewtons;

/// Extra damping while the driver is off (gearbox drag, assumed) and while the BTS7960 brakes by
/// shorting the motor (back-EMF plus gearbox, assumed).
const double idleDampingNewtonSecondsPerMeter = 5;
const double emergencyStopDampingNewtonSecondsPerMeter = 40;

// --- Rail ends: limit switches with rubber bumpers (assumption: +-0.42 m on a 1.0 m rail, length not decided) ---

const double limitSwitchPositionMeters = railHalfTravelMeters;

// --- Sensing ---

/// Rod encoder: 600 P/R, quadrature x4.
const int encoderCountsPerRevolution = 600 * 4;

/// Low-pass time constant of the angular-velocity estimate (assumed firmware filter).
const double angularVelocityFilterSeconds = 0.01;

/// Low-pass time constant of the cart-velocity estimate taken from the Hall position (assumed firmware filter).
const double cartVelocityFilterSeconds = 0.01;

// --- State observer (stabilize mode): Kalman filter on the linear model ---

/// Measurement noise: the motor Hall encoder step is 0.09 mm (0.026 mm rms of quantisation); the
/// rod encoder step is 0.15 degrees (0.00076 rad rms), and the angle sigma is inflated above that
/// so the filter smooths the steps.
const double observerPositionNoiseMeters = 0.00005;
const double observerAngleNoiseRadians = 0.004;

/// Per-step process noise variance for position, velocity, angle, angular velocity and the
/// cart voltage disturbance (friction estimate, in volts), tuned in simulation.
const List<double> observerProcessNoise = [1e-12, 2.5e-6, 1e-10, 2.5e-5, 1];

// --- Timing ---

const double integrationStepSeconds = 0.001;
const double telemetryPeriodSeconds = 0.02;

// --- LQR weights (tuned in simulation; state = cart position m, velocity m/s, angle rad, rate rad/s) ---

const double lqrPositionWeight = 600;
const double lqrVelocityWeight = 30;
const double lqrAngleWeight = 80;
const double lqrAngularVelocityWeight = 4;

/// Weight on the motor voltage (the controller input).
const double lqrVoltageWeight = 0.35;

// --- Stabilize mode ---

/// Speed of the ramped LQR target: 0.8 of the rail half travel per second (0.336 m/s).
const double targetRampMetersPerSecond = 0.8 * railHalfTravelMeters;

/// Largest change of the motor voltage per second on every path (stabilize, swing-up, jog, centring):
/// the BTS7960 PWM ramp is assumed to take 25 ms for 12 V; the driver being disabled cuts it at once.
const double voltageSlewVoltsPerSecond = 12 / 0.025;

const double rodFallAngleDegrees = 40;
const double holdUprightMaxAngleDegrees = 15;

// --- Swing-up (energy shaping, tuned in simulation) ---

const double catchAngleDegrees = 15;

/// Catch when the rod energy (0 = upright at rest, as a fraction of the hanging-to-upright energy gap)
/// lies in this window: above it the rod arrives too fast for a cart that tops out at 0.67 m/s.
const double catchEnergyLowestRatio = -0.15;
const double catchEnergyHighestRatio = 0.03;

/// The catch also needs the cart slow (the back-EMF eats the voltage at speed) and clear of the rail ends.
const double catchMaxCartSpeedMetersPerSecond = 0.3;
const double catchMaxCartPositionMeters = 0.3;
const double swingEnergyGain = 8;

/// The pump aims at this fraction of the energy gap above upright.
const double swingEnergyOvershootRatio = 0.1;
const double swingMaxPumpAccelerationMetersPerSecondSquared = 2.0;
const double swingKickAccelerationMetersPerSecondSquared = 3;
const double swingCentringStiffnessPerSecondSquared = 4;
const double swingCentringDampingPerSecond = 0.3;
const double swingSoftWallStartMeters = 0.2;
const double swingSoftWallStiffnessPerSecondSquared = 100;
const double swingSoftWallDampingPerSecond = 4;
const double swingMaxAccelerationMetersPerSecondSquared = 5;
const double swingRestAngularVelocityRadiansPerSecond = 0.15;

/// Wanted acceleration at which the Coulomb friction compensation is fully applied.
const double swingFrictionBlendAccelerationMetersPerSecondSquared = 0.3;

/// Cart speed above which swing-up acceleration starts to fade, and the speed it fades to zero at.
const double swingSoftSpeedMetersPerSecond = 0.4;
const double swingMaxSpeedMetersPerSecond = 0.6;

/// Within this angle of upright the pump stops and the cart is braked to rest (gain on the cart speed).
const double swingApproachAngleRadians = 0.45;
const double swingApproachBrakingGainPerSecond = 5;

/// A swing-up started from upright may only catch after the rod has been below this angle once.
const double swingCatchArmAngleDegrees = 90;

/// Swing-up from upright first regulates the rod energy to this fraction of the energy gap (0 =
/// upright, -1 = hanging; -0.5 is a swing of 90 degrees from hanging) until the rod has passed
/// the bottom this many times, then pumps toward upright.
const double swingLowEnergyRatio = -0.5;
const int swingLowEnergyBottomCrossings = 4;

/// While the catch is disarmed and the rod is within this angle of upright, the cart is kicked to let it fall.
const double swingFallKickAngleRadians = 0.7;
const double swingFallKickAccelerationMetersPerSecondSquared = 1.5;

// --- Gentle cart positioning (idle jog and the centring phase of hold_upright) ---

/// Limits chosen so a hanging rod swings only about 10 degrees while the cart moves (about 0.3 m/s, 0.6 m/s^2).
const double gentleMaxSpeedMetersPerSecond = 0.3;
const double gentleMaxAccelerationMetersPerSecondSquared = 0.6;
const double gentleBrakingAccelerationMetersPerSecondSquared = 0.4;
const double gentlePositionGainPerSecond = 3;
const double gentleSpeedGainPerSecond = 10;
const double gentleFrictionFeedForwardMeters = 0.003;

/// Centring is done at |x| < 5 mm with a small cart speed and a mostly settled hanging rod.
const double centringDoneDistanceMeters = 0.005;
const double centringDoneSpeedMetersPerSecond = 0.02;
const double centringSettledAngleRadians = 0.1;
const double centringSettledAngularVelocityRadiansPerSecond = 0.5;

/// Swing-up starts anyway after the cart has sat centred this long.
const double centringSettleTimeoutSeconds = 5;

// --- Direct drive in idle (the `drive` command) ---

/// Cart speed below which a drive that has been told to stop switches to holding its position.
const double driveHoldEngageSpeedMetersPerSecond = 0.02;

/// Speed at which the Coulomb friction feed forward of the drive reaches its full value.
const double driveFrictionBlendSpeedMetersPerSecond = 0.02;

/// Largest acceleration the drive's speed controller asks for: the 0.6 m/s^2 ramp plus a little feedback.
const double driveControllerAccelerationLimitMetersPerSecondSquared = 0.9;
