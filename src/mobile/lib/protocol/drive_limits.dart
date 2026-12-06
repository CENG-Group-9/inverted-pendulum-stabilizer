import 'physical_constants.dart';

/// Largest cart speed a `drive` command can ask for; the device clamps to it.
const double driveMaxSpeedMetersPerSecond = 0.3;

/// Acceleration limit of the direct drive, gentle enough for a hanging rod.
const double driveAccelerationLimitMetersPerSecondSquared = 0.6;

/// Extra distance kept before the soft limit on top of the braking distance.
const double driveEndFadeMarginMeters = 0.01;

/// Speed toward a rail end fades to 0 over this distance before the soft limit: the braking
/// distance at the acceleration limit plus a margin (about 85 mm at 0.3 m/s).
double driveEndFadeDistanceMeters(double speedMetersPerSecond) =>
    speedMetersPerSecond *
        speedMetersPerSecond /
        (2 * driveAccelerationLimitMetersPerSecondSquared) +
    driveEndFadeMarginMeters;

/// Inside the end fade a speed below this stops the drive: the cart would only creep toward
/// the soft limit (it never reaches it) while the motor stays driven at a tiny duty.
const double driveEndStopSpeedMetersPerSecond = 0.005;

/// The device stops the cart when no `drive` line arrives for this long.
const Duration driveDeadManTimeout = Duration(milliseconds: 300);

/// Clamps [velocityMetersPerSecond] to the drive range and fades the part toward a rail end;
/// at the very end it returns exactly 0, so the app sends one `drive 0` and stops.
double driveVelocityWithEndFade(
  double velocityMetersPerSecond,
  double cartPositionMeters,
) {
  final clamped = velocityMetersPerSecond
      .clamp(-driveMaxSpeedMetersPerSecond, driveMaxSpeedMetersPerSecond)
      .toDouble();
  if (clamped == 0) return 0;
  final metersToSoftLimit = clamped > 0
      ? targetLimitMeters - cartPositionMeters
      : cartPositionMeters + targetLimitMeters;
  final fade = (metersToSoftLimit / driveEndFadeDistanceMeters(clamped.abs()))
      .clamp(0.0, 1.0);
  final faded = clamped * fade;
  if (fade < 1 && faded.abs() < driveEndStopSpeedMetersPerSecond) return 0;
  return faded;
}
