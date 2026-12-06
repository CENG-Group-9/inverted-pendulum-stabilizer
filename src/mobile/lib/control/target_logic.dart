import 'dart:math' as math;

import '../protocol/physical_constants.dart';

/// Direction of a held left/right button.
enum HoldDirection {
  none(0),
  left(-1),
  right(1);

  const HoldDirection(this.sign);

  final int sign;
}

/// Hold-button target speed: 0.4 of the rail half travel per second (0.168 m/s).
const double holdTargetSpeedMetersPerSecond = 0.4 * railHalfTravelMeters;
const double tiltDeadZoneDegrees = 4;
const double tiltFullScaleDegrees = 25;
const double tiltSmoothingTimeConstantSeconds = 0.15;

/// Speeds the user can pick for the direct drive in idle.
const List<double> driveSpeedChoicesMetersPerSecond = [0.1, 0.2, 0.3];
const double driveDefaultSpeedMetersPerSecond = 0.2;

/// How the phone is held: upright, or sideways with the top of the phone to the left or right.
enum PhoneOrientation { portrait, landscapeLeft, landscapeRight }

double clampTarget(double targetMeters) =>
    targetMeters.clamp(-targetLimitMeters, targetLimitMeters).toDouble();

/// Moves the target at a fixed speed while a left/right button is held.
class HoldTargetController {
  HoldTargetController({double initialTargetMeters = 0})
    : _targetMeters = clampTarget(initialTargetMeters);

  double _targetMeters;
  HoldDirection _direction = HoldDirection.none;

  double get targetMeters => _targetMeters;
  HoldDirection get direction => _direction;
  bool get isHolding => _direction != HoldDirection.none;

  /// Starts holding from [startTargetMeters] (usually the target reported by the ESP32).
  void startHold(HoldDirection direction, double startTargetMeters) {
    _direction = direction;
    _targetMeters = clampTarget(startTargetMeters);
  }

  void stopHold() => _direction = HoldDirection.none;

  void setTarget(double targetMeters) {
    _targetMeters = clampTarget(targetMeters);
  }

  /// Advances the target by one tick; returns the new target.
  double advance(double deltaSeconds) {
    _targetMeters = clampTarget(
      _targetMeters +
          _direction.sign * holdTargetSpeedMetersPerSecond * deltaSeconds,
    );
    return _targetMeters;
  }
}

/// Phone roll in degrees from accelerometer axes (portrait, screen up).
/// Positive when the right edge is lower, which asks the cart to go right.
double rollDegreesFromAcceleration({
  required double accelerationX,
  required double accelerationY,
  required double accelerationZ,
}) {
  final horizontalMagnitude = math.sqrt(
    accelerationY * accelerationY + accelerationZ * accelerationZ,
  );
  return math.atan2(-accelerationX, horizontalMagnitude) * 180 / math.pi;
}

/// Phone roll in degrees for the way the phone is held; positive when the right edge of the screen
/// is lower, which asks the cart to go right. In landscape it is the steering-wheel rotation in the
/// screen plane. Accelerometer axes: x to the right of a portrait phone, y up, z out of the screen.
double rollDegreesForOrientation({
  required double accelerationX,
  required double accelerationY,
  required double accelerationZ,
  required PhoneOrientation orientation,
}) {
  switch (orientation) {
    case PhoneOrientation.portrait:
      return rollDegreesFromAcceleration(
        accelerationX: accelerationX,
        accelerationY: accelerationY,
        accelerationZ: accelerationZ,
      );
    case PhoneOrientation.landscapeLeft:
      // Top of the phone to the left: the screen's right edge is the phone's -y edge.
      return rollDegreesFromAcceleration(
        accelerationX: -accelerationY,
        accelerationY: accelerationX,
        accelerationZ: accelerationZ,
      );
    case PhoneOrientation.landscapeRight:
      // Top of the phone to the right: the screen's right edge is the phone's +y edge.
      return rollDegreesFromAcceleration(
        accelerationX: accelerationY,
        accelerationY: accelerationX,
        accelerationZ: accelerationZ,
      );
  }
}

/// Which landscape side the phone is on, from gravity along the phone's x axis (it points up
/// when the top of the phone is to the left); null while the phone is too flat to tell.
PhoneOrientation? landscapeSideFromAccelerationX(double accelerationX) {
  const minimumGravityAlongXMetersPerSecondSquared = 4.0;
  if (accelerationX >= minimumGravityAlongXMetersPerSecondSquared) {
    return PhoneOrientation.landscapeLeft;
  }
  if (accelerationX <= -minimumGravityAlongXMetersPerSecondSquared) {
    return PhoneOrientation.landscapeRight;
  }
  return null;
}

/// Maps roll to a drive speed in idle: dead zone around level, linear up to full scale at
/// [fullScaleSpeedMetersPerSecond]; the sign follows the roll, like the target mapping.
double driveVelocityFromRollDegrees(
  double rollDegrees,
  double fullScaleSpeedMetersPerSecond,
) {
  final magnitude = rollDegrees.abs();
  if (magnitude <= tiltDeadZoneDegrees) return 0;
  final fraction =
      ((magnitude - tiltDeadZoneDegrees) /
              (tiltFullScaleDegrees - tiltDeadZoneDegrees))
          .clamp(0.0, 1.0);
  return fraction * fullScaleSpeedMetersPerSecond * rollDegrees.sign;
}

/// Maps roll to a target: dead zone around level, linear up to full scale, clamped to +-[targetLimitMeters].
double targetMetersFromRollDegrees(double rollDegrees) {
  final magnitude = rollDegrees.abs();
  if (magnitude <= tiltDeadZoneDegrees) return 0;
  final scaled =
      (magnitude - tiltDeadZoneDegrees) /
      (tiltFullScaleDegrees - tiltDeadZoneDegrees) *
      targetLimitMeters;
  return clampTarget(scaled * rollDegrees.sign);
}

/// Moves [currentMeters] toward [desiredMeters] by at most [maxStepMeters].
double moveTowardTarget(
  double currentMeters,
  double desiredMeters,
  double maxStepMeters,
) {
  final difference = desiredMeters - currentMeters;
  if (difference.abs() <= maxStepMeters) return desiredMeters;
  return currentMeters + maxStepMeters * difference.sign;
}

/// Smooths the phone roll with a short low-pass and keeps the "set level" zero offset.
class TiltController {
  double? _smoothedRollDegrees;
  double _zeroOffsetDegrees = 0;

  bool get hasSample => _smoothedRollDegrees != null;
  double get zeroOffsetDegrees => _zeroOffsetDegrees;

  /// Smoothed roll relative to the zero offset, or null before the first sample.
  double? get levelRollDegrees {
    final smoothed = _smoothedRollDegrees;
    return smoothed == null ? null : smoothed - _zeroOffsetDegrees;
  }

  /// Target for the current roll, or null before the first sample.
  double? get targetMeters {
    final roll = levelRollDegrees;
    return roll == null ? null : targetMetersFromRollDegrees(roll);
  }

  /// Adds a raw roll sample; [deltaSeconds] is the time since the previous sample.
  void addSample(double rollDegrees, double deltaSeconds) {
    final previous = _smoothedRollDegrees;
    if (previous == null) {
      _smoothedRollDegrees = rollDegrees;
      return;
    }
    final weight =
        1 -
        math.exp(-math.max(deltaSeconds, 0) / tiltSmoothingTimeConstantSeconds);
    _smoothedRollDegrees = previous + weight * (rollDegrees - previous);
  }

  /// Drops the filter history and takes [rollDegrees] as the smoothed value.
  void resetFilter(double rollDegrees) => _smoothedRollDegrees = rollDegrees;

  /// Drive speed for the current roll in idle, or null before the first sample.
  double? driveVelocityMetersPerSecond(double fullScaleSpeedMetersPerSecond) {
    final roll = levelRollDegrees;
    return roll == null
        ? null
        : driveVelocityFromRollDegrees(roll, fullScaleSpeedMetersPerSecond);
  }

  /// Forgets the samples and the "set level" zero, for example after the phone is rotated.
  void reset() {
    _smoothedRollDegrees = null;
    _zeroOffsetDegrees = 0;
  }

  /// Takes the current smoothed roll as level; false when there is no sample yet.
  bool setLevel() {
    final smoothed = _smoothedRollDegrees;
    if (smoothed == null) return false;
    _zeroOffsetDegrees = smoothed;
    return true;
  }
}
