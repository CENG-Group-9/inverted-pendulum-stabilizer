import 'dart:math' as math;

enum PendulumMode {
  idle('idle'),
  swingUp('swing_up'),
  stabilize('stabilize'),
  emergencyStop('emergency_stop'),
  fault('fault');

  const PendulumMode(this.wireName);

  final String wireName;

  static PendulumMode? fromWireName(String? wireName) {
    for (final mode in values) {
      if (mode.wireName == wireName) return mode;
    }
    return null;
  }
}

enum ControllerKind {
  lqr('lqr'),
  rl('rl');

  const ControllerKind(this.wireName);

  final String wireName;
}

/// One sample in SI units: the four values every source has, plus extras only some fill.
class Telemetry {
  const Telemetry({
    required this.cartPositionMeters,
    required this.cartVelocityMetersPerSecond,
    required this.rodAngleRadians,
    required this.rodAngularVelocityRadiansPerSecond,
    this.timeMilliseconds,
    this.targetCartPositionMeters,
    this.mode,
    this.controller,
    this.fault,
  });

  /// Along the rail, +x is right.
  final double cartPositionMeters;
  final double cartVelocityMetersPerSecond;

  /// 0 is upright, wrapped to (-pi, pi]; positive tips the rod toward +x.
  final double rodAngleRadians;
  final double rodAngularVelocityRadiansPerSecond;

  /// Only the built-in simulator (or a future firmware) fills the fields below; null means unknown.
  final int? timeMilliseconds;
  final double? targetCartPositionMeters;
  final PendulumMode? mode;
  final ControllerKind? controller;
  final String? fault;

  /// Same sample with the mode and fault a tagged line reported.
  Telemetry withModeAndFault({PendulumMode? mode, String? fault}) => Telemetry(
    cartPositionMeters: cartPositionMeters,
    cartVelocityMetersPerSecond: cartVelocityMetersPerSecond,
    rodAngleRadians: rodAngleRadians,
    rodAngularVelocityRadiansPerSecond: rodAngularVelocityRadiansPerSecond,
    timeMilliseconds: timeMilliseconds,
    targetCartPositionMeters: targetCartPositionMeters,
    mode: mode,
    controller: controller,
    fault: fault,
  );
}

/// Wraps an angle to (-pi, pi].
double wrapRadians(double radians) {
  var wrapped = radians % (2 * math.pi);
  if (wrapped > math.pi) wrapped -= 2 * math.pi;
  return wrapped;
}
