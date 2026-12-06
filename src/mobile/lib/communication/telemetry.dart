import 'dart:math' as math;

/// Device state, the `state` field of a telemetry line.
enum PendulumMode {
  idle(0),
  swingUp(1),
  stabilize(2),
  fault(3);

  const PendulumMode(this.code);

  final int code;

  static PendulumMode? fromCode(int? code) {
    for (final mode in values) {
      if (mode.code == code) return mode;
    }
    return null;
  }
}

/// Active controller, the `method` field of a telemetry line and the value of `C`.
enum ControllerKind {
  rl(0, 'RL'),
  lqr(1, 'LQR');

  const ControllerKind(this.code, this.label);

  final int code;
  final String label;

  static ControllerKind? fromCode(int? code) {
    for (final controller in values) {
      if (controller.code == code) return controller;
    }
    return null;
  }
}

/// One sample in SI units.
class Telemetry {
  const Telemetry({
    required this.cartPositionMeters,
    required this.cartVelocityMetersPerSecond,
    required this.rodAngleRadians,
    required this.rodAngularVelocityRadiansPerSecond,
    required this.targetCartPositionMeters,
    required this.controller,
    required this.mode,
    this.timeMilliseconds,
  });

  /// Along the rail, +x is right.
  final double cartPositionMeters;
  final double cartVelocityMetersPerSecond;

  /// 0 is upright, wrapped to (-pi, pi]; positive tips the rod toward +x.
  final double rodAngleRadians;
  final double rodAngularVelocityRadiansPerSecond;
  final double targetCartPositionMeters;
  final ControllerKind controller;
  final PendulumMode mode;

  /// Only the built-in simulator fills it; null means unknown.
  final int? timeMilliseconds;
}

/// Wraps an angle to (-pi, pi].
double wrapRadians(double radians) {
  var wrapped = radians % (2 * math.pi);
  if (wrapped > math.pi) wrapped -= 2 * math.pi;
  return wrapped;
}
