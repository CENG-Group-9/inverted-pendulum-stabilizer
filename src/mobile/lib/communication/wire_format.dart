import 'telemetry.dart';

/// Telemetry line: `x,x_dot,theta,theta_dot,target,method,state` (m, m/s, rad, rad/s, m, 0-1, 0-3).
/// Returns null on a wrong field count, a non-number, a NaN / infinite value or an unknown
/// method or state; never throws.
Telemetry? parseTelemetryLine(String line) {
  final fields = line.trim().split(',');
  if (fields.length != 7) return null;
  final values = <double>[];
  for (final field in fields.take(5)) {
    final value = double.tryParse(field.trim());
    if (value == null || !value.isFinite) return null;
    values.add(value);
  }
  final controller = ControllerKind.fromCode(int.tryParse(fields[5].trim()));
  final mode = PendulumMode.fromCode(int.tryParse(fields[6].trim()));
  if (controller == null || mode == null) return null;
  return Telemetry(
    cartPositionMeters: values[0],
    cartVelocityMetersPerSecond: values[1],
    rodAngleRadians: wrapRadians(values[2]),
    rodAngularVelocityRadiansPerSecond: values[3],
    targetCartPositionMeters: values[4],
    controller: controller,
    mode: mode,
  );
}

/// Splits one received text into lines and decodes each; empty and bad lines are skipped.
List<Telemetry> parseTelemetryMessage(String message) {
  final samples = <Telemetry>[];
  for (final line in message.split('\n')) {
    final telemetry = parseTelemetryLine(line);
    if (telemetry != null) samples.add(telemetry);
  }
  return samples;
}
