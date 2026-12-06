import 'ack.dart';
import 'telemetry.dart';

/// One decoded line from the device.
sealed class DeviceLine {
  const DeviceLine();
}

class TelemetryLine extends DeviceLine {
  const TelemetryLine(this.telemetry);

  final Telemetry telemetry;
}

class AckLine extends DeviceLine {
  const AckLine(this.ack);

  final Ack ack;
}

class ModeLine extends DeviceLine {
  const ModeLine(this.mode);

  final PendulumMode mode;
}

class FaultLine extends DeviceLine {
  const FaultLine(this.name);

  final String name;
}

/// Team telemetry line: `cart_position_meters,cart_velocity_meters_per_second,rod_angle_radians,rod_angular_velocity_radians_per_second`.
/// Returns null on a wrong field count, a non-number or a NaN / infinite value; never throws.
Telemetry? parseTelemetryLine(String line) {
  final fields = line.trim().split(',');
  if (fields.length != 4) return null;
  final values = <double>[];
  for (final field in fields) {
    final value = double.tryParse(field.trim());
    if (value == null || !value.isFinite) return null;
    values.add(value);
  }
  return Telemetry(
    cartPositionMeters: values[0],
    cartVelocityMetersPerSecond: values[1],
    rodAngleRadians: wrapRadians(values[2]),
    rodAngularVelocityRadiansPerSecond: values[3],
  );
}

/// Decodes one line: telemetry (does not start with a letter) or a tagged message
/// (starts with a letter: `ack`, `mode`, `fault`). Unknown tags and bad lines give null.
DeviceLine? parseDeviceLine(String line) {
  final text = line.trim();
  if (text.isEmpty) return null;
  if (!_startsWithLetter(text)) {
    final telemetry = parseTelemetryLine(text);
    return telemetry == null ? null : TelemetryLine(telemetry);
  }
  final fields = text.split(',');
  switch (fields[0]) {
    case 'ack':
      return _parseAck(fields);
    case 'mode':
      if (fields.length != 2) return null;
      final mode = PendulumMode.fromWireName(fields[1].trim());
      return mode == null ? null : ModeLine(mode);
    case 'fault':
      if (fields.length != 2 || fields[1].trim().isEmpty) return null;
      return FaultLine(fields[1].trim());
    default:
      return null;
  }
}

bool _startsWithLetter(String text) {
  final code = text.codeUnitAt(0) | 0x20;
  return code >= 0x61 && code <= 0x7a;
}

/// `ack,<id>,1` or `ack,<id>,0,<reason>`.
AckLine? _parseAck(List<String> fields) {
  if (fields.length < 3) return null;
  final id = int.tryParse(fields[1].trim());
  final accepted = switch (fields[2].trim()) {
    '1' => true,
    '0' => false,
    _ => null,
  };
  if (id == null || accepted == null) return null;
  final reason = fields.length > 3 ? fields.sublist(3).join(',').trim() : '';
  return AckLine(
    Ack(id: id, accepted: accepted, reason: reason.isEmpty ? null : reason),
  );
}

/// Splits one WebSocket text message into lines and decodes each; empty and bad lines are skipped.
List<DeviceLine> parseDeviceMessage(String message) {
  final lines = <DeviceLine>[];
  for (final text in message.split('\n')) {
    final line = parseDeviceLine(text);
    if (line != null) lines.add(line);
  }
  return lines;
}
