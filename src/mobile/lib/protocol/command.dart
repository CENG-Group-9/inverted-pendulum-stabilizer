enum CommandKind {
  swingUp('swing_up'),
  holdUpright('hold_upright'),
  setTarget('set_target'),
  drive('drive'),
  idle('idle'),
  emergencyStop('emergency_stop');

  const CommandKind(this.wireName);

  final String wireName;

  static CommandKind? fromWireName(String? wireName) {
    for (final kind in values) {
      if (kind.wireName == wireName) return kind;
    }
    return null;
  }
}

/// Phone to device command. `set_target` and `drive` are the only ones with an extra field.
class Command {
  const Command._(
    this.id,
    this.kind, {
    this.targetCartPositionMeters,
    this.velocityMetersPerSecond,
  });

  const Command.swingUp(int id) : this._(id, CommandKind.swingUp);
  const Command.holdUpright(int id) : this._(id, CommandKind.holdUpright);
  const Command.idle(int id) : this._(id, CommandKind.idle);
  const Command.emergencyStop(int id) : this._(id, CommandKind.emergencyStop);
  const Command.setTarget(int id, double targetCartPositionMeters)
    : this._(
        id,
        CommandKind.setTarget,
        targetCartPositionMeters: targetCartPositionMeters,
      );
  const Command.drive(int id, double velocityMetersPerSecond)
    : this._(
        id,
        CommandKind.drive,
        velocityMetersPerSecond: velocityMetersPerSecond,
      );

  final int id;
  final CommandKind kind;
  final double? targetCartPositionMeters;
  final double? velocityMetersPerSecond;

  /// False for a `set_target` or `drive` with a NaN or infinite value: such a command is never sent.
  bool get hasSendableTarget => switch (kind) {
    CommandKind.setTarget => targetCartPositionMeters?.isFinite ?? false,
    CommandKind.drive => velocityMetersPerSecond?.isFinite ?? false,
    _ => true,
  };

  /// Parses a command line (used in tests); null if invalid.
  static Command? tryDecode(String text) {
    final fields = text.trim().split(',');
    if (fields.length < 2) return null;
    final kind = CommandKind.fromWireName(fields[0]);
    final id = int.tryParse(fields[1]);
    if (kind == null || id == null) return null;
    if (kind == CommandKind.setTarget) {
      if (fields.length != 3) return null;
      final target = double.tryParse(fields[2]);
      if (target == null || !target.isFinite) return null;
      return Command.setTarget(id, target);
    }
    if (kind == CommandKind.drive) {
      if (fields.length != 3) return null;
      final velocity = double.tryParse(fields[2]);
      if (velocity == null || !velocity.isFinite) return null;
      return Command.drive(id, velocity);
    }
    return fields.length == 2 ? Command._(id, kind) : null;
  }

  /// One text line: `set_target,<id>,<meters, 4 decimals>`, `drive,<id>,<meters per second, 4 decimals>`
  /// or `<command>,<id>`, ending with a newline.
  String encode() {
    final value = switch (kind) {
      CommandKind.setTarget => targetCartPositionMeters,
      CommandKind.drive => velocityMetersPerSecond,
      _ => null,
    };
    if (value == null) return '${kind.wireName},$id\n';
    final text = value.toStringAsFixed(4);
    return '${kind.wireName},$id,${text == '-0.0000' ? '0.0000' : text}\n';
  }

  @override
  String toString() => encode();
}

/// Hands out increasing command ids.
class CommandIdGenerator {
  int _lastId = 0;

  int next() => ++_lastId;
}

/// `heartbeat` line, sent every 200 ms.
const String heartbeatLine = 'heartbeat\n';
