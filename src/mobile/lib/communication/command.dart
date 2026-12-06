import 'telemetry.dart';

enum CommandKind {
  start('S'),
  reset('R'),
  selectController('C'),
  setTarget('T');

  const CommandKind(this.wireName);

  final String wireName;
}

/// Phone to device command: `S`, `R`, `C,<controller>` or `T,<target meters>`.
class Command {
  const Command._(this.kind, {this.controller, this.targetCartPositionMeters});

  const Command.start() : this._(CommandKind.start);
  const Command.reset() : this._(CommandKind.reset);
  const Command.selectController(ControllerKind controller)
    : this._(CommandKind.selectController, controller: controller);
  const Command.setTarget(double targetCartPositionMeters)
    : this._(
        CommandKind.setTarget,
        targetCartPositionMeters: targetCartPositionMeters,
      );

  final CommandKind kind;
  final ControllerKind? controller;
  final double? targetCartPositionMeters;

  /// False for a `T` with a NaN or infinite target: such a command is never sent.
  bool get hasSendableTarget =>
      kind != CommandKind.setTarget ||
      (targetCartPositionMeters?.isFinite ?? false);

  /// Parses a command line (used in tests); null if invalid.
  static Command? tryDecode(String text) {
    final fields = text.trim().split(',');
    switch (fields[0]) {
      case 'S':
        return fields.length == 1 ? const Command.start() : null;
      case 'R':
        return fields.length == 1 ? const Command.reset() : null;
      case 'C':
        if (fields.length != 2) return null;
        final controller = ControllerKind.fromCode(int.tryParse(fields[1]));
        return controller == null ? null : Command.selectController(controller);
      case 'T':
        if (fields.length != 2) return null;
        final target = double.tryParse(fields[1]);
        if (target == null || !target.isFinite) return null;
        return Command.setTarget(target);
      default:
        return null;
    }
  }

  /// One text line ending with a newline; the target has 4 decimals, never `-0.0000`.
  String encode() {
    switch (kind) {
      case CommandKind.start:
      case CommandKind.reset:
        return '${kind.wireName}\n';
      case CommandKind.selectController:
        return '${kind.wireName},${controller!.code}\n';
      case CommandKind.setTarget:
        final text = targetCartPositionMeters!.toStringAsFixed(4);
        return '${kind.wireName},${text == '-0.0000' ? '0.0000' : text}\n';
    }
  }

  @override
  String toString() => encode();
}
