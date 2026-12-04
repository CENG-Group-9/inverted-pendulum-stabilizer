/// Button and status-line label of the emergency stop command; logic compares against this, not display text.
const String emergencyStopLabel = 'EMERGENCY STOP';

/// Where the last button command stands, shown in the status line under the twin.
/// `unconfirmed`: sent, but the device gave no ack (firmware without acks, or a lost command).
enum CommandFeedbackStatus { sent, unconfirmed, accepted, rejected, blocked }

class CommandFeedback {
  const CommandFeedback({
    required this.label,
    required this.status,
    this.id,
    this.message,
  });

  /// Button name, e.g. "Swing-up".
  final String label;
  final CommandFeedbackStatus status;

  /// Command id used to match the ack; null for blocked taps that sent nothing.
  final int? id;

  /// Reason for `rejected` and `blocked`.
  final String? message;

  CommandFeedback copyWith({CommandFeedbackStatus? status, String? message}) =>
      CommandFeedback(
        label: label,
        status: status ?? this.status,
        id: id,
        message: message ?? this.message,
      );
}
