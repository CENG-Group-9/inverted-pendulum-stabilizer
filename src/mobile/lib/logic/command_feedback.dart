/// Button and status-line label of the reset command; logic compares against this, not display text.
const String resetLabel = 'RESET';

/// Where the last button command stands, shown in the status line under the twin.
/// `unconfirmed`: sent, but the telemetry has not shown its effect yet.
enum CommandFeedbackStatus { sent, unconfirmed, accepted, blocked }

class CommandFeedback {
  const CommandFeedback({
    required this.label,
    required this.status,
    this.message,
  });

  /// Button name, e.g. "Start".
  final String label;
  final CommandFeedbackStatus status;

  /// Reason for `blocked`.
  final String? message;

  CommandFeedback copyWith({CommandFeedbackStatus? status, String? message}) =>
      CommandFeedback(
        label: label,
        status: status ?? this.status,
        message: message ?? this.message,
      );
}
