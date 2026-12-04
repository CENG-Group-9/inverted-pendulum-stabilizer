import 'package:material_ui/material_ui.dart';

import '../app/app_theme.dart';

import '../app/command_feedback.dart';

/// Reason for a rejected command (`ack.reason` from the firmware), without a prefix.
String? rejectionReasonText(String? reason) {
  switch (reason) {
    case 'rod_not_upright':
      return 'rod not upright';
    case 'not_stabilizing':
      return 'switch to balancing first (Hold upright)';
    case 'not_idle':
      return 'press Stop first to go idle';
    case 'not_available':
      return 'not enabled on the rig yet';
    case 'bad_value':
      return 'value out of range';
    case 'unknown_command':
      return 'the rig does not know this command';
    case null:
      return null;
    default:
      return reason;
  }
}

/// "Driving left 0.20 m/s" for a drive velocity (negative is left).
String drivingText(double velocityMetersPerSecond) =>
    'Driving ${velocityMetersPerSecond < 0 ? 'left' : 'right'} '
    '${velocityMetersPerSecond.abs().toStringAsFixed(2)} m/s';

const String driveStoppedText = 'Drive stopped';

const String emergencyStopUnconfirmedText =
    'Emergency stop sent, device does not confirm — check the rig';

/// One line under the twin: what was sent last and what the ESP32 answered.
class CommandStatusLine extends StatelessWidget {
  const CommandStatusLine({
    super.key,
    required this.feedback,
    this.drivingVelocityMetersPerSecond,
    this.driveJustStopped = false,
    this.compact = false,
  });

  final CommandFeedback? feedback;

  /// Velocity of a running drive; shown instead of the last command (a blocked message wins).
  final double? drivingVelocityMetersPerSecond;

  /// A drive ended a moment ago; shown instead of the last command.
  final bool driveJustStopped;

  /// One line instead of two, for the landscape layout.
  final bool compact;

  static const double _fontSize = 14;
  static const double _lineHeightFactor = 1.3;
  static const StrutStyle _strut = StrutStyle(
    fontSize: _fontSize,
    height: _lineHeightFactor,
    forceStrutHeight: true,
  );

  @override
  Widget build(BuildContext context) {
    final current = feedback;
    final colors = Theme.of(context).colorScheme;
    final site = BalerionColors.of(context);
    final neon = site.neon;
    // The light theme keeps the original colours; the dark one uses the site's.
    final good = neon ? site.good : Colors.green.shade700;
    final bad = neon ? site.bad : Colors.red.shade700;
    String text;
    Color color;
    String? trailing;
    switch (current?.status) {
      case null:
        text = 'No command sent yet';
        color = colors.onSurfaceVariant;
      case CommandFeedbackStatus.sent:
        text = 'Sent: ${current!.label}';
        color = colors.onSurface;
      case CommandFeedbackStatus.unconfirmed:
        text = current!.label == emergencyStopLabel
            ? emergencyStopUnconfirmedText
            : 'Sent: ${current.label} (no confirmation)';
        color = current.label == emergencyStopLabel
            ? bad
            : colors.onSurfaceVariant;
      case CommandFeedbackStatus.accepted:
        text = '✓ Accepted';
        color = good;
        trailing = current!.label;
      case CommandFeedbackStatus.rejected:
        final reason = rejectionReasonText(current!.message);
        text = reason == null ? '✗ Rejected' : '✗ Rejected: $reason';
        color = bad;
        trailing = current.label;
      case CommandFeedbackStatus.blocked:
        text = current!.message ?? 'Not available right now';
        color = neon ? Colors.orange : Colors.orange.shade800;
    }
    // Nothing to report: the dark theme shows a quiet card instead of a tinted box.
    var isQuiet = current == null;
    final driving = drivingVelocityMetersPerSecond;
    if (current?.status != CommandFeedbackStatus.blocked &&
        current?.label != emergencyStopLabel) {
      if (driving != null) {
        text = drivingText(driving);
        color = neon ? site.blue : colors.primary;
        trailing = null;
        isQuiet = false;
      } else if (driveJustStopped) {
        text = driveStoppedText;
        color = colors.onSurfaceVariant;
        trailing = null;
        isQuiet = true;
      }
    }
    final lineCount = compact ? 1 : 2;
    // Fixed height for two lines at the current text scale, whatever the message, so the
    // twin above never resizes.
    final lineHeight = MediaQuery.textScalerOf(context)
        .scale(_fontSize * _lineHeightFactor);
    final BoxDecoration decoration;
    if (!neon) {
      decoration = BoxDecoration(
        color: color.withValues(alpha: 0.1),
        borderRadius: BorderRadius.circular(8),
      );
    } else if (isQuiet) {
      decoration = BoxDecoration(
        color: site.surface,
        borderRadius: BorderRadius.circular(12),
        border: Border.all(color: site.line),
      );
    } else {
      decoration = BoxDecoration(
        color: Color.alphaBlend(color.withValues(alpha: 0.1), site.surface),
        borderRadius: BorderRadius.circular(12),
        border: Border.all(color: color.withValues(alpha: 0.45)),
      );
    }
    return Container(
      key: const ValueKey('command-status-line'),
      width: double.infinity,
      height: lineCount * lineHeight + (compact ? 8 : 12),
      alignment: Alignment.centerLeft,
      padding: EdgeInsets.symmetric(
        horizontal: neon ? Space.x3 : 10,
        // The dark card's 1 px border takes one pixel of the padding.
        vertical: neon ? (compact ? 3 : 5) : (compact ? 4 : 6),
      ),
      decoration: decoration,
      child: Row(
        children: [
          Flexible(
            child: Text(
              text,
              maxLines: lineCount,
              overflow: TextOverflow.ellipsis,
              strutStyle: _strut,
              style: TextStyle(
                color: color,
                fontFamily: bodyFont,
                fontWeight: neon && isQuiet ? FontWeight.w500 : FontWeight.w600,
                fontSize: _fontSize,
                height: _lineHeightFactor,
              ),
            ),
          ),
          if (trailing != null) ...[
            const SizedBox(width: 8),
            Text(
              trailing,
              maxLines: 1,
              overflow: TextOverflow.ellipsis,
              style: TextStyle(
                color: colors.onSurfaceVariant,
                fontSize: _fontSize,
                height: _lineHeightFactor,
              ),
            ),
          ],
        ],
      ),
    );
  }
}
