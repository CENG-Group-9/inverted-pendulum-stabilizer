import 'package:material_ui/material_ui.dart';

import '../app/app_theme.dart';

import '../app/command_feedback.dart';

const String resetUnconfirmedText =
    'Reset sent, device does not show idle — check the rig';

/// One line under the twin: what was sent last and whether the telemetry shows its effect.
class CommandStatusLine extends StatelessWidget {
  const CommandStatusLine({
    super.key,
    required this.feedback,
    this.compact = false,
  });

  final CommandFeedback? feedback;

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
        text = current!.label == resetLabel
            ? resetUnconfirmedText
            : 'Sent: ${current.label} (no confirmation)';
        color = current.label == resetLabel ? bad : colors.onSurfaceVariant;
      case CommandFeedbackStatus.accepted:
        text = '✓ Done';
        color = good;
        trailing = current!.label;
      case CommandFeedbackStatus.blocked:
        text = current!.message ?? 'Not available right now';
        color = neon ? Colors.orange : Colors.orange.shade800;
    }
    // Nothing to report: the dark theme shows a quiet card instead of a tinted box.
    final isQuiet = current == null;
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
