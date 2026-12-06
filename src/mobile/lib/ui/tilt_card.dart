import 'package:material_ui/material_ui.dart';

import '../app/app_theme.dart';

import '../app/pendulum_session.dart';
import '../control/target_logic.dart';
import '../protocol/physical_constants.dart';
import 'control_panel.dart';

const String tiltUnavailableText = 'Gyro not available — use the buttons';

/// The same message, short enough for the one-row landscape card.
const String tiltUnavailableShortText = 'No gyro';

const String activateGyroLabel = 'Activate gyro';
const String deactivateGyroLabel = 'Deactivate gyro';

/// Main control: the gyro button and a live bar of phone roll and the target it maps to. While
/// the gyro is off, the Left / Center / Right buttons of [ControlPanel] take over.
class TiltCard extends StatelessWidget {
  const TiltCard({super.key, required this.session, this.compact = false});

  final PendulumSession session;

  /// One row (gyro button, short text) for the landscape layout.
  final bool compact;

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    final site = BalerionColors.of(context);
    final neon = site.neon;
    final status = session.tiltSensorStatus;
    final isAvailable = status == TiltSensorStatus.available;
    final isUnavailable = status == TiltSensorStatus.unavailable;
    final isOn = session.tiltEnabled;
    final rollDegrees = session.tiltRollDegrees;
    // In idle the roll sets a drive speed, otherwise a target position.
    final isDrive = session.usesDirectDrive;
    final targetMeters = session.tiltTargetMeters;
    final driveVelocity = session.tiltDriveVelocityMetersPerSecond;
    final outputValue = isDrive ? driveVelocity : targetMeters;
    final outputFraction = isDrive
        ? (driveVelocity == null
              ? null
              : driveVelocity / session.driveSpeedMetersPerSecond)
        : (targetMeters == null ? null : targetMeters / targetLimitMeters);

    final String detailText;
    if (isUnavailable) {
      detailText = compact ? tiltUnavailableShortText : tiltUnavailableText;
    } else if (!isAvailable || rollDegrees == null || outputValue == null) {
      detailText = 'Checking gyro...';
    } else if (isDrive) {
      detailText =
          'Roll ${_signed(rollDegrees, 1)}°  →  Speed ${_signed(outputValue, 2)} m/s';
    } else {
      detailText =
          'Roll ${_signed(rollDegrees, 1)}°  →  Target ${_signed(outputValue, 3)} m';
    }

    // A phone without the sensor is a normal case, not a fault: the dark theme says so in the
    // muted colour with an info mark; the light theme keeps its original error colour.
    final Color detailColor;
    if (isAvailable) {
      detailColor = neon ? site.text : colors.onSurface;
    } else if (neon) {
      detailColor = site.muted;
    } else {
      detailColor = colors.error;
    }
    final showInfoIcon = neon && !isAvailable;

    final BoxDecoration decoration = neon
        ? site.card(
            borderColor: isOn ? site.purple.withValues(alpha: 0.7) : null,
          )
        : BoxDecoration(
            color: isOn
                ? colors.primaryContainer
                : colors.surfaceContainerHighest,
            borderRadius: BorderRadius.circular(12),
            border: isOn ? Border.all(color: colors.primary, width: 2) : null,
          );

    Widget gyroButton({
      required double width,
      required double fontSize,
      required double height,
    }) {
      final label = isOn ? deactivateGyroLabel : activateGyroLabel;
      return SizedBox(
        width: width,
        child: ControlButton(
          key: const ValueKey('gyro-button'),
          label: label,
          icon: isOn ? Icons.touch_app_outlined : Icons.screen_rotation,
          style: ControlButtonStyle.normal,
          fontSize: fontSize,
          height: height,
          // Switching off always works; switching on explains why it cannot.
          blockedReason: isOn
              ? null
              : session.blockedReason(ControlAction.tilt),
          onBlockedTap: (reason) => session.reportBlocked(label, reason),
          onPressed: () => session.setTiltControl(!isOn),
        ),
      );
    }

    Widget infoIcon() => Padding(
      padding: const EdgeInsets.only(right: 6),
      child: Icon(Icons.info_outline, size: 16, color: site.muted),
    );

    if (compact) {
      final detail = isUnavailable
          ? Text(
              detailText,
              key: const ValueKey('tilt-detail'),
              maxLines: 1,
              overflow: TextOverflow.ellipsis,
              style: _detailStyle(detailColor).copyWith(fontSize: 12),
            )
          : FittedBox(
              fit: BoxFit.scaleDown,
              alignment: Alignment.centerLeft,
              child: Text(
                detailText,
                key: const ValueKey('tilt-detail'),
                maxLines: 1,
                softWrap: false,
                style: _detailStyle(detailColor),
              ),
            );
      return Container(
        key: const ValueKey('tilt-card'),
        width: double.infinity,
        padding: neon
            ? const EdgeInsets.symmetric(horizontal: 10)
            : const EdgeInsets.fromLTRB(8, 0, 8, 0),
        decoration: decoration,
        child: Row(
          children: [
            gyroButton(width: 150, fontSize: 14, height: 44),
            const SizedBox(width: Space.x2),
            if (showInfoIcon) infoIcon(),
            Expanded(child: detail),
          ],
        ),
      );
    }

    return Container(
      key: const ValueKey('tilt-card'),
      width: double.infinity,
      padding: const EdgeInsets.fromLTRB(Space.x3, 4, Space.x2, Space.x2),
      decoration: decoration,
      child: Column(
        mainAxisSize: MainAxisSize.min,
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          Row(
            children: [
              Expanded(
                child: Text(
                  'Position control',
                  maxLines: 1,
                  overflow: TextOverflow.ellipsis,
                  style: Theme.of(context).textTheme.titleSmall?.copyWith(
                    fontWeight: FontWeight.w700,
                    letterSpacing: 0.6,
                    color: neon ? site.text : colors.onSurface,
                  ),
                ),
              ),
              gyroButton(width: 176, fontSize: 15, height: 48),
            ],
          ),
          if (!isUnavailable)
            Padding(
              padding: const EdgeInsets.only(right: 4),
              child: SizedBox(
                height: 26,
                width: double.infinity,
                child: CustomPaint(
                  key: const ValueKey('tilt-bar'),
                  painter: neon
                      ? TiltBarPainter(
                          rollDegrees: rollDegrees,
                          targetFraction: outputFraction,
                          isActive: isOn,
                          trackColor: site.surface2,
                          deadZoneColor: site.muted.withValues(alpha: 0.35),
                          rollColor: site.blue,
                          targetColor: site.red,
                        )
                      : TiltBarPainter(
                          rollDegrees: rollDegrees,
                          targetFraction: outputFraction,
                          isActive: isOn,
                          trackColor: colors.outlineVariant,
                          deadZoneColor: colors.outline.withValues(alpha: 0.35),
                          rollColor: colors.primary,
                          targetColor: Colors.amber.shade700,
                        ),
                ),
              ),
            ),
          const SizedBox(height: 4),
          Row(
            children: [
              if (showInfoIcon) infoIcon(),
              Expanded(
                child: Text(
                  detailText,
                  key: const ValueKey('tilt-detail'),
                  maxLines: 1,
                  overflow: TextOverflow.ellipsis,
                  style: _detailStyle(detailColor),
                ),
              ),
            ],
          ),
        ],
      ),
    );
  }
}

TextStyle _detailStyle(Color color) => TextStyle(
  fontFamily: displayFont,
  fontSize: 14,
  fontWeight: FontWeight.w600,
  color: color,
  fontFeatures: const [FontFeature.tabularFigures()],
);

String _signed(double value, int digits) =>
    '${value >= 0 ? '+' : '-'}${value.abs().toStringAsFixed(digits)}';

/// Two thin tracks: phone roll (dead zone shaded) on top, the mapped target below.
class TiltBarPainter extends CustomPainter {
  TiltBarPainter({
    required this.rollDegrees,
    required this.targetFraction,
    required this.isActive,
    required this.trackColor,
    required this.deadZoneColor,
    required this.rollColor,
    required this.targetColor,
  });

  final double? rollDegrees;

  /// Position of the output marker on its track, -1 (full left) to 1 (full right).
  final double? targetFraction;
  final bool isActive;
  final Color trackColor;
  final Color deadZoneColor;
  final Color rollColor;
  final Color targetColor;

  @override
  void paint(Canvas canvas, Size size) {
    const trackHeight = 8.0;
    const markerRadius = 6.0;
    final left = markerRadius;
    final width = size.width - 2 * markerRadius;
    final centerX = left + width / 2;
    final rollRowY = size.height * 0.28;
    final targetRowY = size.height * 0.78;

    double xFromFraction(double fraction) => centerX + fraction * width / 2;

    final trackPaint = Paint()..color = trackColor;
    final deadZonePaint = Paint()..color = deadZoneColor;
    final deadFraction = tiltDeadZoneDegrees / tiltFullScaleDegrees;
    for (final rowY in [rollRowY, targetRowY]) {
      canvas.drawRRect(
        RRect.fromLTRBR(
          left,
          rowY - trackHeight / 2,
          left + width,
          rowY + trackHeight / 2,
          const Radius.circular(4),
        ),
        trackPaint,
      );
    }
    // Dead zone: the roll range that keeps the target at zero.
    canvas.drawRect(
      Rect.fromLTRB(
        xFromFraction(-deadFraction),
        rollRowY - trackHeight / 2,
        xFromFraction(deadFraction),
        rollRowY + trackHeight / 2,
      ),
      deadZonePaint,
    );
    canvas.drawLine(
      Offset(centerX, 0),
      Offset(centerX, size.height),
      Paint()
        ..color = deadZoneColor
        ..strokeWidth = 1.5,
    );

    final roll = rollDegrees;
    if (roll != null) {
      final fraction = (roll / tiltFullScaleDegrees).clamp(-1.0, 1.0);
      canvas.drawCircle(
        Offset(xFromFraction(fraction), rollRowY),
        markerRadius,
        Paint()
          ..color = isActive ? rollColor : rollColor.withValues(alpha: 0.5),
      );
    }
    final target = targetFraction;
    if (target != null) {
      final fraction = target.clamp(-1.0, 1.0);
      canvas.drawCircle(
        Offset(xFromFraction(fraction), targetRowY),
        markerRadius,
        Paint()
          ..color = isActive ? targetColor : targetColor.withValues(alpha: 0.5),
      );
    }
  }

  @override
  bool shouldRepaint(TiltBarPainter oldDelegate) =>
      oldDelegate.rollDegrees != rollDegrees ||
      oldDelegate.targetFraction != targetFraction ||
      oldDelegate.isActive != isActive ||
      oldDelegate.trackColor != trackColor ||
      oldDelegate.deadZoneColor != deadZoneColor ||
      oldDelegate.rollColor != rollColor ||
      oldDelegate.targetColor != targetColor;
}
