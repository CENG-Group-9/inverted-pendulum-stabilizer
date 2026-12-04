import 'dart:math' as math;

import 'package:material_ui/material_ui.dart';

import '../app/app_theme.dart';

import '../link/pendulum_link.dart';
import '../protocol/protocol.dart';

String connectionLabel(LinkConnectionState state) {
  switch (state) {
    case LinkConnectionState.disconnected:
      return 'Not connected';
    case LinkConnectionState.connecting:
      return 'Connecting...';
    case LinkConnectionState.connected:
      return 'Connected';
  }
}

String modeLabel(PendulumMode? mode) {
  switch (mode) {
    case null:
      return '—';
    case PendulumMode.idle:
      return 'Idle';
    case PendulumMode.swingUp:
      return 'Swing-up';
    case PendulumMode.stabilize:
      return 'Balancing';
    case PendulumMode.emergencyStop:
      return 'Emergency stop';
    case PendulumMode.fault:
      return 'Fault';
  }
}

/// Colour of a mode: Idle muted, Swing-up purple, Balancing green, Emergency / Fault red.
Color modeColor(BalerionColors site, PendulumMode? mode) {
  switch (mode) {
    case null:
    case PendulumMode.idle:
      return site.muted;
    case PendulumMode.swingUp:
      return site.purple;
    case PendulumMode.stabilize:
      return site.good;
    case PendulumMode.emergencyStop:
    case PendulumMode.fault:
      return site.red;
  }
}

/// Fixed-width number: always a sign, fixed decimals (a value that rounds to zero is "+").
String signedFixed(double value, int decimals) {
  if (value.isNaN) {
    return 'NaN';
  }
  if (value.isInfinite) {
    return value < 0 ? '-∞' : '+∞';
  }
  final digits = value.abs().toStringAsFixed(decimals);
  final isZero = double.parse(digits) == 0;
  return '${value < 0 && !isZero ? '-' : '+'}$digits';
}

const double _statusFontSize = 13;
const double _statusLineHeightFactor = 1.3;

/// Smallest share of [_statusFontSize] the bar shrinks to before single cells start to shrink.
const double _minFontScale = 0.6;

TextStyle _statusStyle(double fontSize) => TextStyle(
  fontFamily: displayFont,
  fontWeight: FontWeight.w500,
  fontSize: fontSize,
  height: _statusLineHeightFactor,
  fontFeatures: const [FontFeature.tabularFigures()],
);

/// One "label value" cell. [template] is the widest value it normally shows; the layout is sized
/// from it, so the type size never jumps when a value changes.
class _Cell {
  const _Cell(
    this.label,
    this.value, {
    required this.template,
    this.chip,
    this.strong = false,
  });

  final String label;
  final String value;
  final String template;

  /// Mode colour: the dark theme draws the cell as a pill in this colour.
  final Color? chip;
  final bool strong;
}

/// Connection, mode, controller and numeric telemetry. The layout is fixed: its height
/// depends only on the text scale, never on the values. Every cell uses one type size, picked so
/// the widest row fits; dark labels are muted and values bright.
class StatusBar extends StatelessWidget {
  const StatusBar({
    super.key,
    required this.connectionState,
    required this.telemetry,
    this.targetMeters,
    this.showConnection = true,
    this.compact = false,
  });

  final LinkConnectionState connectionState;
  final Telemetry? telemetry;

  /// Target to show when the device reports none (the phone's own last `set_target`).
  final double? targetMeters;

  /// False hides the connection dot and label (the simulation is always connected).
  final bool showConnection;

  /// Two rows (connection, mode / position, target, angle) for the landscape layout.
  final bool compact;

  static const double _cellGap = 8;
  static const double _chipPadding = 8;

  @override
  Widget build(BuildContext context) {
    final current = telemetry;
    final site = BalerionColors.of(context);
    final connectionColor = switch (connectionState) {
      LinkConnectionState.connected => site.neon ? site.good : Colors.green,
      LinkConnectionState.connecting => Colors.orange,
      LinkConnectionState.disconnected => site.neon ? site.red : Colors.red,
    };
    String value(double? v, int decimals, String unit) =>
        v == null ? '—' : '${signedFixed(v, decimals)} $unit';
    final mode = current?.mode;
    final connection = _Cell(
      '',
      connectionLabel(connectionState),
      template: connectionLabel(LinkConnectionState.disconnected),
    );
    final modeCell = _Cell(
      'Mode: ',
      modeLabel(mode),
      template: modeLabel(PendulumMode.stabilize),
      chip: site.neon ? modeColor(site, mode) : null,
      strong: site.neon,
    );
    final position = current?.cartPositionMeters;
    final target = current?.targetCartPositionMeters ?? targetMeters;
    final angle = current?.rodAngleRadians;

    final List<List<_Cell>> rows;
    if (compact) {
      rows = [
        [if (showConnection) connection, modeCell],
        [
          _Cell('Pos ', value(position, 3, 'm'), template: '-0.000 m'),
          _Cell('Target ', value(target, 3, 'm'), template: '-0.000 m'),
          _Cell('Ang ', value(angle, 3, 'rad'), template: '-0.000 rad'),
        ],
      ];
    } else {
      rows = [
        [
          if (showConnection) connection,
          modeCell,
          _Cell(
            'Controller: ',
            current?.controller?.wireName.toUpperCase() ?? '—',
            template: 'LQR',
          ),
        ],
        [
          _Cell('Position ', value(position, 3, 'm'), template: '-0.000 m'),
          _Cell(
            'Target position ',
            value(target, 3, 'm'),
            template: '-0.000 m',
          ),
        ],
        [
          _Cell('Angle ', value(angle, 3, 'rad'), template: '-0.000 rad'),
          _Cell(
            'Angular speed ',
            value(current?.rodAngularVelocityRadiansPerSecond, 2, 'rad/s'),
            template: '-00.00 rad/s',
          ),
        ],
      ];
    }

    final textScaler = MediaQuery.textScalerOf(context);
    final lineHeight = textScaler.scale(
      _statusFontSize * _statusLineHeightFactor,
    );
    final dotSize = compact ? 10.0 : 12.0;
    final dotWidth = dotSize + (compact ? 4 : 6);
    final rowGap = compact ? 2.0 : Space.x1;

    // A fixed height (it never depends on the values) also answers intrinsic-size queries from
    // the portrait page, which a LayoutBuilder cannot.
    final contentHeight = rows.length * lineHeight + (rows.length - 1) * rowGap;
    final content = SizedBox(
      height: contentHeight,
      child: LayoutBuilder(
        builder: (context, constraints) {
          final measureStyle = _statusStyle(_statusFontSize)
              .copyWith(fontWeight: FontWeight.w600);
          double natural(_Cell cell) {
            final painter = TextPainter(
              text: TextSpan(
                text: '${cell.label}${cell.template}',
                style: measureStyle,
              ),
              textDirection: TextDirection.ltr,
              textScaler: textScaler,
              maxLines: 1,
            )..layout();
            final width = painter.width;
            painter.dispose();
            return width + (cell.chip == null ? 0 : 2 * _chipPadding);
          }

          final widths = [
            for (final row in rows) [for (final cell in row) natural(cell)],
          ];
          // One type size for the whole bar: the widest row decides.
          var scale = 1.0;
          if (constraints.hasBoundedWidth) {
            for (var r = 0; r < rows.length; r++) {
              final fixed =
                  _cellGap * (rows[r].length - 1) +
                  (r == 0 && showConnection ? dotWidth : 0);
              final total = widths[r].fold(0.0, (a, b) => a + b);
              if (total > 0) {
                scale = math.min(scale, (constraints.maxWidth - fixed) / total);
              }
            }
          }
          final fontSize =
              _statusFontSize * scale.clamp(_minFontScale, 1.0).toDouble();

          Widget row(int index) {
            final cells = rows[index];
            return SizedBox(
              height: lineHeight,
              child: Row(
                children: [
                  if (index == 0 && showConnection) ...[
                    Icon(Icons.circle, size: dotSize, color: connectionColor),
                    SizedBox(width: dotWidth - dotSize),
                  ],
                  for (var i = 0; i < cells.length; i++) ...[
                    if (i > 0) const SizedBox(width: _cellGap),
                    Expanded(
                      flex: math.max(1, (widths[index][i] * 10).round()),
                      child: _cellView(context, site, cells[i], fontSize),
                    ),
                  ],
                ],
              ),
            );
          }

          return Column(
            crossAxisAlignment: CrossAxisAlignment.start,
            children: [
              for (var i = 0; i < rows.length; i++) ...[
                if (i > 0) SizedBox(height: rowGap),
                row(i),
              ],
            ],
          );
        },
      ),
    );

    final padding = compact
        ? const EdgeInsets.symmetric(horizontal: 10, vertical: 3)
        : const EdgeInsets.symmetric(horizontal: Space.x3, vertical: Space.x2);
    if (!site.neon) {
      // The original light look: a plain Material card.
      return Card(
        margin: EdgeInsets.zero,
        child: Padding(padding: padding, child: content),
      );
    }
    return DecoratedBox(
      decoration: site.card(),
      child: Padding(padding: padding, child: content),
    );
  }

  /// A cell at the bar's type size; a value wider than its template shrinks alone.
  Widget _cellView(
    BuildContext context,
    BalerionColors site,
    _Cell cell,
    double fontSize,
  ) {
    final base = _statusStyle(fontSize);
    final chip = cell.chip;
    // The dark theme keeps the label muted and the value bright.
    final label = cell.label.isEmpty
        ? null
        : TextSpan(
            text: cell.label,
            style: base.copyWith(color: site.neon ? site.muted : null),
          );
    final valueColor = chip ?? (site.neon ? site.text : null);
    final text = Text.rich(
      TextSpan(
        children: [
          ?label,
          TextSpan(
            text: cell.value,
            style: base.copyWith(
              color: valueColor,
              fontWeight: cell.strong
                  ? FontWeight.w700
                  : (site.neon ? FontWeight.w600 : FontWeight.w500),
            ),
          ),
        ],
      ),
      maxLines: 1,
      softWrap: false,
    );
    final fitted = FittedBox(
      fit: BoxFit.scaleDown,
      alignment: Alignment.centerLeft,
      child: text,
    );
    if (chip == null) {
      return Align(alignment: Alignment.centerLeft, child: fitted);
    }
    return Align(
      alignment: Alignment.centerLeft,
      child: DecoratedBox(
        decoration: BoxDecoration(
          color: chip.withValues(alpha: 0.14),
          borderRadius: BorderRadius.circular(999),
          border: Border.all(color: chip.withValues(alpha: 0.55)),
        ),
        child: Padding(
          padding: const EdgeInsets.symmetric(horizontal: _chipPadding - 1),
          child: fitted,
        ),
      ),
    );
  }
}
