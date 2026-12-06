import 'dart:async';

import 'package:flutter/services.dart';
import 'package:material_ui/material_ui.dart';

import 'app_theme.dart';

import '../logic/command_feedback.dart';
import '../logic/pendulum_session.dart';
import '../logic/target_logic.dart';
import '../communication/telemetry.dart';

/// Move, start and controller buttons that drive the pendulum through [PendulumSession].
class ControlPanel extends StatelessWidget {
  const ControlPanel({
    super.key,
    required this.session,
    this.includeReset = true,
    this.compact = false,
  });

  final PendulumSession session;

  /// Shorter button rows (44 px) and a tighter selector, for the landscape layout.
  final bool compact;

  /// False when the page shows [ResetButton] itself, pinned outside a scroll area.
  final bool includeReset;

  @override
  Widget build(BuildContext context) {
    final gap = compact ? 3.0 : Space.x2;
    // The gyro is the default way to move; the buttons are for no sensor or a gyro switched off.
    final showMoveButtons = session.showsMoveButtons;
    final controllerBlocked = session.blockedReason(
      ControlAction.selectController,
    );
    return Column(
      mainAxisSize: MainAxisSize.min,
      children: [
        if (showMoveButtons) ...[_moveRow(gap), SizedBox(height: gap)],
        _buttonRow(
          gap,
          [
            'Start',
            for (final controller in ControllerKind.values) controller.label,
          ],
          (showIcon) => [
            Expanded(
              child: ControlButton(
                label: 'Start',
                icon: Icons.play_arrow,
                showIcon: showIcon,
                style: ControlButtonStyle.primary,
                height: _buttonHeight,
                isActive: session.isRunning,
                blockedReason: session.blockedReason(ControlAction.start),
                onBlockedTap: (reason) =>
                    session.reportBlocked('Start', reason),
                onPressed: session.startBalancing,
              ),
            ),
            for (final controller in ControllerKind.values) ...[
              SizedBox(width: gap),
              Expanded(
                child: ControlButton(
                  label: controller.label,
                  icon: Icons.tune,
                  showIcon: showIcon,
                  style: ControlButtonStyle.swing,
                  height: _buttonHeight,
                  isActive: session.activeController == controller,
                  blockedReason: controllerBlocked,
                  onBlockedTap: (reason) =>
                      session.reportBlocked(controller.label, reason),
                  onPressed: () => session.selectController(controller),
                ),
              ),
            ],
          ],
        ),
        if (includeReset) ...[
          SizedBox(height: gap),
          ResetButton(session: session),
        ],
      ],
    );
  }

  /// Left / Center / Right.
  Widget _moveRow(double gap) {
    return _buttonRow(
      gap,
      const ['Left', 'Center', 'Right'],
      (showIcon) => [
        Expanded(
          child: _holdButton(
            'Left',
            Icons.arrow_back,
            HoldDirection.left,
            showIcon,
          ),
        ),
        SizedBox(width: gap),
        Expanded(
          child: ControlButton(
            label: 'Center',
            icon: Icons.adjust,
            showIcon: showIcon,
            style: ControlButtonStyle.center,
            height: _buttonHeight,
            blockedReason: session.blockedReason(ControlAction.centerTarget),
            onBlockedTap: (reason) => session.reportBlocked('Center', reason),
            onPressed: session.centerTarget,
          ),
        ),
        SizedBox(width: gap),
        Expanded(
          child: _holdButton(
            'Right',
            Icons.arrow_forward,
            HoldDirection.right,
            showIcon,
          ),
        ),
      ],
    );
  }

  double get _buttonHeight => compact ? 44 : 48;

  /// A row of equal buttons that agree on their icons: all keep them only when every label
  /// fits next to its icon, so one long label never leaves the row mixed. The fixed height
  /// also answers the portrait page's intrinsic-size queries.
  Widget _buttonRow(
    double gap,
    List<String> labels,
    List<Widget> Function(bool showIcon) children,
  ) {
    return SizedBox(
      height: _buttonHeight,
      child: LayoutBuilder(
        builder: (context, constraints) {
          final width =
              (constraints.maxWidth - gap * (labels.length - 1)) /
              labels.length;
          final showIcon = labels.every(
            (label) => ControlButton.iconFits(context, label, width),
          );
          return Row(children: children(showIcon));
        },
      ),
    );
  }

  Widget _holdButton(
    String label,
    IconData icon,
    HoldDirection direction,
    bool showIcon,
  ) {
    return ControlButton(
      label: label,
      icon: icon,
      showIcon: showIcon,
      style: ControlButtonStyle.move,
      height: _buttonHeight,
      isActive: session.holdDirection == direction,
      blockedReason: session.blockedReason(ControlAction.holdMove),
      onBlockedTap: (reason) => session.reportBlocked(label, reason),
      onPressed: () => session.startHold(direction),
      onReleased: session.stopHold,
    );
  }
}

/// The big red button (`R`: stop, clear the fault, back to idle); never blocked.
class ResetButton extends StatelessWidget {
  const ResetButton({super.key, required this.session, this.height = 64});

  final PendulumSession session;
  final double height;

  @override
  Widget build(BuildContext context) {
    return ControlButton(
      label: resetLabel,
      icon: Icons.warning_amber_rounded,
      style: ControlButtonStyle.danger,
      height: height,
      heavyHaptic: true,
      onPressed: session.reset,
    );
  }
}

/// Colour role of a button. In the dark theme `primary` is the site's one gradient button
/// (red > purple > blue), `swing` a purple tint that turns purple > blue while active, `move` a
/// blue tint, `center` and `normal` the site's plain `.btn` (Center with a purple icon), `stop` a
/// plain button with red text, `danger` solid red. The light theme keeps the original Material
/// roles: primary / swing filled, move / center / normal tonal, stop outlined, danger red.
enum ControlButtonStyle { primary, swing, move, center, stop, normal, danger }

/// A button with a visible pressed state (stronger fill and glow, slightly smaller, ripple),
/// haptic feedback, an active look for the current mode, and a desaturated look that still
/// explains itself when tapped.
///
/// With [onReleased] it is a hold button: [onPressed] runs on finger down, [onReleased] on finger up.
class ControlButton extends StatefulWidget {
  const ControlButton({
    super.key,
    required this.label,
    required this.onPressed,
    this.onReleased,
    this.onBlockedTap,
    this.blockedReason,
    this.icon,
    this.style = ControlButtonStyle.normal,
    this.isActive = false,
    this.heavyHaptic = false,
    this.height = 48,
    this.fontSize = 15,
    this.showIcon,
  });

  final String label;
  final VoidCallback onPressed;
  final VoidCallback? onReleased;

  /// Called with [blockedReason] when the button is tapped while blocked.
  final void Function(String reason)? onBlockedTap;

  /// Non-null means the button is currently not usable; it is shown greyed, not removed.
  final String? blockedReason;
  final IconData? icon;
  final ControlButtonStyle style;
  final bool isActive;
  final bool heavyHaptic;
  final double height;
  final double fontSize;

  /// Whether [icon] is shown; a row sets it so its buttons agree. Null lets the button decide
  /// from its own width. The check mark of the active mode always shows.
  final bool? showIcon;

  /// Scale while the finger is down.
  static const double pressedScale = 0.94;

  /// Label style of a button.
  static TextStyle labelStyle({
    required double fontSize,
    required bool bold,
    required bool danger,
    Color? color,
  }) => TextStyle(
    fontFamily: displayFont,
    fontSize: fontSize,
    fontWeight: bold ? FontWeight.w700 : FontWeight.w600,
    letterSpacing: danger ? 1.5 : 0.3,
    color: color,
  );

  /// Whether [label] fits next to its icon in a button [width] pixels wide. Measured bold, so
  /// the answer does not flip when a button becomes active.
  static bool iconFits(
    BuildContext context,
    String label,
    double width, {
    double fontSize = 15,
  }) {
    final painter = TextPainter(
      text: TextSpan(
        text: label,
        style: labelStyle(fontSize: fontSize, bold: true, danger: false),
      ),
      textDirection: TextDirection.ltr,
      textScaler: MediaQuery.textScalerOf(context),
      maxLines: 1,
    )..layout();
    final needed = painter.width + iconSizeFor(fontSize) + 6 + 16;
    painter.dispose();
    return needed <= width;
  }

  /// Icon size next to a label of [fontSize].
  static double iconSizeFor(double fontSize) => fontSize + 5;

  @override
  State<ControlButton> createState() => _ControlButtonState();
}

class _ControlButtonState extends State<ControlButton> {
  bool _isPressed = false;
  bool _pressStartedBlocked = false;

  bool get _isHold => widget.onReleased != null;

  void _haptic() {
    final feedback = widget.heavyHaptic
        ? HapticFeedback.heavyImpact()
        : HapticFeedback.lightImpact();
    // Devices or tests without a vibration channel just ignore it.
    unawaited(feedback.catchError((Object _) {}));
  }

  void _handlePointerDown(PointerDownEvent event) {
    setState(() => _isPressed = true);
    final reason = widget.blockedReason;
    _pressStartedBlocked = reason != null;
    if (reason != null) {
      widget.onBlockedTap?.call(reason);
      return;
    }
    _haptic();
    if (_isHold) widget.onPressed();
  }

  void _handlePointerEnd(PointerEvent event) {
    if (_isPressed) setState(() => _isPressed = false);
    if (_isHold && !_pressStartedBlocked) widget.onReleased?.call();
    _pressStartedBlocked = false;
  }

  /// Tap completed on the button (not for hold buttons, which act on finger down).
  void _handleTap() {
    if (!_isHold && widget.blockedReason == null) widget.onPressed();
  }

  @override
  void dispose() {
    // A hold button that disappears while pressed must not leave the target moving.
    if (_isPressed && _isHold && !_pressStartedBlocked) {
      widget.onReleased?.call();
    }
    super.dispose();
  }

  /// The original Material look of the light theme: filled, tonal, outlined and danger.
  _ButtonLook _plainLook(ColorScheme colors) {
    final style = widget.style;
    final isDanger = style == ControlButtonStyle.danger;
    Color background;
    Color foreground;
    BorderSide? border;
    switch (style) {
      case ControlButtonStyle.primary:
      case ControlButtonStyle.swing:
        background = colors.primaryContainer;
        foreground = colors.onPrimaryContainer;
      case ControlButtonStyle.move:
      case ControlButtonStyle.center:
      case ControlButtonStyle.normal:
        background = colors.secondaryContainer;
        foreground = colors.onSecondaryContainer;
      case ControlButtonStyle.stop:
        background = colors.surface;
        foreground = colors.primary;
        border = BorderSide(color: colors.outline);
      case ControlButtonStyle.danger:
        background = Colors.red.shade700;
        foreground = Colors.white;
    }
    if (widget.isActive && !isDanger) {
      // Current mode: strong fill, a check mark and a ring.
      background = colors.primary;
      foreground = colors.onPrimary;
      border = BorderSide(color: colors.onSurface, width: 3);
    }
    if (widget.blockedReason != null) {
      background = colors.onSurface.withValues(alpha: 0.08);
      foreground = colors.onSurface.withValues(alpha: 0.38);
      border = null;
    }
    if (_isPressed) {
      background = Color.alphaBlend(
        Colors.black.withValues(alpha: 0.22),
        background,
      );
    }
    return _ButtonLook(
      fill: background,
      foreground: foreground,
      iconColor: foreground,
      border: border == null
          ? null
          : Border.all(color: border.color, width: border.width),
    );
  }

  /// The site's look for the dark theme. One gradient primary (Start); the controller buttons are
  /// a purple tint that lights up while active; Left / Right are blue; Center and Set level are
  /// the site's plain `.btn`; RESET is solid red with a glow.
  _ButtonLook _neonLook(BalerionColors site, ColorScheme scheme) {
    final style = widget.style;
    final isActive = widget.isActive;
    final lit = _isPressed || isActive;
    final pressDarken = Colors.black.withValues(alpha: _isPressed ? 0.25 : 0);

    if (widget.blockedReason != null) {
      // Desaturated: muted text, line border, no glow.
      final foreground = site.muted.withValues(alpha: 0.7);
      return _ButtonLook(
        fill: scheme.onSurface.withValues(alpha: 0.05),
        foreground: foreground,
        iconColor: foreground,
        border: Border.all(color: site.line),
      );
    }

    List<BoxShadow> gradientGlow() => [
      BoxShadow(
        color: site.purple.withValues(alpha: isActive ? 0.9 : 0.7),
        blurRadius: 26,
        offset: const Offset(0, 8),
        spreadRadius: -10,
      ),
      if (isActive)
        BoxShadow(
          color: site.purple.withValues(alpha: 0.75),
          blurRadius: 18,
          spreadRadius: 0.5,
        ),
    ];

    Border activeRing() => Border.all(
      color: isActive ? Colors.white : Colors.transparent,
      width: isActive ? 1.5 : 1,
    );

    switch (style) {
      case ControlButtonStyle.primary:
        return _ButtonLook(
          gradient: LinearGradient(
            colors: [
              for (final c in [site.red, site.purple, site.blue])
                Color.alphaBlend(pressDarken, c),
            ],
            stops: const [0.08, 0.5, 0.92],
          ),
          foreground: Colors.white,
          iconColor: Colors.white,
          border: activeRing(),
          glow: gradientGlow(),
        );
      case ControlButtonStyle.swing:
        if (lit) {
          return _ButtonLook(
            gradient: LinearGradient(
              colors: [
                for (final c in [site.purple, site.blue])
                  Color.alphaBlend(pressDarken, c),
              ],
            ),
            foreground: Colors.white,
            iconColor: Colors.white,
            border: activeRing(),
            glow: gradientGlow(),
          );
        }
        final tint = Color.alphaBlend(
          Colors.white.withValues(alpha: 0.3),
          site.purple,
        );
        return _ButtonLook(
          fill: site.purple.withValues(alpha: 0.15),
          foreground: tint,
          iconColor: tint,
          border: Border.all(color: site.purple.withValues(alpha: 0.7)),
        );
      case ControlButtonStyle.move:
        final foreground = Color.alphaBlend(
          Colors.white.withValues(alpha: 0.2),
          site.blue,
        );
        return _ButtonLook(
          fill: site.blue.withValues(alpha: lit ? 0.38 : 0.15),
          foreground: foreground,
          iconColor: foreground,
          border: Border.all(
            color: site.blue.withValues(alpha: lit ? 1 : 0.7),
            width: lit ? 1.5 : 1,
          ),
          glow: lit ? site.glow(site.blue, blur: 20, alpha: 0.6) : const [],
        );
      case ControlButtonStyle.center:
      case ControlButtonStyle.normal:
        final isCenter = style == ControlButtonStyle.center;
        final accent = isCenter ? site.purple : site.text;
        return _ButtonLook(
          fill: _isPressed
              ? Color.alphaBlend(accent.withValues(alpha: 0.14), site.surface)
              : site.surface,
          foreground: site.text,
          iconColor: isCenter
              ? Color.alphaBlend(
                  Colors.white.withValues(alpha: 0.25),
                  site.purple,
                )
              : site.text,
          border: Border.all(
            color: _isPressed ? accent.withValues(alpha: 0.8) : site.line,
            width: _isPressed ? 1.5 : 1,
          ),
        );
      case ControlButtonStyle.stop:
        return _ButtonLook(
          fill: _isPressed ? site.red.withValues(alpha: 0.14) : site.surface,
          foreground: site.bad,
          iconColor: site.bad,
          border: Border.all(
            color: _isPressed ? site.red : site.line,
            width: _isPressed ? 1.5 : 1,
          ),
        );
      case ControlButtonStyle.danger:
        return _ButtonLook(
          fill: _isPressed
              ? Color.alphaBlend(Colors.black.withValues(alpha: 0.22), site.red)
              : site.red,
          foreground: Colors.white,
          iconColor: Colors.white,
          border: Border.all(
            color: Colors.white.withValues(alpha: _isPressed ? 0.5 : 0.18),
          ),
          glow: site.glow(site.red, blur: 28, alpha: _isPressed ? 0.85 : 0.6),
        );
    }
  }

  @override
  Widget build(BuildContext context) {
    final scheme = Theme.of(context).colorScheme;
    final site = BalerionColors.of(context);
    final isBlocked = widget.blockedReason != null;
    final isDanger = widget.style == ControlButtonStyle.danger;
    final look = site.neon ? _neonLook(site, scheme) : _plainLook(scheme);

    final textStyle = ControlButton.labelStyle(
      fontSize: isDanger ? 22 : widget.fontSize,
      bold: isDanger || widget.isActive,
      danger: isDanger,
      color: look.foreground,
    );
    final radius = BorderRadius.circular(12);
    final showCheck = widget.isActive && !isDanger && !isBlocked;
    final leadIcon = showCheck ? Icons.check_circle : widget.icon;
    final iconSize = ControlButton.iconSizeFor(widget.fontSize);
    final textScaler = MediaQuery.textScalerOf(context);
    return Semantics(
      button: true,
      selected: widget.isActive,
      enabled: !isBlocked,
      label: widget.label,
      excludeSemantics: true,
      child: AnimatedScale(
        scale: _isPressed ? ControlButton.pressedScale : 1,
        duration: const Duration(milliseconds: 80),
        child: DecoratedBox(
          key: const ValueKey('control-surface'),
          decoration: BoxDecoration(
            color: look.fill,
            gradient: look.gradient,
            borderRadius: radius,
            border: look.border,
            boxShadow: look.glow,
          ),
          child: Material(
            type: MaterialType.transparency,
            borderRadius: radius,
            clipBehavior: Clip.antiAlias,
            child: Listener(
              onPointerDown: _handlePointerDown,
              onPointerUp: _handlePointerEnd,
              onPointerCancel: _handlePointerEnd,
              child: InkWell(
                onTap: _handleTap,
                borderRadius: radius,
                child: SizedBox(
                  height: widget.height,
                  child: LayoutBuilder(
                    builder: (context, constraints) {
                      // A narrow button drops its icon before the label has to shrink, so the
                      // buttons of a row keep one type size.
                      // The check mark of the active mode always stays.
                      var withIcon = leadIcon != null;
                      final rowChoice = widget.showIcon;
                      if (withIcon && !showCheck && rowChoice != null) {
                        withIcon = rowChoice;
                      } else if (withIcon &&
                          !showCheck &&
                          constraints.hasBoundedWidth) {
                        final painter = TextPainter(
                          text: TextSpan(text: widget.label, style: textStyle),
                          textDirection: TextDirection.ltr,
                          textScaler: textScaler,
                          maxLines: 1,
                        )..layout();
                        final needed = painter.width + iconSize + 6 + 16;
                        painter.dispose();
                        withIcon = needed <= constraints.maxWidth;
                      }
                      return Center(
                        child: FittedBox(
                          fit: BoxFit.scaleDown,
                          child: Padding(
                            padding: const EdgeInsets.symmetric(horizontal: 6),
                            child: Row(
                              mainAxisSize: MainAxisSize.min,
                              children: [
                                if (withIcon) ...[
                                  Icon(
                                    leadIcon,
                                    size: iconSize,
                                    color: look.iconColor,
                                  ),
                                  const SizedBox(width: 6),
                                ],
                                Text(widget.label, style: textStyle),
                              ],
                            ),
                          ),
                        ),
                      );
                    },
                  ),
                ),
              ),
            ),
          ),
        ),
      ),
    );
  }
}

/// Fill (or gradient), text and icon colours, border and glow of one button state.
class _ButtonLook {
  const _ButtonLook({
    this.fill,
    this.gradient,
    required this.foreground,
    required this.iconColor,
    this.border,
    this.glow = const [],
  });

  final Color? fill;
  final Gradient? gradient;
  final Color foreground;
  final Color iconColor;
  final Border? border;
  final List<BoxShadow> glow;
}
