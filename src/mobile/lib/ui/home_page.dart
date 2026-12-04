import 'dart:async';
import 'dart:math' as math;

import 'package:flutter/services.dart';
import 'package:material_ui/material_ui.dart';

import '../app/app_theme.dart';
import '../app/pendulum_session.dart';
import '../protocol/protocol.dart';
import 'command_status_line.dart';
import 'control_panel.dart';
import 'status_bar.dart';
import 'tilt_card.dart';
import 'twin_painter.dart';
import 'twin_view.dart';

/// The twin never gets smaller than this; the page scrolls instead.
const double minTwinHeight = 120;

/// Share of the width (percent) the twin takes in landscape.
const int landscapeTwinFlex = 58;

String? emergencyBannerText(EmergencyStopState state, bool isConnected) {
  switch (state) {
    case EmergencyStopState.none:
      return null;
    case EmergencyStopState.pending:
      return isConnected
          ? 'Sending emergency stop...'
          : 'Emergency stop not sent: not connected, will be sent when connected';
    case EmergencyStopState.acknowledged:
      return 'Emergency stop confirmed. Press Stop to continue.';
    case EmergencyStopState.failed:
      return 'No confirmation for the emergency stop! Stop the device physically.';
  }
}

Future<void> _systemOrientationSetter(List<DeviceOrientation> orientations) =>
    SystemChrome.setPreferredOrientations(orientations);

class HomePage extends StatefulWidget {
  const HomePage({super.key, required this.session, this.setOrientations});

  final PendulumSession session;

  /// Applies an orientation lock; defaults to [SystemChrome]. Tests inject a recorder.
  final OrientationSetter? setOrientations;

  @override
  State<HomePage> createState() => _HomePageState();
}

class _HomePageState extends State<HomePage> {
  PendulumSession get _session => widget.session;

  Orientation _reportedOrientation = Orientation.portrait;

  /// True while the rotate button holds a portrait or landscape lock (memory only).
  bool _orientationLocked = false;
  Orientation _currentOrientation = Orientation.portrait;

  void _applyOrientations(List<DeviceOrientation> orientations) {
    final setter = widget.setOrientations ?? _systemOrientationSetter;
    // Platforms that cannot lock the orientation (web) must not break the button.
    try {
      unawaited(setter(orientations).catchError((Object _) {}));
    } catch (_) {}
  }

  /// Rotates at once: portrait locks landscape, landscape locks portrait.
  void _rotate() {
    setState(() => _orientationLocked = true);
    _applyOrientations(
      _currentOrientation == Orientation.portrait
          ? landscapeOrientations
          : portraitOrientations,
    );
  }

  void _autoRotate() {
    setState(() => _orientationLocked = false);
    _applyOrientations(autoOrientations);
  }

  Widget _rotateButton() => RotateButton(
    locked: _orientationLocked,
    onRotate: _rotate,
    onAuto: _autoRotate,
  );

  /// Tells the session about a rotation after the frame, so the tilt restarts from the new orientation.
  void _reportOrientation(Orientation orientation) {
    if (orientation == _reportedOrientation) return;
    _reportedOrientation = orientation;
    WidgetsBinding.instance.addPostFrameCallback((_) {
      if (mounted) _session.setScreenOrientation(orientation);
    });
  }

  @override
  Widget build(BuildContext context) {
    // The layout follows the real size of the page, not the window metrics.
    return OrientationBuilder(
      builder: (context, orientation) {
        _reportOrientation(orientation);
        _currentOrientation = orientation;
        final isLandscape = orientation == Orientation.landscape;
        return ListenableBuilder(
          listenable: _session,
          builder: (context, _) {
            return Scaffold(
              appBar: isLandscape
                  ? null
                  : AppBar(
                      toolbarHeight: 56,
                      title: _appBarTitle(context),
                      actions: [
                        _rotateButton(),
                        const SizedBox(width: Space.x2),
                        const ThemeToggleButton(),
                        const SizedBox(width: Space.x3),
                      ],
                    ),
              body: SafeArea(
                child: Padding(
                  // Landscape is short: less vertical margin keeps everything on screen.
                  padding: isLandscape
                      ? const EdgeInsets.symmetric(horizontal: 8, vertical: 4)
                      : const EdgeInsets.all(8),
                  child: isLandscape
                      ? _buildLandscape(context)
                      : _buildPortrait(context),
                ),
              ),
            );
          },
        );
      },
    );
  }

  Widget _appBarTitle(BuildContext context) {
    final theme = Theme.of(context);
    return Column(
      mainAxisSize: MainAxisSize.min,
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        GradientTitle(
          'Balerion',
          style: theme.textTheme.titleLarge?.copyWith(
            fontSize: 20,
            height: 1.1,
            letterSpacing: 1,
          ),
        ),
        Text(
          'Inverted Pendulum',
          maxLines: 1,
          overflow: TextOverflow.ellipsis,
          style: TextStyle(
            fontFamily: bodyFont,
            fontSize: 12,
            height: 1.2,
            color: BalerionColors.of(context).muted,
          ),
        ),
      ],
    );
  }

  Widget _linkSelector({bool compact = false}) {
    final neon = BalerionColors.of(context).neon;
    final selector = SegmentedButton<LinkKind>(
      // The dark theme keeps the segment icons and marks the choice with its tint; the light
      // theme keeps the original check mark.
      showSelectedIcon: !neon,
      style: compact
          ? const ButtonStyle(
              visualDensity: VisualDensity.compact,
              minimumSize: WidgetStatePropertyAll(Size(44, 36)),
            )
          : null,
      segments: [
        ButtonSegment(
          value: LinkKind.simulation,
          label: const Text('Simulation'),
          // Landscape has little room: labels only, so the text keeps its size.
          icon: compact ? null : const Icon(Icons.computer),
        ),
        ButtonSegment(
          value: LinkKind.esp32,
          label: const Text('ESP32'),
          icon: compact ? null : const Icon(Icons.wifi),
        ),
      ],
      selected: {_session.linkKind},
      onSelectionChanged: (selection) => _session.selectLink(selection.first),
    );
    if (!compact) return SizedBox(width: double.infinity, child: selector);
    // Landscape shares the row with two icon buttons: the selector fills the row up to them,
    // lined up with the cards below, and only shrinks when even that is too narrow.
    return LayoutBuilder(
      builder: (context, constraints) => FittedBox(
        fit: BoxFit.scaleDown,
        alignment: Alignment.centerLeft,
        child: ConstrainedBox(
          constraints: BoxConstraints(minWidth: constraints.maxWidth),
          child: selector,
        ),
      ),
    );
  }

  Widget _twinPanel(BuildContext context) {
    final panel = _twinFrame(context);
    final banner = _emergencyBanner();
    if (banner == null) return panel;
    return Stack(
      fit: StackFit.expand,
      children: [
        panel,
        Positioned(left: 8, right: 8, bottom: 8, child: banner),
      ],
    );
  }

  Widget _twinFrame(BuildContext context) {
    final telemetry = _session.telemetry;
    final isLive = telemetry != null;
    final site = BalerionColors.of(context);
    final twin = TwinView(
      cartPositionMeters: telemetry?.cartPositionMeters ?? 0,
      rodAngleRadians: telemetry?.rodAngleRadians ?? math.pi,
      targetCartPositionMeters: _session.displayTargetMeters,
      isDimmed: !isLive || telemetry.mode == PendulumMode.fault,
    );
    if (!site.neon) {
      // The original light frame: a thin divider-coloured border, no fill.
      return DecoratedBox(
        key: const ValueKey('twin-frame'),
        decoration: BoxDecoration(
          border: Border.all(color: Theme.of(context).dividerColor),
          borderRadius: BorderRadius.circular(12),
        ),
        child: ClipRRect(borderRadius: BorderRadius.circular(12), child: twin),
      );
    }
    // Dark: a thin purple > blue gradient border with a faint glow around the dark backdrop.
    // The mode is shown once, in the status bar, so the model's corner stays clear.
    return DecoratedBox(
      key: const ValueKey('twin-frame'),
      decoration: BoxDecoration(
        gradient: LinearGradient(
          begin: Alignment.topLeft,
          end: Alignment.bottomRight,
          colors: [
            site.purple.withValues(alpha: 0.6),
            site.blue.withValues(alpha: 0.45),
          ],
        ),
        borderRadius: BorderRadius.circular(cardRadius),
        boxShadow: site.glow(site.purple, blur: 24, alpha: 0.12),
      ),
      child: Padding(
        padding: const EdgeInsets.all(1),
        child: DecoratedBox(
          decoration: BoxDecoration(
            borderRadius: BorderRadius.circular(cardRadius - 1),
            gradient: const LinearGradient(
              begin: Alignment.topCenter,
              end: Alignment.bottomCenter,
              colors: [
                TwinPainter.darkBackdropTopColor,
                TwinPainter.darkBackdropBottomColor,
              ],
            ),
          ),
          // A soft pool of light behind the rig lifts it off the near-black panel.
          child: DecoratedBox(
            decoration: const BoxDecoration(
              gradient: RadialGradient(
                center: Alignment(0, -0.15),
                radius: 0.85,
                colors: [TwinPainter.darkStagePoolColor, Color(0x00241D2E)],
              ),
            ),
            child: ClipRRect(
              borderRadius: BorderRadius.circular(cardRadius - 1),
              child: twin,
            ),
          ),
        ),
      ),
    );
  }

  /// The emergency banner, or null when there is none. It lies over the bottom of the twin, so it
  /// never pushes Stop or anything else down the page.
  Widget? _emergencyBanner() {
    final bannerText = emergencyBannerText(
      _session.emergencyStopState,
      _session.isLinkConnected,
    );
    if (bannerText == null) return null;
    final neon = BalerionColors.of(context).neon;
    return Container(
      key: const ValueKey('emergency-banner'),
      width: double.infinity,
      padding: const EdgeInsets.all(10),
      decoration: BoxDecoration(
        color: _session.emergencyStopState == EmergencyStopState.acknowledged
            ? (neon ? const Color(0xFF178A5A) : Colors.green.shade700)
            : (neon ? const Color(0xFFC81E2E) : Colors.red.shade700),
        borderRadius: BorderRadius.circular(neon ? 12 : 8),
      ),
      child: Text(
        bannerText,
        style: const TextStyle(
          color: Colors.white,
          fontWeight: FontWeight.bold,
        ),
      ),
    );
  }

  /// The EMERGENCY STOP button, pinned at the bottom.
  List<Widget> _emergencyArea({double buttonHeight = 64, double gap = 8}) {
    return [
      SizedBox(height: gap),
      EmergencyStopButton(session: _session, height: buttonHeight),
    ];
  }

  Widget _statusLine({bool compact = false}) {
    return CommandStatusLine(
      feedback: _session.feedback,
      drivingVelocityMetersPerSecond: _session.drivingVelocityMetersPerSecond,
      driveJustStopped: _session.driveJustStopped,
      compact: compact,
    );
  }

  Widget _buildPortrait(BuildContext context) {
    final telemetry = _session.telemetry;
    return Column(
      children: [
        _linkSelector(),
        const SizedBox(height: 8),
        // Only this middle part scrolls; the banner and EMERGENCY STOP stay pinned below.
        Expanded(
          child: LayoutBuilder(
            builder: (context, constraints) {
              // The twin takes whatever height the other parts leave over; the page
              // scrolls only when even the minimum twin height does not fit.
              return SingleChildScrollView(
                child: ConstrainedBox(
                  constraints: BoxConstraints(minHeight: constraints.maxHeight),
                  child: IntrinsicHeight(
                    child: Column(
                      children: [
                        StatusBar(
                          connectionState: _session.connectionState,
                          telemetry: telemetry,
                          targetMeters: _session.displayTargetMeters,
                          showConnection: _session.linkKind == LinkKind.esp32,
                        ),
                        const SizedBox(height: 8),
                        Expanded(
                          child: ConstrainedBox(
                            constraints: const BoxConstraints(
                              minHeight: minTwinHeight,
                            ),
                            child: SizedBox(
                              width: double.infinity,
                              child: _twinPanel(context),
                            ),
                          ),
                        ),
                        const SizedBox(height: 8),
                        _statusLine(),
                        const SizedBox(height: 8),
                        TiltCard(session: _session),
                        const SizedBox(height: 8),
                        ControlPanel(
                          session: _session,
                          includeEmergencyStop: false,
                        ),
                      ],
                    ),
                  ),
                ),
              );
            },
          ),
        ),
        ..._emergencyArea(),
      ],
    );
  }

  /// Two panes: the twin on the left at full height, everything else in a column on the right.
  /// Only the middle of the right column scrolls; EMERGENCY STOP stays pinned at its bottom.
  Widget _buildLandscape(BuildContext context) {
    return Row(
      crossAxisAlignment: CrossAxisAlignment.stretch,
      children: [
        Expanded(flex: landscapeTwinFlex, child: _twinPanel(context)),
        const SizedBox(width: 8),
        Expanded(
          flex: 100 - landscapeTwinFlex,
          child: Column(
            children: [
              Expanded(
                child: SingleChildScrollView(
                  child: Column(
                    children: [
                      Row(
                        children: [
                          Expanded(child: _linkSelector(compact: true)),
                          const SizedBox(width: 4),
                          _rotateButton(),
                          const SizedBox(width: 4),
                          const ThemeToggleButton(),
                        ],
                      ),
                      const SizedBox(height: 3),
                      StatusBar(
                        connectionState: _session.connectionState,
                        telemetry: _session.telemetry,
                        targetMeters: _session.displayTargetMeters,
                        showConnection: _session.linkKind == LinkKind.esp32,
                        compact: true,
                      ),
                      const SizedBox(height: 3),
                      _statusLine(compact: true),
                      const SizedBox(height: 3),
                      TiltCard(session: _session, compact: true),
                      const SizedBox(height: 3),
                      ControlPanel(
                        session: _session,
                        includeEmergencyStop: false,
                        compact: true,
                      ),
                    ],
                  ),
                ),
              ),
              ..._emergencyArea(buttonHeight: 48, gap: 3),
            ],
          ),
        ),
      ],
    );
  }
}
