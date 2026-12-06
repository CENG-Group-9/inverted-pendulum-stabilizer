import 'dart:async';

import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pendulum_mobile_app/logic/command_feedback.dart';
import 'package:pendulum_mobile_app/logic/pendulum_session.dart';
import 'package:pendulum_mobile_app/communication/pendulum_link.dart';
import 'package:pendulum_mobile_app/communication/protocol.dart';
import 'package:pendulum_mobile_app/main.dart';
import 'package:pendulum_mobile_app/ui/control_panel.dart';
import 'package:pendulum_mobile_app/ui/home_page.dart';
import 'package:pendulum_mobile_app/rendering/twin_view.dart';

/// A link the test feeds with arbitrary telemetry.
class _ScriptedLink implements PendulumLink {
  final StreamController<Telemetry> telemetryController =
      StreamController.broadcast();
  final StreamController<LinkConnectionState> stateController =
      StreamController.broadcast();

  @override
  Stream<Telemetry> get telemetry => telemetryController.stream;

  @override
  Stream<LinkConnectionState> get connectionStates => stateController.stream;

  @override
  LinkConnectionState get connectionState => LinkConnectionState.connected;

  @override
  Future<void> connect() async {}

  @override
  Future<void> disconnect() async {}

  final List<Command> sent = [];

  @override
  void send(Command command) => sent.add(command);

  @override
  Future<void> dispose() async {
    unawaited(telemetryController.close());
    unawaited(stateController.close());
  }

  void emit(PendulumMode mode) => telemetryController.add(_make(mode: mode));
}

Telemetry _make({
  double position = 0,
  double target = 0,
  PendulumMode mode = PendulumMode.idle,
  double speed = 0,
}) => Telemetry(
  cartPositionMeters: position,
  cartVelocityMetersPerSecond: speed,
  rodAngleRadians: position,
  rodAngularVelocityRadiansPerSecond: speed,
  targetCartPositionMeters: target,
  controller: ControllerKind.lqr,
  mode: mode,
);

Finder _resetButton() => find.byType(ResetButton);

void main() {
  testWidgets(
    'shows controls in English and runs Start and Reset in simulation',
    (tester) async {
      await tester.binding.setSurfaceSize(const Size(375, 812));
      addTearDown(() => tester.binding.setSurfaceSize(null));
      await tester.pumpWidget(
        PendulumApp(
          sessionFactory: () => PendulumSession(useAccelerometer: false),
        ),
      );
      await tester.pump(const Duration(milliseconds: 200));

      for (final label in [
        'Simulation',
        'ESP32',
        'Left',
        'Right',
        'Center',
        'Start',
        'RL',
        'LQR',
        'Position control',
        'Activate gyro',
        resetLabel,
      ]) {
        expect(find.text(label), findsWidgets, reason: label);
      }
      // The simulation is always connected: no connection label.
      expect(find.text('Connected'), findsNothing);
      expect(find.text('Mode: Idle'), findsOneWidget);
      for (final label in ['Swing-up', 'Hold upright', 'Stop', 'Set level']) {
        expect(find.text(label), findsNothing, reason: label);
      }

      await tester.tap(find.text('Start'));
      await tester.pump(const Duration(milliseconds: 100));
      expect(find.text('Mode: Swing-up'), findsOneWidget);

      await tester.tap(find.text(resetLabel));
      await tester.pump(const Duration(milliseconds: 100));
      expect(find.text('Mode: Idle'), findsOneWidget);
      expect(find.byKey(const ValueKey('reset-banner')), findsNothing);

      // Dispose the app so the periodic timers are cancelled.
      await tester.pumpWidget(const SizedBox());
    },
  );

  testWidgets(
    'fits 360x640 at text scale 1.3 with the banner and keeps RESET visible',
    (tester) async {
      await tester.binding.setSurfaceSize(const Size(360, 640));
      addTearDown(() => tester.binding.setSurfaceSize(null));
      final link = _ScriptedLink();
      final session = PendulumSession(
        useAccelerometer: false,
        linkFactory: (_) => link,
      );
      await tester.pumpWidget(
        MaterialApp(
          builder: (context, child) => MediaQuery(
            data: MediaQuery.of(context)
                .copyWith(textScaler: const TextScaler.linear(1.3)),
            child: child!,
          ),
          home: HomePage(session: session),
        ),
      );
      await session.start();
      link.emit(PendulumMode.stabilize);
      await tester.pump(const Duration(milliseconds: 200));
      session.reset();
      await tester.pump(const Duration(milliseconds: 100));

      expect(tester.takeException(), isNull);
      final banner = find.byKey(const ValueKey('reset-banner'));
      expect(banner, findsOneWidget);
      expect(find.text('Sending reset...'), findsOneWidget);
      final reset = tester.getRect(_resetButton());
      expect(reset.bottom, lessThanOrEqualTo(640));
      expect(tester.getRect(banner).bottom, lessThanOrEqualTo(reset.top));
      expect(
        tester
            .getRect(find.byKey(const ValueKey('twin-frame')))
            .contains(tester.getRect(banner).center),
        isTrue,
      );
      // The twin keeps its minimum and the rest scrolls instead of overflowing.
      expect(
        tester.getSize(find.byType(TwinView)).height,
        greaterThanOrEqualTo(minTwinHeight),
      );

      await tester.pumpWidget(const SizedBox());
      session.dispose();
    },
  );

  testWidgets('the reset banner lies over the twin and never moves RESET', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(375, 812));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final link = _ScriptedLink();
    final session = PendulumSession(
      useAccelerometer: false,
      linkFactory: (_) => link,
    );
    await tester.pumpWidget(MaterialApp(home: HomePage(session: session)));
    await session.start();
    link.emit(PendulumMode.stabilize);
    await tester.pump(const Duration(milliseconds: 200));

    final resetBefore = tester.getRect(_resetButton());
    final twinBefore = tester.getRect(find.byType(TwinView));

    session.reset();
    await tester.pump(const Duration(milliseconds: 100));
    expect(session.resetState, ResetState.pending);
    final banner = find.byKey(const ValueKey('reset-banner'));
    expect(banner, findsOneWidget);

    // Nothing on the page moves; RESET stays fully on screen.
    expect(tester.getRect(_resetButton()), resetBefore);
    expect(tester.getRect(find.byType(TwinView)), twinBefore);
    expect(resetBefore.bottom, lessThanOrEqualTo(812));
    final frame = tester.getRect(find.byKey(const ValueKey('twin-frame')));
    final bannerRect = tester.getRect(banner);
    expect(frame.contains(bannerRect.topLeft), isTrue);
    expect(frame.contains(bannerRect.bottomRight - const Offset(1, 1)), isTrue);

    // Idle telemetry confirms the reset and the banner goes away.
    link.emit(PendulumMode.idle);
    await tester.pump(const Duration(milliseconds: 100));
    expect(session.resetState, ResetState.none);
    expect(banner, findsNothing);
    expect(tester.getRect(_resetButton()), resetBefore);

    await tester.pumpWidget(const SizedBox());
    session.dispose();
  });

  testWidgets('an unconfirmed reset turns the banner into a warning', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(375, 812));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final link = _ScriptedLink();
    final session = PendulumSession(
      useAccelerometer: false,
      linkFactory: (_) => link,
    );
    await tester.pumpWidget(MaterialApp(home: HomePage(session: session)));
    await session.start();
    link.emit(PendulumMode.stabilize);
    await tester.pump(const Duration(milliseconds: 100));

    session.reset();
    for (var step = 0; step < 30; step++) {
      link.emit(PendulumMode.stabilize);
      await tester.pump(const Duration(milliseconds: 100));
    }
    expect(session.resetState, ResetState.failed);
    expect(
      link.sent.where((command) => command.kind == CommandKind.reset).length,
      PendulumSession.resetMaxAttempts,
    );
    expect(
      find.text('No confirmation for the reset! Stop the device physically.'),
      findsOneWidget,
    );

    await tester.pumpWidget(const SizedBox());
    session.dispose();
  });

  testWidgets('the twin fills the free height at 375x812 without scrolling', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(375, 812));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final session = PendulumSession(useAccelerometer: false);
    // The test font (Ahem) is much wider than a real font and wraps the status text onto many
    // lines, so the text is scaled down to match real glyph widths.
    await tester.pumpWidget(
      MaterialApp(
        builder: (context, child) => MediaQuery(
          data: MediaQuery.of(context)
              .copyWith(textScaler: const TextScaler.linear(0.6)),
          child: child!,
        ),
        home: HomePage(session: session),
      ),
    );
    await session.start();
    await tester.pump(const Duration(milliseconds: 200));

    expect(tester.takeException(), isNull);
    final twinHeight = tester.getSize(find.byType(TwinView)).height;
    // ignore: avoid_print
    print('twin height at 375x812: $twinHeight');
    expect(twinHeight, greaterThanOrEqualTo(260));
    final scrollable = tester.state<ScrollableState>(
      find.descendant(
        of: find.byType(HomePage),
        matching: find.byType(Scrollable),
      ),
    );
    expect(scrollable.position.maxScrollExtent, 0);

    await tester.pumpWidget(const SizedBox());
    session.dispose();
  });

  testWidgets(
    'the twin keeps exactly the same size whatever the telemetry and status line',
    (tester) async {
      await tester.binding.setSurfaceSize(const Size(375, 812));
      addTearDown(() => tester.binding.setSurfaceSize(null));
      final link = _ScriptedLink();
      final session = PendulumSession(
        useAccelerometer: false,
        linkFactory: (_) => link,
      );
      await tester.pumpWidget(MaterialApp(home: HomePage(session: session)));
      await session.start();
      await tester.pump(const Duration(milliseconds: 200));
      link.telemetryController.add(_make(position: 3));
      await tester.pump(const Duration(milliseconds: 20));
      expect(tester.takeException(), isNull);

      Size twin() => tester.getSize(find.byType(TwinView));
      final reference = twin();
      expect(reference.height, greaterThanOrEqualTo(minTwinHeight));

      final variants = <Telemetry>[
        _make(position: -12345.678, speed: -99999.999),
        _make(position: 0.007, speed: 0.0004),
        _make(position: -0.036, mode: PendulumMode.swingUp),
        _make(position: 0.5, target: -0.123456, mode: PendulumMode.stabilize),
        _make(mode: PendulumMode.fault),
        _make(position: 0.1, mode: PendulumMode.idle),
      ];
      for (final telemetry in variants) {
        link.telemetryController.add(telemetry);
        await tester.pump(const Duration(milliseconds: 20));
        expect(twin(), reference);
      }

      for (final message in [
        'A very long message that certainly needs more than one line to show in full on a phone',
        'Short',
      ]) {
        session.reportBlocked('x', message);
        await tester.pump(const Duration(milliseconds: 20));
        expect(twin(), reference);
      }

      await tester.pumpWidget(const SizedBox());
      session.dispose();
    },
  );

  group('landscape layout', () {
    for (final (size, textScale) in [
      (const Size(812, 375), 1.0),
      (const Size(640, 360), 1.3),
    ]) {
      testWidgets(
        'at ${size.width.toInt()}x${size.height.toInt()} (text scale $textScale) '
        'fits, shows RESET and keeps the twin size constant',
        (tester) async {
          await tester.binding.setSurfaceSize(size);
          addTearDown(() => tester.binding.setSurfaceSize(null));
          final link = _ScriptedLink();
          final session = PendulumSession(
            useAccelerometer: false,
            linkFactory: (_) => link,
          );
          await tester.pumpWidget(
            MaterialApp(
              builder: (context, child) => MediaQuery(
                data: MediaQuery.of(context)
                    .copyWith(textScaler: TextScaler.linear(textScale)),
                child: child!,
              ),
              home: HomePage(session: session),
            ),
          );
          await session.start();
          await tester.pump(const Duration(milliseconds: 200));
          expect(tester.takeException(), isNull);

          // Two panes: the twin on the left, about 55-60 % of the width, at full height.
          final twinRect = tester.getRect(find.byType(TwinView));
          expect(twinRect.left, lessThan(16));
          expect(twinRect.width / size.width, inInclusiveRange(0.5, 0.6));
          expect(twinRect.height, greaterThan(size.height - 24));

          // RESET is on screen without scrolling, in the right pane.
          final reset = tester.getRect(_resetButton());
          expect(reset.left, greaterThan(twinRect.right));
          expect(reset.top, greaterThanOrEqualTo(0));
          expect(reset.bottom, lessThanOrEqualTo(size.height));
          expect(reset.right, lessThanOrEqualTo(size.width));
          expect(find.text('Left'), findsOneWidget);
          expect(find.byKey(const ValueKey('tilt-card')), findsOneWidget);

          final reference = twinRect.size;
          final variants = <Telemetry>[
            _make(position: -12345.678, speed: -99999.999),
            _make(position: 0.007, speed: 0.0004, mode: PendulumMode.idle),
            _make(position: 0.5, target: -0.1, mode: PendulumMode.stabilize),
            _make(position: 0.1, mode: PendulumMode.idle),
            _make(mode: PendulumMode.fault),
          ];
          for (final telemetry in variants) {
            link.telemetryController.add(telemetry);
            await tester.pump(const Duration(milliseconds: 20));
            expect(tester.getSize(find.byType(TwinView)), reference);
            expect(tester.takeException(), isNull);
          }
          for (final message in [
            'A very long message that certainly needs more than one line to show in full on a phone',
            'Short',
          ]) {
            session.reportBlocked('x', message);
            await tester.pump(const Duration(milliseconds: 20));
            expect(tester.getSize(find.byType(TwinView)), reference);
          }

          // The banner appears and RESET stays on screen.
          session.reset();
          await tester.pump(const Duration(milliseconds: 20));
          expect(tester.takeException(), isNull);
          expect(find.byKey(const ValueKey('reset-banner')), findsOneWidget);
          final withBanner = tester.getRect(_resetButton());
          expect(withBanner.bottom, lessThanOrEqualTo(size.height));
          expect(withBanner.top, greaterThanOrEqualTo(0));
          expect(tester.getSize(find.byType(TwinView)), reference);

          await tester.pumpWidget(const SizedBox());
          session.dispose();
        },
      );
    }

    for (final size in [const Size(812, 375), const Size(740, 360)]) {
      testWidgets(
        'at ${size.width.toInt()}x${size.height.toInt()} every control is on screen without scrolling',
        (tester) async {
          await tester.binding.setSurfaceSize(size);
          addTearDown(() => tester.binding.setSurfaceSize(null));
          final session = PendulumSession(useAccelerometer: false);
          await tester.pumpWidget(
            MaterialApp(home: HomePage(session: session)),
          );
          await session.start();
          await tester.pump(const Duration(milliseconds: 200));
          expect(tester.takeException(), isNull);

          final controls = <String, Finder>{
            'Simulation': find.text('Simulation'),
            'tilt card': find.byKey(const ValueKey('tilt-card')),
            'gyro button': find.byKey(const ValueKey('gyro-button')),
            'Left': find.widgetWithText(ControlButton, 'Left'),
            'Center': find.widgetWithText(ControlButton, 'Center'),
            'Right': find.widgetWithText(ControlButton, 'Right'),
            'Start': find.widgetWithText(ControlButton, 'Start'),
            'RL': find.widgetWithText(ControlButton, 'RL'),
            'LQR': find.widgetWithText(ControlButton, 'LQR'),
            'RESET': _resetButton(),
          };
          for (final entry in controls.entries) {
            expect(entry.value, findsOneWidget, reason: entry.key);
            final rect = tester.getRect(entry.value);
            expect(rect.top, greaterThanOrEqualTo(0), reason: entry.key);
            expect(
              rect.bottom,
              lessThanOrEqualTo(size.height),
              reason: entry.key,
            );
            expect(
              rect.right,
              lessThanOrEqualTo(size.width),
              reason: entry.key,
            );
          }
          final scrollable = tester.state<ScrollableState>(
            find.descendant(
              of: find.byType(HomePage),
              matching: find.byType(Scrollable),
            ),
          );
          expect(scrollable.position.maxScrollExtent, 0);
          // 44 px button rows and a 48 px RESET.
          expect(
            tester.getSize(find.widgetWithText(ControlButton, 'Left')).height,
            44,
          );
          expect(tester.getSize(_resetButton()).height, 48);

          await tester.pumpWidget(const SizedBox());
          session.dispose();
        },
      );
    }

    testWidgets('rotating the screen switches layouts and keeps working', (
      tester,
    ) async {
      await tester.binding.setSurfaceSize(const Size(375, 812));
      addTearDown(() => tester.binding.setSurfaceSize(null));
      final session = PendulumSession(useAccelerometer: false);
      await tester.pumpWidget(MaterialApp(home: HomePage(session: session)));
      await session.start();
      await tester.pump(const Duration(milliseconds: 200));
      expect(find.byType(AppBar), findsOneWidget);
      final portraitTwin = tester.getSize(find.byType(TwinView));

      await tester.binding.setSurfaceSize(const Size(812, 375));
      await tester.pump(const Duration(milliseconds: 200));
      expect(tester.takeException(), isNull);
      expect(find.byType(AppBar), findsNothing);
      expect(
        tester.getRect(find.byType(TwinView)).left,
        lessThan(tester.getRect(_resetButton()).left),
      );
      expect(tester.getSize(find.byType(TwinView)), isNot(portraitTwin));

      await tester.binding.setSurfaceSize(const Size(375, 812));
      await tester.pump(const Duration(milliseconds: 200));
      expect(tester.takeException(), isNull);
      expect(find.byType(AppBar), findsOneWidget);
      expect(tester.getSize(find.byType(TwinView)), portraitTwin);

      await tester.pumpWidget(const SizedBox());
      session.dispose();
    });
  });
}
