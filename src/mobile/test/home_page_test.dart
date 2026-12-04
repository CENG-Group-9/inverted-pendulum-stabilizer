import 'dart:async';

import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pendulum_mobile_app/app/pendulum_session.dart';
import 'package:pendulum_mobile_app/link/pendulum_link.dart';
import 'package:pendulum_mobile_app/protocol/protocol.dart';
import 'package:pendulum_mobile_app/main.dart';
import 'package:pendulum_mobile_app/ui/control_panel.dart';
import 'package:pendulum_mobile_app/ui/home_page.dart';
import 'package:pendulum_mobile_app/ui/twin_view.dart';

/// A link the test feeds with arbitrary telemetry.
class _ScriptedLink implements PendulumLink {
  final StreamController<Telemetry> telemetryController =
      StreamController.broadcast();
  final StreamController<LinkConnectionState> stateController =
      StreamController.broadcast();

  @override
  Stream<Telemetry> get telemetry => telemetryController.stream;

  @override
  Stream<Ack> get acks => const Stream.empty();

  @override
  Stream<LinkConnectionState> get connectionStates => stateController.stream;

  @override
  LinkConnectionState get connectionState => LinkConnectionState.connected;

  @override
  Future<void> connect() async {}

  @override
  Future<void> disconnect() async {}

  @override
  void send(Command command) {}

  @override
  Future<void> dispose() async {
    unawaited(telemetryController.close());
    unawaited(stateController.close());
  }
}

void main() {
  testWidgets(
    'shows controls in English and reacts to the emergency stop in simulation',
    (tester) async {
      await tester.binding.setSurfaceSize(const Size(375, 812));
      addTearDown(() => tester.binding.setSurfaceSize(null));
      await tester.pumpWidget(
        PendulumApp(
          showIntro: false,
          sessionFactory: () => PendulumSession(useAccelerometer: false),
        ),
      );
      await tester.pump(const Duration(milliseconds: 200));

      for (final label in [
        'Simulation',
        'ESP32',
        'Left',
        'Right',
        'Hold upright',
        'Center',
        'Position control',
        'Activate gyro',
        'Stop',
        'EMERGENCY STOP',
      ]) {
        expect(find.text(label), findsWidgets, reason: label);
      }
      // The simulation is always connected: no connection label.
      expect(find.text('Connected'), findsNothing);
      expect(find.text('Mode: Idle'), findsOneWidget);
      expect(find.text('Swing-up'), findsNothing);
      expect(find.text('Set level'), findsNothing);

      await tester.tap(find.text('EMERGENCY STOP'));
      await tester.pump(const Duration(milliseconds: 100));
      expect(find.text('Mode: Emergency stop'), findsOneWidget);

      // Dispose the app so the periodic timers are cancelled.
      await tester.pumpWidget(const SizedBox());
    },
  );

  testWidgets(
    'fits 360x640 at text scale 1.3 with the banner and keeps EMERGENCY STOP visible',
    (tester) async {
      await tester.binding.setSurfaceSize(const Size(360, 640));
      addTearDown(() => tester.binding.setSurfaceSize(null));
      final session = PendulumSession(useAccelerometer: false);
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
      await tester.pump(const Duration(milliseconds: 200));
      session.emergencyStop();
      await tester.pump(const Duration(milliseconds: 200));

      expect(tester.takeException(), isNull);
      final banner = find.byKey(const ValueKey('emergency-banner'));
      expect(banner, findsOneWidget);
      final emergencyStop = tester.getRect(find.byType(EmergencyStopButton));
      expect(emergencyStop.bottom, lessThanOrEqualTo(640));
      expect(
        tester.getRect(banner).bottom,
        lessThanOrEqualTo(emergencyStop.top),
      );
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

  testWidgets('the emergency banner lies over the twin and never moves Stop', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(375, 812));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final session = PendulumSession(useAccelerometer: false);
    await tester.pumpWidget(MaterialApp(home: HomePage(session: session)));
    await session.start();
    await tester.pump(const Duration(milliseconds: 200));

    final stop = find.widgetWithText(ControlButton, 'Stop');
    final stopBefore = tester.getRect(stop);
    final twinBefore = tester.getRect(find.byType(TwinView));

    session.emergencyStop();
    // The simulation confirms it: the green banner shows.
    await tester.pump(const Duration(milliseconds: 300));
    expect(tester.takeException(), isNull);
    expect(session.emergencyStopState, EmergencyStopState.acknowledged);
    final banner = find.byKey(const ValueKey('emergency-banner'));
    expect(banner, findsOneWidget);

    // Nothing on the page moves; Stop stays fully on screen.
    expect(tester.getRect(stop), stopBefore);
    expect(tester.getRect(find.byType(TwinView)), twinBefore);
    expect(stopBefore.bottom, lessThanOrEqualTo(812));
    final frame = tester.getRect(find.byKey(const ValueKey('twin-frame')));
    final bannerRect = tester.getRect(banner);
    expect(frame.contains(bannerRect.topLeft), isTrue);
    expect(frame.contains(bannerRect.bottomRight - const Offset(1, 1)), isTrue);

    // Stop clears it, and the page is unchanged again.
    await tester.tap(stop);
    await tester.pump(const Duration(milliseconds: 200));
    expect(banner, findsNothing);
    expect(tester.getRect(stop), stopBefore);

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
      link.telemetryController.add(
        const Telemetry(
          cartPositionMeters: 0,
          cartVelocityMetersPerSecond: 0,
          rodAngleRadians: 3,
          rodAngularVelocityRadiansPerSecond: 0,
        ),
      );
      await tester.pump(const Duration(milliseconds: 20));
      expect(tester.takeException(), isNull);

      Size twin() => tester.getSize(find.byType(TwinView));
      final reference = twin();
      expect(reference.height, greaterThanOrEqualTo(minTwinHeight));

      Telemetry make({
        double position = 0,
        double? target,
        PendulumMode? mode,
        String? fault,
        double speed = 0,
      }) => Telemetry(
        cartPositionMeters: position,
        cartVelocityMetersPerSecond: speed,
        rodAngleRadians: position,
        rodAngularVelocityRadiansPerSecond: speed,
        targetCartPositionMeters: target,
        mode: mode,
        fault: fault,
      );

      final variants = <Telemetry>[
        make(position: -12345.678, speed: -99999.999),
        make(position: 0.007, speed: 0.0004),
        make(position: -0.036, target: 0),
        make(position: 0.5, target: -0.123456, mode: PendulumMode.stabilize),
        make(
          mode: PendulumMode.fault,
          fault: 'a_very_long_fault_name_that_would_wrap_somewhere',
        ),
        make(position: 0.1, mode: PendulumMode.idle),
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
        'fits, shows EMERGENCY STOP and keeps the twin size constant',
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

          // EMERGENCY STOP is on screen without scrolling, in the right pane.
          final emergencyStop = tester.getRect(
            find.byType(EmergencyStopButton),
          );
          expect(emergencyStop.left, greaterThan(twinRect.right));
          expect(emergencyStop.top, greaterThanOrEqualTo(0));
          expect(emergencyStop.bottom, lessThanOrEqualTo(size.height));
          expect(emergencyStop.right, lessThanOrEqualTo(size.width));
          expect(find.text('Left'), findsOneWidget);
          expect(find.byKey(const ValueKey('tilt-card')), findsOneWidget);

          Telemetry make({
            double position = 0,
            double? target,
            PendulumMode? mode,
            String? fault,
            double speed = 0,
          }) => Telemetry(
            cartPositionMeters: position,
            cartVelocityMetersPerSecond: speed,
            rodAngleRadians: position,
            rodAngularVelocityRadiansPerSecond: speed,
            targetCartPositionMeters: target,
            mode: mode,
            fault: fault,
          );

          final reference = twinRect.size;
          final variants = <Telemetry>[
            make(position: -12345.678, speed: -99999.999),
            make(position: 0.007, speed: 0.0004, mode: PendulumMode.idle),
            make(position: 0.5, target: -0.1, mode: PendulumMode.stabilize),
            make(position: 0.1, mode: PendulumMode.idle),
            make(
              mode: PendulumMode.fault,
              fault: 'a_very_long_fault_name_that_would_wrap_somewhere',
            ),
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

          // The banner appears in the right pane and EMERGENCY STOP stays on screen.
          session.emergencyStop();
          await tester.pump(const Duration(milliseconds: 20));
          expect(tester.takeException(), isNull);
          expect(
            find.byKey(const ValueKey('emergency-banner')),
            findsOneWidget,
          );
          final withBanner = tester.getRect(find.byType(EmergencyStopButton));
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
            'Hold upright': find.widgetWithText(ControlButton, 'Hold upright'),
            'Stop': find.widgetWithText(ControlButton, 'Stop'),
            'EMERGENCY STOP': find.byType(EmergencyStopButton),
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
          // 44 px button rows and a 48 px EMERGENCY STOP.
          expect(
            tester.getSize(find.widgetWithText(ControlButton, 'Left')).height,
            44,
          );
          expect(tester.getSize(find.byType(EmergencyStopButton)).height, 48);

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
        lessThan(tester.getRect(find.byType(EmergencyStopButton)).left),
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
