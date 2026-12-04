import 'dart:async';
import 'dart:math' as math;

import 'package:flutter/services.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pendulum_mobile_app/app/command_feedback.dart';
import 'package:pendulum_mobile_app/app/pendulum_session.dart';
import 'package:pendulum_mobile_app/control/target_logic.dart';
import 'package:pendulum_mobile_app/link/pendulum_link.dart';
import 'package:pendulum_mobile_app/protocol/protocol.dart';
import 'package:pendulum_mobile_app/ui/command_status_line.dart';
import 'package:pendulum_mobile_app/ui/control_panel.dart';
import 'package:pendulum_mobile_app/ui/home_page.dart';
import 'package:pendulum_mobile_app/ui/tilt_card.dart';
import 'package:pendulum_mobile_app/ui/twin_view.dart';
import 'package:sensors_plus/sensors_plus.dart';

/// A link that records commands and answers only when the test says so.
class ScriptedLink implements PendulumLink {
  ScriptedLink({this.isConnected = true});

  final bool isConnected;
  final StreamController<Telemetry> _telemetry = StreamController.broadcast();
  final StreamController<Ack> _acks = StreamController.broadcast();
  final StreamController<LinkConnectionState> _states =
      StreamController.broadcast();
  final List<Command> sent = [];

  Iterable<Command> get setTargets =>
      sent.where((command) => command.kind == CommandKind.setTarget);

  @override
  Stream<Telemetry> get telemetry => _telemetry.stream;

  @override
  Stream<Ack> get acks => _acks.stream;

  @override
  Stream<LinkConnectionState> get connectionStates => _states.stream;

  @override
  LinkConnectionState get connectionState => isConnected
      ? LinkConnectionState.connected
      : LinkConnectionState.disconnected;

  @override
  Future<void> connect() async {}

  @override
  Future<void> disconnect() async {}

  @override
  void send(Command command) {
    if (isConnected) sent.add(command);
  }

  @override
  Future<void> dispose() async {
    unawaited(_telemetry.close());
    unawaited(_acks.close());
    unawaited(_states.close());
  }

  void emitTelemetry(PendulumMode mode) {
    _telemetry.add(
      Telemetry(
        timeMilliseconds: 0,
        cartPositionMeters: 0,
        cartVelocityMetersPerSecond: 0,
        rodAngleRadians: mode == PendulumMode.stabilize ? 0 : math.pi,
        rodAngularVelocityRadiansPerSecond: 0,
        targetCartPositionMeters: 0,
        mode: mode,
        controller: ControllerKind.lqr,
      ),
    );
  }

  void emitAck(int id, {bool accepted = true, String? reason}) {
    _acks.add(Ack(id: id, accepted: accepted, reason: reason));
  }
}

AccelerometerEvent _rollEvent(double rollDegrees) {
  final radians = rollDegrees * math.pi / 180;
  return AccelerometerEvent(
    -9.81 * math.sin(radians),
    0,
    9.81 * math.cos(radians),
    DateTime(2026),
  );
}

/// Opens the home page. Without [sensor] the phone has no accelerometer.
Future<(PendulumSession, ScriptedLink)> _openHome(
  WidgetTester tester, {
  bool connected = true,
  PendulumMode? mode,
  StreamController<AccelerometerEvent>? sensor,
  Size surfaceSize = const Size(420, 980),
}) async {
  await tester.binding.setSurfaceSize(surfaceSize);
  addTearDown(() => tester.binding.setSurfaceSize(null));
  final link = ScriptedLink(isConnected: connected);
  final session = PendulumSession(
    linkFactory: (_) => link,
    useAccelerometer: sensor != null,
    accelerometerStreamFactory: () => sensor!.stream,
  );
  await tester.pumpWidget(MaterialApp(home: HomePage(session: session)));
  await session.start();
  if (mode != null) link.emitTelemetry(mode);
  await tester.pump();
  return (session, link);
}

Future<void> _closeHome(WidgetTester tester, PendulumSession session) async {
  await tester.pumpWidget(const SizedBox());
  session.dispose();
}

/// Records the haptic calls the app makes through the platform channel.
List<String> _recordHaptics(WidgetTester tester) {
  final haptics = <String>[];
  tester.binding.defaultBinaryMessenger.setMockMethodCallHandler(
    SystemChannels.platform,
    (call) async {
      if (call.method == 'HapticFeedback.vibrate') {
        haptics.add(call.arguments as String);
      }
      return null;
    },
  );
  addTearDown(
    () => tester.binding.defaultBinaryMessenger.setMockMethodCallHandler(
      SystemChannels.platform,
      null,
    ),
  );
  return haptics;
}

Text detail(WidgetTester tester) =>
    tester.widget<Text>(find.byKey(const ValueKey('tilt-detail')));

Finder gyroButton() => find.byKey(const ValueKey('gyro-button'));

ControlButton gyroButtonWidget(WidgetTester tester) =>
    tester.widget<ControlButton>(gyroButton());

Finder _button(String label) => find.widgetWithText(ControlButton, label);

ControlButton _buttonWidget(WidgetTester tester, String label) =>
    tester.widget<ControlButton>(_button(label));

double _scaleOf(WidgetTester tester, String label) => tester
    .widget<AnimatedScale>(
      find.descendant(of: _button(label), matching: find.byType(AnimatedScale)),
    )
    .scale;

void main() {
  group('pressed state', () {
    testWidgets(
      'a pressed button shrinks, has a ripple and gives a light haptic',
      (tester) async {
        final haptics = _recordHaptics(tester);
        final (session, link) = await _openHome(
          tester,
          mode: PendulumMode.idle,
        );

        expect(_scaleOf(tester, 'Hold upright'), 1);
        final gesture = await tester.startGesture(
          tester.getCenter(_button('Hold upright')),
        );
        await tester.pump(const Duration(milliseconds: 150));
        expect(_scaleOf(tester, 'Hold upright'), ControlButton.pressedScale);
        expect(
          find.descendant(
            of: _button('Hold upright'),
            matching: find.byType(InkWell),
          ),
          findsOneWidget,
        );
        await gesture.up();
        await tester.pump(const Duration(milliseconds: 150));
        expect(_scaleOf(tester, 'Hold upright'), 1);
        expect(link.sent.single.kind, CommandKind.holdUpright);
        expect(haptics, ['HapticFeedbackType.lightImpact']);

        await _closeHome(tester, session);
      },
    );

    testWidgets(
      'EMERGENCY STOP gives a heavy haptic and sends emergency_stop',
      (tester) async {
        final haptics = _recordHaptics(tester);
        final (session, link) = await _openHome(
          tester,
          mode: PendulumMode.stabilize,
        );

        await tester.tap(_button('EMERGENCY STOP'));
        await tester.pump();
        expect(haptics, ['HapticFeedbackType.heavyImpact']);
        expect(link.sent.first.kind, CommandKind.emergencyStop);

        await _closeHome(tester, session);
      },
    );

    testWidgets('Left stays highlighted while held and lets go after', (
      tester,
    ) async {
      final (session, _) = await _openHome(
        tester,
        mode: PendulumMode.stabilize,
      );

      expect(_buttonWidget(tester, 'Left').isActive, isFalse);
      final gesture = await tester.startGesture(
        tester.getCenter(_button('Left')),
      );
      await tester.pump(const Duration(milliseconds: 150));
      expect(session.holdDirection, HoldDirection.left);
      expect(_buttonWidget(tester, 'Left').isActive, isTrue);
      expect(_buttonWidget(tester, 'Right').isActive, isFalse);
      expect(_scaleOf(tester, 'Left'), ControlButton.pressedScale);

      await gesture.up();
      await tester.pump(const Duration(milliseconds: 150));
      expect(session.holdDirection, HoldDirection.none);
      expect(_buttonWidget(tester, 'Left').isActive, isFalse);

      await _closeHome(tester, session);
    });
  });

  group('gyro switch-on while a button is held', () {
    testWidgets('Left, Center and Right vanish and the button drive stops', (
      tester,
    ) async {
      final sensor = StreamController<AccelerometerEvent>.broadcast();
      addTearDown(sensor.close);
      final (session, link) = await _openHome(
        tester,
        mode: PendulumMode.idle,
        sensor: sensor,
      );
      expect(session.tiltEnabled, isFalse);
      expect(_button('Left'), findsOneWidget);

      final gesture = await tester.startGesture(
        tester.getCenter(_button('Left')),
      );
      await tester.pump(const Duration(milliseconds: 150));
      expect(session.holdDirection, HoldDirection.left);

      // The sensor shows up while Left is held: auto-on waits for the button.
      sensor.add(_rollEvent(0));
      await tester.pump(const Duration(milliseconds: 100));
      expect(session.tiltEnabled, isFalse);

      link.sent.clear();
      session.setTiltControl(true);
      await tester.pump(const Duration(milliseconds: 400));
      expect(tester.takeException(), isNull);
      expect(session.tiltEnabled, isTrue);
      expect(session.holdDirection, HoldDirection.none);
      expect(_button('Left'), findsNothing);
      expect(_button('Center'), findsNothing);
      expect(_button('Right'), findsNothing);
      final drives = link.sent.where((c) => c.kind == CommandKind.drive);
      expect(drives.where((c) => c.velocityMetersPerSecond == -0.2), isEmpty);

      await gesture.up();
      await tester.pump(const Duration(milliseconds: 100));
      expect(tester.takeException(), isNull);
      expect(session.holdDirection, HoldDirection.none);

      await _closeHome(tester, session);
    });
  });

  group('direct drive buttons', () {
    testWidgets(
      'Left in idle drives the belt while held and stops on release',
      (tester) async {
        final (session, link) = await _openHome(
          tester,
          mode: PendulumMode.idle,
        );
        final gesture = await tester.startGesture(
          tester.getCenter(_button('Left')),
        );
        await tester.pump(const Duration(milliseconds: 300));
        expect(session.holdDirection, HoldDirection.left);
        final drives = link.sent.where((c) => c.kind == CommandKind.drive);
        expect(drives, isNotEmpty);
        expect(drives.every((c) => c.velocityMetersPerSecond == -0.2), isTrue);
        expect(link.setTargets, isEmpty);

        await gesture.up();
        await tester.pump(const Duration(milliseconds: 100));
        expect(session.holdDirection, HoldDirection.none);
        expect(link.sent.last.kind, CommandKind.drive);
        expect(link.sent.last.velocityMetersPerSecond, 0);

        await _closeHome(tester, session);
      },
    );
  });

  group('active mode', () {
    testWidgets('there is no Swing-up button', (tester) async {
      final (session, _) = await _openHome(tester, mode: PendulumMode.idle);
      expect(_button('Swing-up'), findsNothing);
      expect(_button('Hold upright'), findsOneWidget);
      expect(_button('Stop'), findsOneWidget);

      await _closeHome(tester, session);
    });

    testWidgets('Hold upright is active while swinging up', (tester) async {
      final (session, link) = await _openHome(tester, mode: PendulumMode.idle);
      expect(_buttonWidget(tester, 'Hold upright').isActive, isFalse);

      link.emitTelemetry(PendulumMode.swingUp);
      // One frame delivers the sample, the next one shows it.
      await tester.pump();
      await tester.pump();
      // Hold upright is on during swing-up too, so it can be switched off.
      expect(_buttonWidget(tester, 'Hold upright').isActive, isTrue);
      expect(find.byIcon(Icons.check_circle), findsOneWidget);

      await _closeHome(tester, session);
    });

    testWidgets('Hold upright is active while stabilizing', (tester) async {
      final (session, link) = await _openHome(
        tester,
        mode: PendulumMode.swingUp,
      );
      link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      await tester.pump();
      expect(_buttonWidget(tester, 'Hold upright').isActive, isTrue);

      await _closeHome(tester, session);
    });
  });

  group('status line', () {
    testWidgets('shows sent, then accepted from the ack', (tester) async {
      final (session, link) = await _openHome(tester, mode: PendulumMode.idle);
      expect(find.text('No command sent yet'), findsOneWidget);

      await tester.tap(_button('Hold upright'));
      await tester.pump();
      expect(find.text('Sent: Hold upright'), findsOneWidget);

      link.emitAck(link.sent.single.id);
      await tester.pump();
      expect(find.text('✓ Accepted'), findsOneWidget);
      expect(find.text('Sent: Hold upright'), findsNothing);

      await _closeHome(tester, session);
    });

    testWidgets('shows the Reason when the ack rejects the command', (
      tester,
    ) async {
      final (session, link) = await _openHome(tester, mode: PendulumMode.idle);

      await tester.tap(_button('Hold upright'));
      await tester.pump();
      expect(find.text('Sent: Hold upright'), findsOneWidget);

      link.emitAck(
        link.sent.single.id,
        accepted: false,
        reason: 'rod_not_upright',
      );
      await tester.pump();
      expect(find.text('✗ Rejected: rod not upright'), findsOneWidget);

      await _closeHome(tester, session);
    });

    testWidgets('ignores acks of other commands', (tester) async {
      final (session, link) = await _openHome(tester, mode: PendulumMode.idle);
      await tester.tap(_button('Hold upright'));
      await tester.pump();

      link.emitAck(link.sent.single.id + 50);
      await tester.pump();
      expect(find.text('Sent: Hold upright'), findsOneWidget);

      await _closeHome(tester, session);
    });
  });

  group('disabled buttons explain themselves', () {
    testWidgets('Left during swing-up says swing-up is running', (
      tester,
    ) async {
      final (session, link) = await _openHome(
        tester,
        mode: PendulumMode.swingUp,
      );

      await tester.tap(_button('Left'));
      await tester.pump();
      expect(find.text('Swing-up in progress'), findsOneWidget);
      expect(session.holdDirection, HoldDirection.none);
      expect(link.sent, isEmpty);

      await tester.tap(_button('Center'));
      await tester.pump();
      expect(find.text('Swing-up in progress'), findsOneWidget);

      // The message goes away after a few seconds.
      await tester.pump(
        PendulumSession.blockedMessageDuration +
            const Duration(milliseconds: 100),
      );
      expect(find.text('Swing-up in progress'), findsNothing);

      await _closeHome(tester, session);
    });

    testWidgets('without a connection a command button says so', (
      tester,
    ) async {
      final (session, link) = await _openHome(tester, connected: false);

      await tester.tap(_button('Hold upright'));
      await tester.pump();
      expect(find.text('Not connected'), findsWidgets);
      expect(link.sent, isEmpty);
      expect(
        _buttonWidget(tester, 'Hold upright').blockedReason,
        'Not connected',
      );

      await _closeHome(tester, session);
    });

    testWidgets('EMERGENCY STOP is never blocked', (tester) async {
      final (session, _) = await _openHome(tester, connected: false);
      expect(_buttonWidget(tester, 'EMERGENCY STOP').blockedReason, isNull);
      await tester.tap(_button('EMERGENCY STOP'));
      await tester.pump();
      expect(session.emergencyStopState, EmergencyStopState.pending);

      await _closeHome(tester, session);
    });
  });

  group('tilt card', () {
    testWidgets('on: the button deactivates, the bar shows roll and target', (
      tester,
    ) async {
      final sensor = StreamController<AccelerometerEvent>.broadcast();
      addTearDown(sensor.close);
      final (session, _) = await _openHome(
        tester,
        mode: PendulumMode.stabilize,
        sensor: sensor,
      );
      sensor.add(_rollEvent(0));
      await tester.pump(const Duration(milliseconds: 100));
      for (var step = 0; step < 8; step++) {
        sensor.add(_rollEvent(14.5));
        await tester.pump(const Duration(milliseconds: 50));
      }

      expect(find.text('Position control'), findsOneWidget);
      expect(find.text('Tilt control'), findsNothing);
      expect(session.tiltEnabled, isTrue);
      expect(find.byType(Switch), findsNothing);
      expect(_button('Set level'), findsNothing);
      expect(gyroButtonWidget(tester).label, deactivateGyroLabel);
      expect(gyroButtonWidget(tester).blockedReason, isNull);
      expect(find.byKey(const ValueKey('tilt-bar')), findsOneWidget);
      expect(detail(tester).data, startsWith('Roll +'));
      expect(detail(tester).data, contains('Target +0.'));

      await _closeHome(tester, session);
    });

    testWidgets('the button turns the gyro off and on by hand', (tester) async {
      final sensor = StreamController<AccelerometerEvent>.broadcast();
      addTearDown(sensor.close);
      final (session, _) = await _openHome(
        tester,
        mode: PendulumMode.idle,
        sensor: sensor,
      );
      sensor.add(_rollEvent(0));
      await tester.pump(const Duration(milliseconds: 100));
      // It turned on by itself, even in idle.
      expect(session.tiltEnabled, isTrue);
      expect(gyroButtonWidget(tester).label, deactivateGyroLabel);
      expect(detail(tester).data, startsWith('Roll +0.0°'));

      await tester.tap(gyroButton());
      await tester.pump();
      expect(session.tiltEnabled, isFalse);
      expect(gyroButtonWidget(tester).label, activateGyroLabel);

      await tester.tap(gyroButton());
      await tester.pump();
      expect(session.tiltEnabled, isTrue);
      expect(gyroButtonWidget(tester).label, deactivateGyroLabel);

      await _closeHome(tester, session);
    });

    testWidgets('activating when the rod is not upright explains why', (
      tester,
    ) async {
      final sensor = StreamController<AccelerometerEvent>.broadcast();
      addTearDown(sensor.close);
      final (session, _) = await _openHome(
        tester,
        mode: PendulumMode.swingUp,
        sensor: sensor,
      );
      sensor.add(_rollEvent(0));
      await tester.pump(const Duration(milliseconds: 100));

      expect(gyroButtonWidget(tester).label, activateGyroLabel);
      expect(gyroButtonWidget(tester).blockedReason, 'Swing-up in progress');
      await tester.tap(gyroButton());
      await tester.pump();
      expect(session.tiltEnabled, isFalse);
      expect(find.text('Swing-up in progress'), findsOneWidget);

      await _closeHome(tester, session);
    });

    testWidgets('not available: message, blocked button, buttons work', (
      tester,
    ) async {
      final (session, link) = await _openHome(
        tester,
        mode: PendulumMode.stabilize,
      );
      await tester.pump(const Duration(milliseconds: 1100));

      expect(find.text(tiltUnavailableText), findsOneWidget);
      expect(gyroButtonWidget(tester).label, activateGyroLabel);
      expect(gyroButtonWidget(tester).blockedReason, 'Gyro not available');
      expect(find.byKey(const ValueKey('tilt-bar')), findsNothing);

      expect(_buttonWidget(tester, 'Left').blockedReason, isNull);
      final gesture = await tester.startGesture(
        tester.getCenter(_button('Left')),
      );
      await tester.pump(const Duration(milliseconds: 150));
      expect(session.holdDirection, HoldDirection.left);
      await gesture.up();
      await tester.pump(const Duration(milliseconds: 150));
      expect(link.setTargets, isNotEmpty);

      await _closeHome(tester, session);
    });

    testWidgets('while the sensor is being checked the button is blocked', (
      tester,
    ) async {
      final sensor = StreamController<AccelerometerEvent>.broadcast();
      addTearDown(sensor.close);
      final (session, _) = await _openHome(
        tester,
        mode: PendulumMode.stabilize,
        sensor: sensor,
      );
      expect(detail(tester).data, 'Checking gyro...');
      expect(gyroButtonWidget(tester).blockedReason, isNotNull);
      await tester.pump(const Duration(milliseconds: 1100));
      expect(find.text(tiltUnavailableText), findsOneWidget);

      await _closeHome(tester, session);
    });
  });

  group('gyro on hides the move buttons', () {
    testWidgets('Left / Center / Right are absent while the gyro is on', (
      tester,
    ) async {
      final sensor = StreamController<AccelerometerEvent>.broadcast();
      addTearDown(sensor.close);
      final (session, link) = await _openHome(
        tester,
        mode: PendulumMode.stabilize,
        sensor: sensor,
      );
      sensor.add(_rollEvent(0));
      await tester.pump(const Duration(milliseconds: 100));
      expect(session.tiltEnabled, isTrue);

      expect(_button('Left'), findsNothing);
      expect(_button('Center'), findsNothing);
      expect(_button('Right'), findsNothing);
      expect(gyroButtonWidget(tester).label, 'Deactivate gyro');

      link.sent.clear();
      await tester.tap(gyroButton());
      await tester.pump();
      expect(session.tiltEnabled, isFalse);
      expect(gyroButtonWidget(tester).label, 'Activate gyro');
      expect(_button('Left'), findsOneWidget);
      expect(_button('Center'), findsOneWidget);
      expect(_button('Right'), findsOneWidget);
      expect(_buttonWidget(tester, 'Left').blockedReason, isNull);

      await tester.tap(_button('Center'));
      await tester.pump();
      expect(find.text('Sent: Center'), findsOneWidget);
      expect(link.setTargets.single.targetCartPositionMeters, 0);

      await _closeHome(tester, session);
    });
  });

  group('layout', () {
    testWidgets('fits a 375x812 phone with everything visible', (tester) async {
      final sensor = StreamController<AccelerometerEvent>.broadcast();
      addTearDown(sensor.close);
      final (session, _) = await _openHome(
        tester,
        mode: PendulumMode.stabilize,
        sensor: sensor,
        surfaceSize: const Size(375, 812),
      );
      sensor.add(_rollEvent(0));
      await tester.pump(const Duration(milliseconds: 100));

      expect(tester.takeException(), isNull);
      for (final label in [
        'Hold upright',
        'Stop',
        'Deactivate gyro',
        'EMERGENCY STOP',
      ]) {
        final rect = tester.getRect(_button(label));
        // A hair of float noise from fractional offsets is not a smaller button.
        expect(rect.height, greaterThanOrEqualTo(47.99), reason: label);
        expect(rect.width, greaterThanOrEqualTo(47.99), reason: label);
        expect(rect.bottom, lessThanOrEqualTo(812), reason: label);
        expect(rect.top, greaterThanOrEqualTo(0), reason: label);
      }
      expect(
        tester.getRect(find.byKey(const ValueKey('tilt-card'))).bottom,
        lessThanOrEqualTo(tester.getRect(_button('Hold upright')).top),
      );
      // The twin view keeps a usable area.
      expect(tester.getSize(find.byType(TwinView)).height, greaterThan(100));

      // Gyro off: the move row comes back and still fits.
      await tester.tap(gyroButton());
      await tester.pump();
      expect(tester.takeException(), isNull);
      for (final label in ['Left', 'Center', 'Right', 'Hold upright']) {
        final rect = tester.getRect(_button(label));
        expect(rect.height, greaterThanOrEqualTo(47.99), reason: label);
        expect(rect.bottom, lessThanOrEqualTo(812), reason: label);
        expect(rect.top, greaterThanOrEqualTo(0), reason: label);
      }
      expect(tester.getSize(find.byType(TwinView)).height, greaterThan(100));

      await _closeHome(tester, session);
    });
  });

  group('status line while driving', () {
    Future<void> show(
      WidgetTester tester, {
      CommandFeedback? feedback,
      double? driving,
      bool stopped = false,
      bool compact = false,
    }) => tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: CommandStatusLine(
            feedback: feedback,
            drivingVelocityMetersPerSecond: driving,
            driveJustStopped: stopped,
            compact: compact,
          ),
        ),
      ),
    );

    testWidgets('shows the drive and keeps the height fixed', (tester) async {
      await show(tester);
      expect(find.text('No command sent yet'), findsOneWidget);
      final height = tester
          .getSize(find.byKey(const ValueKey('command-status-line')))
          .height;

      await show(tester, driving: -0.2);
      expect(find.text('Driving left 0.20 m/s'), findsOneWidget);
      await show(tester, driving: 0.1);
      expect(find.text('Driving right 0.10 m/s'), findsOneWidget);
      await show(tester, stopped: true);
      expect(find.text('Drive stopped'), findsOneWidget);
      for (final feedback in [
        null,
        const CommandFeedback(
          label: 'Stop',
          status: CommandFeedbackStatus.accepted,
        ),
      ]) {
        await show(tester, feedback: feedback, driving: 0.3);
        expect(
          tester
              .getSize(find.byKey(const ValueKey('command-status-line')))
              .height,
          height,
        );
      }

      // A blocked message wins over the drive text.
      await show(
        tester,
        feedback: const CommandFeedback(
          label: 'Gyro',
          status: CommandFeedbackStatus.blocked,
          message: 'Gyro released: telemetry stale',
        ),
        driving: 0.2,
      );
      expect(find.text('Gyro released: telemetry stale'), findsOneWidget);

      // Compact: one line, also fixed.
      await show(tester, compact: true);
      final compactHeight = tester
          .getSize(find.byKey(const ValueKey('command-status-line')))
          .height;
      expect(compactHeight, lessThan(height));
      await show(tester, compact: true, driving: -0.3);
      expect(find.text('Driving left 0.30 m/s'), findsOneWidget);
      expect(
        tester
            .getSize(find.byKey(const ValueKey('command-status-line')))
            .height,
        compactHeight,
      );
    });
  });
}
