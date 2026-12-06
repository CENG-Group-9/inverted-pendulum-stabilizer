import 'dart:async';
import 'dart:math' as math;

import 'package:flutter/services.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pendulum_mobile_app/logic/command_feedback.dart';
import 'package:pendulum_mobile_app/logic/pendulum_session.dart';
import 'package:pendulum_mobile_app/logic/target_logic.dart';
import 'package:pendulum_mobile_app/communication/pendulum_link.dart';
import 'package:pendulum_mobile_app/communication/protocol.dart';
import 'package:pendulum_mobile_app/ui/control_panel.dart';
import 'package:pendulum_mobile_app/ui/home_page.dart';
import 'package:pendulum_mobile_app/ui/tilt_card.dart';
import 'package:pendulum_mobile_app/rendering/twin_view.dart';
import 'package:sensors_plus/sensors_plus.dart';

/// A link that records commands and answers only when the test says so.
class ScriptedLink implements PendulumLink {
  ScriptedLink({this.isConnected = true});

  final bool isConnected;
  final StreamController<Telemetry> _telemetry = StreamController.broadcast();
  final StreamController<LinkConnectionState> _states =
      StreamController.broadcast();
  final List<Command> sent = [];

  Iterable<Command> get setTargets =>
      sent.where((command) => command.kind == CommandKind.setTarget);

  @override
  Stream<Telemetry> get telemetry => _telemetry.stream;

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
    unawaited(_states.close());
  }

  void emitTelemetry(
    PendulumMode mode, {
    ControllerKind controller = ControllerKind.lqr,
  }) {
    _telemetry.add(
      Telemetry(
        timeMilliseconds: 0,
        cartPositionMeters: 0,
        cartVelocityMetersPerSecond: 0,
        rodAngleRadians: mode == PendulumMode.stabilize ? 0 : math.pi,
        rodAngularVelocityRadiansPerSecond: 0,
        targetCartPositionMeters: 0,
        mode: mode,
        controller: controller,
      ),
    );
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

        expect(_scaleOf(tester, 'Start'), 1);
        final gesture = await tester.startGesture(
          tester.getCenter(_button('Start')),
        );
        await tester.pump(const Duration(milliseconds: 150));
        expect(_scaleOf(tester, 'Start'), ControlButton.pressedScale);
        expect(
          find.descendant(of: _button('Start'), matching: find.byType(InkWell)),
          findsOneWidget,
        );
        await gesture.up();
        await tester.pump(const Duration(milliseconds: 150));
        expect(_scaleOf(tester, 'Start'), 1);
        expect(link.sent.single.kind, CommandKind.start);
        expect(haptics, ['HapticFeedbackType.lightImpact']);

        await _closeHome(tester, session);
      },
    );

    testWidgets('RESET gives a heavy haptic and sends R', (tester) async {
      final haptics = _recordHaptics(tester);
      final (session, link) = await _openHome(
        tester,
        mode: PendulumMode.stabilize,
      );

      await tester.tap(_button(resetLabel));
      await tester.pump();
      expect(haptics, ['HapticFeedbackType.heavyImpact']);
      expect(link.sent.first.kind, CommandKind.reset);

      await _closeHome(tester, session);
    });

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
    testWidgets('Left, Center and Right vanish and the hold stops', (
      tester,
    ) async {
      final sensor = StreamController<AccelerometerEvent>.broadcast();
      addTearDown(sensor.close);
      final (session, link) = await _openHome(
        tester,
        mode: PendulumMode.stabilize,
        sensor: sensor,
      );
      // The gyro is the default: no move buttons while it is checked or on.
      expect(_button('Left'), findsNothing);
      sensor.add(_rollEvent(0));
      await tester.pump(const Duration(milliseconds: 100));
      expect(session.tiltEnabled, isTrue);
      expect(_button('Left'), findsNothing);

      // Switched off by hand, the buttons come back.
      link.emitTelemetry(PendulumMode.stabilize);
      await tester.tap(gyroButton());
      await tester.pump();
      expect(session.tiltEnabled, isFalse);
      expect(_button('Left'), findsOneWidget);

      final gesture = await tester.startGesture(
        tester.getCenter(_button('Left')),
      );
      await tester.pump(const Duration(milliseconds: 150));
      expect(session.holdDirection, HoldDirection.left);

      link.emitTelemetry(PendulumMode.stabilize);
      session.setTiltControl(true);
      await tester.pump(const Duration(milliseconds: 100));
      expect(tester.takeException(), isNull);
      expect(session.tiltEnabled, isTrue);
      expect(session.holdDirection, HoldDirection.none);
      expect(_button('Left'), findsNothing);
      expect(_button('Center'), findsNothing);
      expect(_button('Right'), findsNothing);

      await gesture.up();
      await tester.pump(const Duration(milliseconds: 100));
      expect(tester.takeException(), isNull);
      expect(session.holdDirection, HoldDirection.none);

      await _closeHome(tester, session);
    });

    testWidgets('in idle with a sensor the move buttons stay hidden', (
      tester,
    ) async {
      final sensor = StreamController<AccelerometerEvent>.broadcast();
      addTearDown(sensor.close);
      final (session, _) = await _openHome(
        tester,
        mode: PendulumMode.idle,
        sensor: sensor,
      );
      sensor.add(_rollEvent(0));
      await tester.pump(const Duration(milliseconds: 100));
      expect(session.tiltEnabled, isFalse);
      expect(_button('Left'), findsNothing);
      expect(_button('Start'), findsOneWidget);

      await _closeHome(tester, session);
    });
  });

  group('move buttons', () {
    testWidgets('Left in idle is blocked and sends nothing', (tester) async {
      final (session, link) = await _openHome(tester, mode: PendulumMode.idle);
      expect(_buttonWidget(tester, 'Left').blockedReason, 'Press Start first');
      final gesture = await tester.startGesture(
        tester.getCenter(_button('Left')),
      );
      await tester.pump(const Duration(milliseconds: 300));
      expect(session.holdDirection, HoldDirection.none);
      expect(link.sent, isEmpty);
      expect(find.text('Press Start first'), findsOneWidget);
      await gesture.up();
      await tester.pump();

      await _closeHome(tester, session);
    });

    testWidgets('Left while balancing streams T', (tester) async {
      final (session, link) = await _openHome(
        tester,
        mode: PendulumMode.stabilize,
      );
      final gesture = await tester.startGesture(
        tester.getCenter(_button('Left')),
      );
      await tester.pump(const Duration(milliseconds: 300));
      expect(link.setTargets, isNotEmpty);
      expect(link.setTargets.last.targetCartPositionMeters, lessThan(0));
      await gesture.up();
      await tester.pump(const Duration(milliseconds: 100));
      final count = link.setTargets.length;
      await tester.pump(const Duration(milliseconds: 200));
      expect(link.setTargets.length, count);

      await _closeHome(tester, session);
    });
  });

  group('start and controller buttons', () {
    testWidgets('Start, RL and LQR replace the old mode buttons', (
      tester,
    ) async {
      final (session, _) = await _openHome(tester, mode: PendulumMode.idle);
      for (final label in ['Swing-up', 'Hold upright', 'Stop', 'Manual']) {
        expect(_button(label), findsNothing, reason: label);
      }
      expect(_button('Start'), findsOneWidget);
      expect(_button('RL'), findsOneWidget);
      expect(_button('LQR'), findsOneWidget);

      await _closeHome(tester, session);
    });

    testWidgets('Start is active while swinging up and balancing', (
      tester,
    ) async {
      final (session, link) = await _openHome(tester, mode: PendulumMode.idle);
      expect(_buttonWidget(tester, 'Start').isActive, isFalse);

      for (final mode in [PendulumMode.swingUp, PendulumMode.stabilize]) {
        link.emitTelemetry(mode);
        // One frame delivers the sample, the next one shows it.
        await tester.pump();
        await tester.pump();
        expect(_buttonWidget(tester, 'Start').isActive, isTrue);
        expect(_buttonWidget(tester, 'Start').blockedReason, 'Already running');
      }

      await _closeHome(tester, session);
    });

    testWidgets('the controller buttons follow the telemetry', (tester) async {
      final (session, link) = await _openHome(tester, mode: PendulumMode.idle);
      expect(_buttonWidget(tester, 'LQR').isActive, isTrue);
      expect(_buttonWidget(tester, 'RL').isActive, isFalse);

      link.emitTelemetry(PendulumMode.idle, controller: ControllerKind.rl);
      await tester.pump();
      await tester.pump();
      expect(_buttonWidget(tester, 'RL').isActive, isTrue);
      expect(_buttonWidget(tester, 'LQR').isActive, isFalse);

      await _closeHome(tester, session);
    });

    testWidgets('RL is blocked while balancing', (tester) async {
      final (session, link) = await _openHome(
        tester,
        mode: PendulumMode.stabilize,
      );
      expect(_buttonWidget(tester, 'RL').blockedReason, 'Press Reset first');
      await tester.tap(_button('RL'));
      await tester.pump();
      expect(find.text('Press Reset first'), findsOneWidget);
      expect(link.sent, isEmpty);

      await _closeHome(tester, session);
    });
  });

  group('status line', () {
    testWidgets('Start shows sent, then done from the telemetry', (
      tester,
    ) async {
      final (session, link) = await _openHome(tester, mode: PendulumMode.idle);
      expect(find.text('No command sent yet'), findsOneWidget);

      await tester.tap(_button('Start'));
      await tester.pump();
      expect(find.text('Sent: Start'), findsOneWidget);

      link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      expect(find.text('Sent: Start'), findsOneWidget);

      link.emitTelemetry(PendulumMode.swingUp);
      await tester.pump();
      expect(find.text('✓ Done'), findsOneWidget);
      expect(find.text('Sent: Start'), findsNothing);

      await _closeHome(tester, session);
    });

    testWidgets('a controller pick is done once the telemetry shows it', (
      tester,
    ) async {
      final (session, link) = await _openHome(tester, mode: PendulumMode.idle);

      await tester.tap(_button('RL'));
      await tester.pump();
      expect(link.sent.single.encode(), 'C,0\n');
      expect(find.text('Sent: RL'), findsOneWidget);

      link.emitTelemetry(PendulumMode.idle, controller: ControllerKind.rl);
      await tester.pump();
      expect(find.text('✓ Done'), findsOneWidget);

      await _closeHome(tester, session);
    });

    testWidgets('no effect within a second reads as no confirmation', (
      tester,
    ) async {
      final (session, _) = await _openHome(tester, mode: PendulumMode.idle);
      await tester.tap(_button('Start'));
      await tester.pump(const Duration(milliseconds: 1100));
      expect(find.text('Sent: Start (no confirmation)'), findsOneWidget);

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

    testWidgets('without a connection Start says so', (tester) async {
      final (session, link) = await _openHome(tester, connected: false);

      await tester.tap(_button('Start'));
      await tester.pump();
      expect(find.text('Not connected'), findsWidgets);
      expect(link.sent, isEmpty);
      expect(_buttonWidget(tester, 'Start').blockedReason, 'Not connected');

      await _closeHome(tester, session);
    });

    testWidgets('RESET is never blocked', (tester) async {
      final (session, _) = await _openHome(tester, connected: false);
      expect(_buttonWidget(tester, resetLabel).blockedReason, isNull);
      await tester.tap(_button(resetLabel));
      await tester.pump();
      expect(session.resetState, ResetState.pending);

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
        mode: PendulumMode.stabilize,
        sensor: sensor,
      );
      sensor.add(_rollEvent(0));
      await tester.pump(const Duration(milliseconds: 100));
      // It turned on by itself while balancing.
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

    testWidgets('in idle the gyro stays off and explains why', (tester) async {
      final sensor = StreamController<AccelerometerEvent>.broadcast();
      addTearDown(sensor.close);
      final (session, link) = await _openHome(
        tester,
        mode: PendulumMode.idle,
        sensor: sensor,
      );
      sensor.add(_rollEvent(0));
      await tester.pump(const Duration(milliseconds: 100));
      expect(session.tiltEnabled, isFalse);
      expect(gyroButtonWidget(tester).blockedReason, 'Press Start first');
      await tester.tap(gyroButton());
      await tester.pump(const Duration(milliseconds: 200));
      expect(session.tiltEnabled, isFalse);
      expect(link.setTargets, isEmpty);

      await _closeHome(tester, session);
    });

    testWidgets('activating during swing-up explains why', (tester) async {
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
      // Keep the telemetry fresh while the sensor check runs out.
      for (var step = 0; step < 11; step++) {
        link.emitTelemetry(PendulumMode.stabilize);
        await tester.pump(const Duration(milliseconds: 100));
      }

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

      link.emitTelemetry(PendulumMode.stabilize);
      await tester.tap(gyroButton());
      await tester.pump();
      expect(session.tiltEnabled, isFalse);
      expect(gyroButtonWidget(tester).label, 'Activate gyro');
      expect(_button('Left'), findsOneWidget);
      expect(_button('Center'), findsOneWidget);
      expect(_button('Right'), findsOneWidget);
      expect(_buttonWidget(tester, 'Left').blockedReason, isNull);

      link.sent.clear();
      await tester.tap(_button('Center'));
      await tester.pump();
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
        'Start',
        'RL',
        'LQR',
        'Deactivate gyro',
        resetLabel,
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
        lessThanOrEqualTo(tester.getRect(_button('Start')).top),
      );
      // The twin view keeps a usable area.
      expect(tester.getSize(find.byType(TwinView)).height, greaterThan(100));

      // Gyro off: the move row comes back and still fits.
      await tester.tap(gyroButton());
      await tester.pump();
      expect(tester.takeException(), isNull);
      for (final label in ['Left', 'Center', 'Right', 'Start']) {
        final rect = tester.getRect(_button(label));
        expect(rect.height, greaterThanOrEqualTo(47.99), reason: label);
        expect(rect.bottom, lessThanOrEqualTo(812), reason: label);
        expect(rect.top, greaterThanOrEqualTo(0), reason: label);
      }
      expect(tester.getSize(find.byType(TwinView)).height, greaterThan(100));

      await _closeHome(tester, session);
    });
  });
}
