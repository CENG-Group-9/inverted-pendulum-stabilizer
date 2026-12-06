import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pendulum_mobile_app/logic/command_feedback.dart';
import 'package:pendulum_mobile_app/communication/pendulum_link.dart';
import 'package:pendulum_mobile_app/communication/protocol.dart';
import 'package:pendulum_mobile_app/ui/command_status_line.dart';
import 'package:pendulum_mobile_app/ui/status_bar.dart';

Future<void> _pumpStatusBar(WidgetTester tester, Telemetry? telemetry) =>
    tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: StatusBar(
            connectionState: LinkConnectionState.connected,
            telemetry: telemetry,
          ),
        ),
      ),
    );

String _bodyText(WidgetTester tester) {
  final texts = tester.widgetList<Text>(find.byType(Text));
  return texts
      .map((text) => text.data ?? text.textSpan?.toPlainText() ?? '')
      .join('|');
}

Telemetry _telemetry({
  double x = 0,
  double v = 0,
  double angle = 0,
  double omega = 0,
  double target = 0,
  PendulumMode mode = PendulumMode.idle,
  ControllerKind controller = ControllerKind.lqr,
}) => Telemetry(
  cartPositionMeters: x,
  cartVelocityMetersPerSecond: v,
  rodAngleRadians: angle,
  rodAngularVelocityRadiansPerSecond: omega,
  targetCartPositionMeters: target,
  controller: controller,
  mode: mode,
);

void main() {
  group('StatusBar', () {
    for (final showConnection in [true, false]) {
      testWidgets('connection label is ${showConnection ? 'shown' : 'hidden'} '
          'when showConnection is $showConnection', (tester) async {
        await tester.pumpWidget(
          MaterialApp(
            home: Scaffold(
              body: StatusBar(
                connectionState: LinkConnectionState.connected,
                telemetry: null,
                showConnection: showConnection,
              ),
            ),
          ),
        );
        expect(
          find.text('Connected'),
          showConnection ? findsOneWidget : findsNothing,
        );
        expect(
          find.byIcon(Icons.circle),
          showConnection ? findsOneWidget : findsNothing,
        );
        expect(_bodyText(tester), contains('Mode: '));
      });
    }

    testWidgets('shows the SI values', (tester) async {
      await _pumpStatusBar(tester, _telemetry(angle: math.pi));
      final text = _bodyText(tester);
      expect(text, contains('Position +0.000 m'));
      expect(text, contains('Angle +3.142 rad'));
      expect(text, contains('Angular speed +0.00 rad/s'));
      expect(text, contains('Target position +0.000 m'));
      expect(text, contains('Mode: Idle'));
      expect(text, contains('Controller: LQR'));
    });

    testWidgets('has no Speed cell and labels the target', (tester) async {
      await _pumpStatusBar(
        tester,
        _telemetry(
          x: 0.1,
          v: -0.2,
          angle: 0.3,
          omega: 0.4,
          target: 0.05,
          mode: PendulumMode.fault,
        ),
      );
      final text = _bodyText(tester);
      expect(text, isNot(contains('Speed -0.200')));
      expect(text, isNot(contains('Fault:')));
      expect(text, contains('Target position +0.050 m'));
      expect(text, contains('Mode: Fault'));
    });

    testWidgets('shows target, mode and controller', (tester) async {
      await _pumpStatusBar(
        tester,
        _telemetry(
          x: 0.1234,
          v: -0.0567,
          angle: -0.0314,
          omega: 1.234,
          target: 0.378,
          mode: PendulumMode.stabilize,
          controller: ControllerKind.rl,
        ),
      );
      final text = _bodyText(tester);
      expect(text, contains('Position +0.123 m'));
      expect(text, contains('Target position +0.378 m'));
      expect(text, contains('Angle -0.031 rad'));
      expect(text, contains('Angular speed +1.23 rad/s'));
      expect(text, contains('Mode: Balancing'));
      expect(text, contains('Controller: RL'));
    });

    testWidgets('shows dashes without telemetry', (tester) async {
      await _pumpStatusBar(tester, null);
      final text = _bodyText(tester);
      expect(text, contains('Position —'));
      expect(text, contains('Angular speed —'));
      expect(text, contains('Target position —'));
      expect(text, contains('Mode: —'));
      expect(text, contains('Controller: —'));
    });

    testWidgets('keeps its height whatever the values are', (tester) async {
      Future<Size> sizeFor(Telemetry? telemetry) async {
        await _pumpStatusBar(tester, telemetry);
        return tester.getSize(find.byType(StatusBar));
      }

      final reference = await sizeFor(null);
      for (final telemetry in [
        _telemetry(
          x: -12345.678,
          v: -9999.999,
          angle: -123.456,
          omega: -99999.99,
          target: -8888.888,
          mode: PendulumMode.swingUp,
        ),
        _telemetry(v: 0.007, angle: 3.1),
      ]) {
        expect(await sizeFor(telemetry), reference);
      }
    });

    test('signedFixed always shows a sign and fixed decimals', () {
      expect(signedFixed(0.0004, 3), '+0.000');
      expect(signedFixed(-0.0004, 3), '+0.000');
      expect(signedFixed(-0.036, 3), '-0.036');
      expect(signedFixed(12.5, 2), '+12.50');
    });
  });

  group('CommandStatusLine', () {
    Future<void> pumpLine(WidgetTester tester, CommandFeedback? feedback) =>
        tester.pumpWidget(
          MaterialApp(
            home: Scaffold(body: CommandStatusLine(feedback: feedback)),
          ),
        );

    testWidgets('has the same height for short and long messages', (
      tester,
    ) async {
      Future<double> heightFor(CommandFeedback? feedback) async {
        await pumpLine(tester, feedback);
        return tester
            .getSize(find.byKey(const ValueKey('command-status-line')))
            .height;
      }

      final none = await heightFor(null);
      final long = await heightFor(
        const CommandFeedback(
          label: 'x',
          status: CommandFeedbackStatus.blocked,
          message: 'A very long message that certainly needs more than one line to show in full on a phone',
        ),
      );
      final accepted = await heightFor(
        const CommandFeedback(
          label: 'Start',
          status: CommandFeedbackStatus.accepted,
        ),
      );
      expect(long, none);
      expect(accepted, none);
    });

    testWidgets('sent', (tester) async {
      await pumpLine(
        tester,
        const CommandFeedback(
          label: 'Start',
          status: CommandFeedbackStatus.sent,
        ),
      );
      expect(find.text('Sent: Start'), findsOneWidget);
    });

    testWidgets('accepted shows done and the label', (tester) async {
      await pumpLine(
        tester,
        const CommandFeedback(
          label: 'Start',
          status: CommandFeedbackStatus.accepted,
        ),
      );
      expect(find.text('✓ Done'), findsOneWidget);
      expect(find.text('Start'), findsOneWidget);
    });

    testWidgets('sent without a confirmation for a second', (tester) async {
      await pumpLine(
        tester,
        const CommandFeedback(
          label: 'Start',
          status: CommandFeedbackStatus.unconfirmed,
        ),
      );
      expect(find.text('Sent: Start (no confirmation)'), findsOneWidget);
    });

    testWidgets('a reset the telemetry does not confirm', (tester) async {
      await pumpLine(
        tester,
        const CommandFeedback(
          label: resetLabel,
          status: CommandFeedbackStatus.unconfirmed,
        ),
      );
      expect(find.text(resetUnconfirmedText), findsOneWidget);
    });
  });
}
