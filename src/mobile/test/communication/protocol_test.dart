import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/logic/target_logic.dart';
import 'package:pendulum_mobile_app/communication/protocol.dart';

void main() {
  group('parseTelemetryLine', () {
    test('parses the seven fields in order', () {
      final telemetry = parseTelemetryLine('0.12,-0.05,0.0314,-0.21,0.1,1,2')!;
      expect(telemetry.cartPositionMeters, 0.12);
      expect(telemetry.cartVelocityMetersPerSecond, -0.05);
      expect(telemetry.rodAngleRadians, 0.0314);
      expect(telemetry.rodAngularVelocityRadiansPerSecond, -0.21);
      expect(telemetry.targetCartPositionMeters, 0.1);
      expect(telemetry.controller, ControllerKind.lqr);
      expect(telemetry.mode, PendulumMode.stabilize);
      expect(telemetry.timeMilliseconds, isNull);
    });

    test('maps every method and state code', () {
      expect(
        parseTelemetryLine('0,0,0,0,0,0,0')!.controller,
        ControllerKind.rl,
      );
      expect(
        [
          for (var state = 0; state < 4; state++)
            parseTelemetryLine('0,0,0,0,0,1,$state')!.mode,
        ],
        [
          PendulumMode.idle,
          PendulumMode.swingUp,
          PendulumMode.stabilize,
          PendulumMode.fault,
        ],
      );
    });

    test('tolerates a trailing newline, spaces and exponents', () {
      expect(parseTelemetryLine('1,2,3,4,0,1,0\r\n'), isNotNull);
      expect(parseTelemetryLine('1, 2, 3, 4, 0, 1, 0'), isNotNull);
      final telemetry = parseTelemetryLine('1e-2,-2,0.5,.25,0,1,0')!;
      expect(telemetry.cartPositionMeters, 0.01);
      expect(telemetry.rodAngularVelocityRadiansPerSecond, 0.25);
    });

    test('wraps the rod angle to (-pi, pi]', () {
      expect(
        parseTelemetryLine('0,0,${3 * math.pi / 2},0,0,1,0')!.rodAngleRadians,
        closeTo(-math.pi / 2, 1e-9),
      );
      expect(
        parseTelemetryLine('0,0,${-math.pi},0,0,1,0')!.rodAngleRadians,
        closeTo(math.pi, 1e-9),
      );
    });

    test('rejects a wrong field count', () {
      for (final line in [
        '',
        '1,2,3,4',
        '1,2,3,4,5,1',
        '1,2,3,4,5,1,0,9',
        '1,2,3,4,5,1,',
      ]) {
        expect(parseTelemetryLine(line), isNull, reason: '"$line"');
      }
    });

    test('rejects non-numbers, NaN, infinity and unknown codes', () {
      for (final line in [
        'a,b,c,d,e,f,g',
        'nan,0,0,0,0,1,0',
        '0,0,inf,0,0,1,0',
        '0,0,0,0,1e999,1,0',
        '0,0,0,0,0,2,0',
        '0,0,0,0,0,1,4',
        '0,0,0,0,0,1.0,0',
        '0,0,0,0,0,-1,0',
        '0,0,0,0,0,1,x',
      ]) {
        expect(parseTelemetryLine(line), isNull, reason: '"$line"');
      }
    });
  });

  group('parseTelemetryMessage', () {
    test('splits a message into lines and skips empty and bad ones', () {
      final samples = parseTelemetryMessage(
        '1,0,0,0,0,1,0\n\n2,0,0,0,0,1,0\r\nack,1,1\nmode,idle\n3,0,0,0,0,1,0',
      );
      expect(samples.map((sample) => sample.cartPositionMeters), [1, 2, 3]);
    });

    test('an empty or whitespace message gives no samples', () {
      expect(parseTelemetryMessage(''), isEmpty);
      expect(parseTelemetryMessage(' \n\r\n'), isEmpty);
    });
  });

  group('Command', () {
    test('S and R are one letter and a newline', () {
      expect(const Command.start().encode(), 'S\n');
      expect(const Command.reset().encode(), 'R\n');
    });

    test('C carries the controller code', () {
      expect(
        const Command.selectController(ControllerKind.rl).encode(),
        'C,0\n',
      );
      expect(
        const Command.selectController(ControllerKind.lqr).encode(),
        'C,1\n',
      );
    });

    test('T encodes meters with 4 decimals, never a minus zero', () {
      expect(const Command.setTarget(0.25).encode(), 'T,0.2500\n');
      expect(const Command.setTarget(-0.123456).encode(), 'T,-0.1235\n');
      expect(const Command.setTarget(-0.0).encode(), 'T,0.0000\n');
      expect(const Command.setTarget(-0.00001).encode(), 'T,0.0000\n');
    });

    test('every command round-trips', () {
      for (final command in [
        const Command.start(),
        const Command.reset(),
        const Command.selectController(ControllerKind.rl),
        const Command.selectController(ControllerKind.lqr),
        const Command.setTarget(-0.3),
      ]) {
        final decoded = Command.tryDecode(command.encode())!;
        expect(decoded.encode(), command.encode());
      }
    });

    test('rejects bad command lines', () {
      for (final line in [
        '',
        'S,1',
        'R,0',
        'C',
        'C,2',
        'C,x',
        'T',
        'T,abc',
        'T,nan',
        'T,1,2',
        'hold_upright,1',
        'heartbeat',
      ]) {
        expect(Command.tryDecode(line), isNull, reason: '"$line"');
      }
    });

    test('a T with a non-finite target is not sendable', () {
      expect(const Command.setTarget(double.nan).hasSendableTarget, isFalse);
      expect(
        const Command.setTarget(double.infinity).hasSendableTarget,
        isFalse,
      );
      expect(const Command.setTarget(0.1).hasSendableTarget, isTrue);
      expect(const Command.start().hasSendableTarget, isTrue);
    });
  });

  group('unit conversions', () {
    test('target limit and hold speed keep the old physical values', () {
      expect(targetLimitMeters, closeTo(0.378, 1e-9));
      expect(holdTargetSpeedMetersPerSecond, closeTo(0.168, 1e-9));
    });

    test('wrapRadians', () {
      expect(wrapRadians(0), 0);
      expect(wrapRadians(math.pi), closeTo(math.pi, 1e-12));
      expect(wrapRadians(-math.pi), closeTo(math.pi, 1e-12));
      expect(wrapRadians(2 * math.pi + 0.5), closeTo(0.5, 1e-12));
      expect(wrapRadians(-0.5 - 2 * math.pi), closeTo(-0.5, 1e-12));
    });
  });
}
