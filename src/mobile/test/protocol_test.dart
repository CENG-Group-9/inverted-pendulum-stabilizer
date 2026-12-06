import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/control/target_logic.dart';
import 'package:pendulum_mobile_app/protocol/protocol.dart';

void main() {
  group('parseTelemetryLine', () {
    test('parses the four team fields in order', () {
      final telemetry = parseTelemetryLine('0.12,-0.05,0.0314,-0.21')!;
      expect(telemetry.cartPositionMeters, 0.12);
      expect(telemetry.cartVelocityMetersPerSecond, -0.05);
      expect(telemetry.rodAngleRadians, 0.0314);
      expect(telemetry.rodAngularVelocityRadiansPerSecond, -0.21);
    });

    test('leaves the optional fields unknown', () {
      final telemetry = parseTelemetryLine('0,0,0,0')!;
      expect(telemetry.timeMilliseconds, isNull);
      expect(telemetry.targetCartPositionMeters, isNull);
      expect(telemetry.mode, isNull);
      expect(telemetry.controller, isNull);
      expect(telemetry.fault, isNull);
    });

    test('tolerates a trailing newline, integers and exponents', () {
      expect(parseTelemetryLine('1,2,3,4\r\n'), isNotNull);
      expect(parseTelemetryLine('1,2,3,4\n'), isNotNull);
      final telemetry = parseTelemetryLine('1e-2,-2,0.5,.25')!;
      expect(telemetry.cartPositionMeters, 0.01);
      expect(telemetry.rodAngularVelocityRadiansPerSecond, 0.25);
    });

    test('wraps the rod angle to (-pi, pi]', () {
      expect(
        parseTelemetryLine('0,0,${3 * math.pi / 2},0')!.rodAngleRadians,
        closeTo(-math.pi / 2, 1e-9),
      );
      expect(
        parseTelemetryLine('0,0,${-math.pi},0')!.rodAngleRadians,
        closeTo(math.pi, 1e-9),
      );
      expect(
        parseTelemetryLine('0,0,${2.5 * math.pi},0')!.rodAngleRadians,
        closeTo(math.pi / 2, 1e-9),
      );
    });

    test('rejects a wrong field count', () {
      for (final line in ['', '1', '1,2,3', '1,2,3,4,5', '1,2,3,', ',1,2,3']) {
        expect(parseTelemetryLine(line), isNull, reason: '"$line"');
      }
    });

    test('rejects non-numbers, NaN and infinity without throwing', () {
      for (final line in [
        'a,b,c,d',
        '1,2,3,x',
        '1,,3,4',
        '1,2,3,4x',
        'nan,0,0,0',
        '0,NaN,0,0',
        '0,0,inf,0',
        '0,0,0,-Infinity',
        '1e999,0,0,0',
      ]) {
        expect(parseTelemetryLine(line), isNull, reason: '"$line"');
      }
    });
  });

  group('parseDeviceMessage', () {
    test('splits a message into lines and ignores empty ones', () {
      final lines = parseDeviceMessage('1,0,0,0\n\n2,0,0,0\r\n\r\n3,0,0,0');
      final positions = [
        for (final line in lines)
          (line as TelemetryLine).telemetry.cartPositionMeters,
      ];
      expect(positions, [1, 2, 3]);
    });

    test('skips bad lines but keeps the good ones', () {
      final lines = parseDeviceMessage('garbage\n1,2,3\n4,0,0,0\n');
      expect(lines.length, 1);
      expect((lines.single as TelemetryLine).telemetry.cartPositionMeters, 4);
    });

    test('an empty or whitespace message gives no lines', () {
      expect(parseDeviceMessage(''), isEmpty);
      expect(parseDeviceMessage('\n \r\n'), isEmpty);
    });
  });

  group('tagged lines', () {
    test('ack accepted and rejected', () {
      final accepted = (parseDeviceLine('ack,17,1') as AckLine).ack;
      expect(accepted.id, 17);
      expect(accepted.accepted, isTrue);
      expect(accepted.reason, isNull);
      final rejected =
          (parseDeviceLine('ack,18,0,rod_not_upright') as AckLine).ack;
      expect(rejected.id, 18);
      expect(rejected.accepted, isFalse);
      expect(rejected.reason, 'rod_not_upright');
      expect((parseDeviceLine('ack,19,0') as AckLine).ack.reason, isNull);
    });

    test('bad acks are ignored', () {
      for (final line in ['ack', 'ack,1', 'ack,x,1', 'ack,1,2', 'ack,1,yes']) {
        expect(parseDeviceLine(line), isNull, reason: line);
      }
    });

    test('mode lines', () {
      PendulumMode? modeOf(String line) =>
          (parseDeviceLine(line) as ModeLine).mode;
      expect(modeOf('mode,stabilize'), PendulumMode.stabilize);
      expect(modeOf('mode,swing_up'), PendulumMode.swingUp);
      expect(modeOf('mode,emergency_stop\r'), PendulumMode.emergencyStop);
      expect(modeOf('mode,idle'), PendulumMode.idle);
      expect(modeOf('mode,fault'), PendulumMode.fault);
      expect(parseDeviceLine('mode,flying'), isNull);
      expect(parseDeviceLine('mode'), isNull);
    });

    test('fault lines', () {
      expect((parseDeviceLine('fault,rod_fell') as FaultLine).name, 'rod_fell');
      expect(parseDeviceLine('fault'), isNull);
      expect(parseDeviceLine('fault,'), isNull);
    });

    test('unknown tags are ignored', () {
      expect(parseDeviceLine('battery,12.1'), isNull);
      expect(parseDeviceLine('hello'), isNull);
    });

    test('tagged lines and samples mix in one message', () {
      final lines = parseDeviceMessage('mode,stabilize\n0.1,0,0,0\nack,5,1\n');
      expect(lines[0], isA<ModeLine>());
      expect(lines[1], isA<TelemetryLine>());
      expect(lines[2], isA<AckLine>());
    });
  });

  group('Command', () {
    test('set_target encodes meters with 4 decimals and a newline', () {
      expect(
        const Command.setTarget(17, 0.378).encode(),
        'set_target,17,0.3780\n',
      );
      expect(
        const Command.setTarget(3, -0.12346).encode(),
        'set_target,3,-0.1235\n',
      );
      expect(const Command.setTarget(4, 0).encode(), 'set_target,4,0.0000\n');
    });

    test('negative zero and tiny negatives do not print a minus sign', () {
      expect(
        const Command.setTarget(1, -0.0).encode(),
        'set_target,1,0.0000\n',
      );
      expect(
        const Command.setTarget(1, -0.00001).encode(),
        'set_target,1,0.0000\n',
      );
    });

    test('other commands are the name and the id', () {
      expect(const Command.swingUp(1).encode(), 'swing_up,1\n');
      expect(const Command.holdUpright(2).encode(), 'hold_upright,2\n');
      expect(const Command.idle(3).encode(), 'idle,3\n');
      expect(const Command.emergencyStop(4).encode(), 'emergency_stop,4\n');
    });

    test('heartbeat line', () {
      expect(heartbeatLine, 'heartbeat\n');
    });

    test('every command kind round-trips', () {
      final commands = [
        const Command.swingUp(1),
        const Command.holdUpright(2),
        const Command.setTarget(3, -0.378),
        const Command.idle(4),
        const Command.emergencyStop(5),
      ];
      for (final command in commands) {
        final decoded = Command.tryDecode(command.encode())!;
        expect(decoded.id, command.id);
        expect(decoded.kind, command.kind);
        expect(
          decoded.targetCartPositionMeters,
          command.targetCartPositionMeters,
        );
      }
    });

    test('rejects bad command lines', () {
      for (final line in [
        'nope',
        '',
        'fly,1',
        'idle',
        'idle,x',
        'idle,1,2',
        'set_target,1',
        'set_target,1,x',
        'set_target,1,nan',
      ]) {
        expect(Command.tryDecode(line), isNull, reason: line);
      }
    });

    test('a set_target with a non-finite target is not sendable', () {
      expect(const Command.setTarget(1, double.nan).hasSendableTarget, isFalse);
      expect(
        const Command.setTarget(1, double.negativeInfinity).hasSendableTarget,
        isFalse,
      );
      expect(const Command.setTarget(1, 0.1).hasSendableTarget, isTrue);
      expect(const Command.idle(1).hasSendableTarget, isTrue);
    });

    test('ids increase', () {
      final generator = CommandIdGenerator();
      expect(generator.next(), 1);
      expect(generator.next(), 2);
    });
  });

  group('unit conversions', () {
    test('target limit and hold speed keep the old physical values', () {
      // Old normalized limit 0.9 and hold speed 0.4 per second, times the rail half travel 0.42 m.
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

  group('drive command', () {
    test('encodes velocity with 4 decimals and a newline', () {
      expect(const Command.drive(7, -0.2).encode(), 'drive,7,-0.2000\n');
      expect(const Command.drive(8, 0.3).encode(), 'drive,8,0.3000\n');
      expect(const Command.drive(9, 0).encode(), 'drive,9,0.0000\n');
      expect(const Command.drive(9, -0.0).encode(), 'drive,9,0.0000\n');
      expect(const Command.drive(9, -0.00001).encode(), 'drive,9,0.0000\n');
    });

    test('decodes what it encodes', () {
      for (final velocity in [-0.3, -0.1234, 0.0, 0.2, 0.3]) {
        final decoded = Command.tryDecode(Command.drive(5, velocity).encode())!;
        expect(decoded.kind, CommandKind.drive);
        expect(decoded.id, 5);
        expect(decoded.velocityMetersPerSecond, closeTo(velocity, 5e-5));
        expect(decoded.targetCartPositionMeters, isNull);
      }
      expect(
        Command.tryDecode('drive,12,-0.2500')!.velocityMetersPerSecond,
        -0.25,
      );
    });

    test('rejects bad drive lines', () {
      for (final line in [
        'drive,1',
        'drive,1,x',
        'drive,1,nan',
        'drive,1,inf',
        'drive,x,0.1',
        'drive,1,0.1,2',
      ]) {
        expect(Command.tryDecode(line), isNull, reason: line);
      }
    });

    test('a drive with a non-finite velocity is not sendable', () {
      expect(const Command.drive(1, double.nan).hasSendableTarget, isFalse);
      expect(
        const Command.drive(1, double.infinity).hasSendableTarget,
        isFalse,
      );
      expect(const Command.drive(1, -0.2).hasSendableTarget, isTrue);
    });

    test(
      'speed fades to 0 over braking distance plus 10 mm before the soft limit',
      () {
        // Far from both ends: unchanged.
        expect(driveVelocityWithEndFade(0.2, 0), 0.2);
        expect(driveVelocityWithEndFade(-0.2, 0), -0.2);
        // Halfway through the fade zone toward the right end.
        expect(driveEndFadeDistanceMeters(0.3), closeTo(0.085, 1e-9));
        final halfway = targetLimitMeters - driveEndFadeDistanceMeters(0.2) / 2;
        expect(driveVelocityWithEndFade(0.2, halfway), closeTo(0.1, 1e-9));
        expect(driveVelocityWithEndFade(-0.2, -halfway), closeTo(-0.1, 1e-9));
        // At and beyond the soft limit: 0 toward the end, free away from it.
        expect(driveVelocityWithEndFade(0.2, 0.378), 0);
        expect(driveVelocityWithEndFade(0.2, 0.4), 0);
        expect(driveVelocityWithEndFade(-0.2, 0.4), -0.2);
        expect(driveVelocityWithEndFade(-0.2, -0.378), 0);
        expect(driveVelocityWithEndFade(0.2, -0.4), 0.2);
        // Right at the end the faded speed would only creep: it snaps to exactly 0.
        expect(driveVelocityWithEndFade(0.3, targetLimitMeters - 0.001), 0);
        expect(driveVelocityWithEndFade(-0.3, -targetLimitMeters + 0.001), 0);
        expect(driveVelocityWithEndFade(0.05, targetLimitMeters - 0.001), 0);
        expect(
          driveVelocityWithEndFade(0.3, targetLimitMeters - 0.01),
          closeTo(0.3 * 0.01 / 0.085, 1e-9),
        );
        // Away from the ends a slow (tilt) speed is not snapped.
        expect(driveVelocityWithEndFade(0.003, 0), 0.003);
        // Clamped to the drive range.
        expect(driveVelocityWithEndFade(1, 0), driveMaxSpeedMetersPerSecond);
        expect(driveVelocityWithEndFade(-1, 0), -driveMaxSpeedMetersPerSecond);
        expect(driveVelocityWithEndFade(0, 0.37), 0);
      },
    );
  });
}
