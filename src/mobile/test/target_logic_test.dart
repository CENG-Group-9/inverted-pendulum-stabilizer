import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/control/target_logic.dart';
import 'package:pendulum_mobile_app/protocol/physical_constants.dart';

void main() {
  group('HoldTargetController', () {
    test('moves right at the fixed speed while held', () {
      final controller = HoldTargetController();
      controller.startHold(HoldDirection.right, 0);
      for (var index = 0; index < 20; index++) {
        controller.advance(0.05);
      }
      expect(
        controller.targetMeters,
        closeTo(holdTargetSpeedMetersPerSecond, 1e-9),
      );
    });

    test('moves left from the given start target', () {
      final controller = HoldTargetController();
      controller.startHold(HoldDirection.left, 0.1);
      controller.advance(0.5);
      expect(
        controller.targetMeters,
        closeTo(0.1 - 0.5 * holdTargetSpeedMetersPerSecond, 1e-9),
      );
    });

    test('stops moving after release', () {
      final controller = HoldTargetController();
      controller.startHold(HoldDirection.right, 0);
      controller.advance(0.5);
      controller.stopHold();
      final held = controller.targetMeters;
      controller.advance(1);
      expect(controller.targetMeters, held);
      expect(controller.isHolding, isFalse);
    });

    test('clamps to the target limit', () {
      final controller = HoldTargetController();
      controller.startHold(HoldDirection.right, 0);
      for (var index = 0; index < 100; index++) {
        controller.advance(0.1);
      }
      expect(controller.targetMeters, targetLimitMeters);
      controller.startHold(HoldDirection.left, 0);
      for (var index = 0; index < 100; index++) {
        controller.advance(0.1);
      }
      expect(controller.targetMeters, -targetLimitMeters);
      controller.setTarget(5);
      expect(controller.targetMeters, targetLimitMeters);
    });
  });

  group('tilt', () {
    test('dead zone gives zero target', () {
      expect(targetMetersFromRollDegrees(0), 0);
      expect(targetMetersFromRollDegrees(tiltDeadZoneDegrees), 0);
      expect(targetMetersFromRollDegrees(-tiltDeadZoneDegrees + 0.5), 0);
    });

    test('is linear after the dead zone and symmetric', () {
      final halfWay = (tiltDeadZoneDegrees + tiltFullScaleDegrees) / 2;
      expect(
        targetMetersFromRollDegrees(halfWay),
        closeTo(targetLimitMeters / 2, 1e-9),
      );
      expect(
        targetMetersFromRollDegrees(-halfWay),
        closeTo(-targetLimitMeters / 2, 1e-9),
      );
    });

    test('clamps at the target limit for large tilt', () {
      expect(
        targetMetersFromRollDegrees(tiltFullScaleDegrees),
        closeTo(targetLimitMeters, 1e-9),
      );
      expect(targetMetersFromRollDegrees(80), targetLimitMeters);
      expect(targetMetersFromRollDegrees(-80), -targetLimitMeters);
    });

    test(
      'roll from accelerometer: level is zero, right edge down is positive',
      () {
        expect(
          rollDegreesFromAcceleration(
            accelerationX: 0,
            accelerationY: 0,
            accelerationZ: 9.81,
          ),
          closeTo(0, 1e-9),
        );
        // Right edge down: the measured "up" vector leans toward -x.
        final rightDown = rollDegreesFromAcceleration(
          accelerationX: -4.905,
          accelerationY: 0,
          accelerationZ: 8.5,
        );
        expect(rightDown, closeTo(30, 0.1));
        final leftDown = rollDegreesFromAcceleration(
          accelerationX: 4.905,
          accelerationY: 0,
          accelerationZ: 8.5,
        );
        expect(leftDown, closeTo(-30, 0.1));
      },
    );
  });

  group('moveTowardTarget', () {
    test('steps toward the goal and stops exactly on it', () {
      expect(moveTowardTarget(0, 1, 0.1), closeTo(0.1, 1e-12));
      expect(moveTowardTarget(0, -1, 0.1), closeTo(-0.1, 1e-12));
      expect(moveTowardTarget(0.95, 1, 0.1), 1);
      expect(moveTowardTarget(0.3, 0.3, 0.1), 0.3);
    });
  });

  group('TiltController', () {
    test('has no target before the first sample', () {
      final controller = TiltController();
      expect(controller.hasSample, isFalse);
      expect(controller.levelRollDegrees, isNull);
      expect(controller.targetMeters, isNull);
      expect(controller.setLevel(), isFalse);
    });

    test('the first sample is taken as is', () {
      final controller = TiltController()..addSample(12, 0);
      expect(controller.levelRollDegrees, 12);
      expect(controller.targetMeters, targetMetersFromRollDegrees(12));
    });

    test('low-pass reaches 63 percent of a step after one time constant', () {
      final controller = TiltController()..addSample(0, 0);
      const stepSeconds = 0.01;
      final steps = (tiltSmoothingTimeConstantSeconds / stepSeconds).round();
      for (var index = 0; index < steps; index++) {
        controller.addSample(20, stepSeconds);
      }
      expect(controller.levelRollDegrees, closeTo(20 * (1 - 1 / 2.71828), 0.1));
    });

    test('low-pass result does not depend on how the time is sliced', () {
      final coarse = TiltController()..addSample(0, 0);
      final fine = TiltController()..addSample(0, 0);
      coarse.addSample(20, 0.1);
      for (var index = 0; index < 10; index++) {
        fine.addSample(20, 0.01);
      }
      expect(coarse.levelRollDegrees, closeTo(fine.levelRollDegrees!, 1e-9));
    });

    test('a single noisy sample moves the roll only a little', () {
      final controller = TiltController()..addSample(0, 0);
      controller.addSample(10, 0.05);
      expect(controller.levelRollDegrees, lessThan(3.5));
      expect(controller.levelRollDegrees, greaterThan(0));
    });

    test('does not move for zero or negative time', () {
      final controller = TiltController()..addSample(5, 0);
      controller.addSample(30, 0);
      controller.addSample(30, -1);
      expect(controller.levelRollDegrees, 5);
    });

    test('set level stores the current roll as zero offset', () {
      final controller = TiltController()..addSample(15, 0);
      expect(controller.setLevel(), isTrue);
      expect(controller.zeroOffsetDegrees, 15);
      expect(controller.levelRollDegrees, 0);
      expect(controller.targetMeters, 0);
      // 15 degrees to the right of the new level.
      controller.addSample(30, 10);
      expect(controller.levelRollDegrees, closeTo(15, 0.01));
      expect(controller.targetMeters, targetMetersFromRollDegrees(15));
    });

    test('a level phone held at a comfortable angle gives target zero', () {
      final controller = TiltController()..addSample(-20, 0);
      controller.setLevel();
      for (var index = 0; index < 20; index++) {
        controller.addSample(-20 + 2, 0.05);
      }
      expect(controller.targetMeters, 0);
    });
  });

  group('rollDegreesForOrientation', () {
    double roll(PhoneOrientation orientation, double x, double y, double z) =>
        rollDegreesForOrientation(
          accelerationX: x,
          accelerationY: y,
          accelerationZ: z,
          orientation: orientation,
        );

    test('portrait keeps the old mapping (roll from x)', () {
      expect(roll(PhoneOrientation.portrait, 0, 9.81, 0), closeTo(0, 1e-9));
      expect(roll(PhoneOrientation.portrait, -4.905, 0, 8.5), closeTo(30, 0.1));
      expect(roll(PhoneOrientation.portrait, 4.905, 0, 8.5), closeTo(-30, 0.1));
      expect(
        roll(PhoneOrientation.portrait, -4.905, 9, 3),
        rollDegreesFromAcceleration(
          accelerationX: -4.905,
          accelerationY: 9,
          accelerationZ: 3,
        ),
      );
    });

    test('landscape left (top of the phone to the left): roll from y', () {
      // Level: gravity "up" is along +x.
      expect(
        roll(PhoneOrientation.landscapeLeft, 9.81, 0, 0),
        closeTo(0, 1e-9),
      );
      // Right edge of the screen (the phone's -y edge) down: the "up" vector leans toward +y.
      expect(
        roll(PhoneOrientation.landscapeLeft, 8.5, 4.905, 0),
        closeTo(30, 0.1),
      );
      expect(
        roll(PhoneOrientation.landscapeLeft, 8.5, -4.905, 0),
        closeTo(-30, 0.1),
      );
    });

    test('landscape right (top of the phone to the right): roll from -y', () {
      // Level: gravity "up" is along -x.
      expect(
        roll(PhoneOrientation.landscapeRight, -9.81, 0, 0),
        closeTo(0, 1e-9),
      );
      // Right edge of the screen (the phone's +y edge) down: the "up" vector leans toward -y.
      expect(
        roll(PhoneOrientation.landscapeRight, -8.5, -4.905, 0),
        closeTo(30, 0.1),
      );
      expect(
        roll(PhoneOrientation.landscapeRight, -8.5, 4.905, 0),
        closeTo(-30, 0.1),
      );
    });

    test('the same physical tilt gives the same sign in every orientation', () {
      // 20 degrees, right edge of the screen down, expressed in each posture.
      const g = 9.81;
      final sine = g * math.sin(20 * math.pi / 180);
      final cosine = g * math.cos(20 * math.pi / 180);
      expect(
        roll(PhoneOrientation.portrait, -sine, 0, cosine),
        closeTo(20, 1e-6),
      );
      expect(
        roll(PhoneOrientation.landscapeLeft, cosine, sine, 0),
        closeTo(20, 1e-6),
      );
      expect(
        roll(PhoneOrientation.landscapeRight, -cosine, -sine, 0),
        closeTo(20, 1e-6),
      );
    });

    test('the landscape side comes from gravity along x', () {
      expect(
        landscapeSideFromAccelerationX(9.5),
        PhoneOrientation.landscapeLeft,
      );
      expect(
        landscapeSideFromAccelerationX(-9.5),
        PhoneOrientation.landscapeRight,
      );
      expect(landscapeSideFromAccelerationX(1), isNull);
      expect(landscapeSideFromAccelerationX(-3.9), isNull);
    });
  });

  group('driveVelocityFromRollDegrees', () {
    test('dead zone, linear to full scale, sign follows the roll', () {
      expect(driveVelocityFromRollDegrees(0, 0.2), 0);
      expect(driveVelocityFromRollDegrees(tiltDeadZoneDegrees, 0.2), 0);
      expect(driveVelocityFromRollDegrees(-tiltDeadZoneDegrees, 0.2), 0);
      expect(
        driveVelocityFromRollDegrees(tiltFullScaleDegrees, 0.2),
        closeTo(0.2, 1e-12),
      );
      expect(
        driveVelocityFromRollDegrees(-tiltFullScaleDegrees, 0.3),
        closeTo(-0.3, 1e-12),
      );
      expect(driveVelocityFromRollDegrees(80, 0.1), closeTo(0.1, 1e-12));
      expect(driveVelocityFromRollDegrees(14.5, 0.2), closeTo(0.1, 1e-12));
    });

    test(
      'TiltController gives a drive speed and forgets everything on reset',
      () {
        final controller = TiltController();
        expect(controller.driveVelocityMetersPerSecond(0.2), isNull);
        controller.addSample(14.5, 0);
        expect(
          controller.driveVelocityMetersPerSecond(0.2),
          closeTo(0.1, 1e-12),
        );
        controller.setLevel();
        expect(controller.driveVelocityMetersPerSecond(0.2), 0);
        controller.reset();
        expect(controller.hasSample, isFalse);
        expect(controller.zeroOffsetDegrees, 0);
        expect(controller.levelRollDegrees, isNull);
        controller.addSample(10, 0);
        expect(controller.levelRollDegrees, 10);
      },
    );
  });
}
