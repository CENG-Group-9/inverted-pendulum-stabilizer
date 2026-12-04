import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/link/simulation_constants.dart';
import 'package:pendulum_mobile_app/link/cart_pole_simulator.dart';
import 'package:pendulum_mobile_app/protocol/protocol.dart';

const double _stepSeconds = 0.02;

double _radians(double degrees) => degrees * math.pi / 180;

double _degrees(double radians) => radians * 180 / math.pi;

/// Steps the simulator and calls [onStep] after every tick; returns the final telemetry.
Telemetry _run(
  CartPoleSimulator simulator,
  double durationSeconds, {
  void Function(Telemetry telemetry)? onStep,
}) {
  final stepCount = (durationSeconds / _stepSeconds).round();
  for (var index = 0; index < stepCount; index++) {
    simulator.step(_stepSeconds);
    onStep?.call(simulator.telemetry);
  }
  return simulator.telemetry;
}

/// What happened between a swing_up command from upright and the catch.
class _SwingUpOutcome {
  double caughtAtSeconds = double.nan;
  double angleSpanDegrees = 0;
  int bottomCrossings = 0;
  double maxSwingFromHangingDegrees = 0;
  double maxCartSpeedMetersPerSecond = 0;
  bool sawFault = false;
}

_SwingUpOutcome _swingUpFromUpright(double cartPositionMeters) {
  final simulator = CartPoleSimulator(
    initialCartPositionMeters: cartPositionMeters,
    initialRodAngleRadians: _radians(2),
    initialMode: PendulumMode.stabilize,
  );
  _run(simulator, 2);
  expect(simulator.handleCommand(const Command.swingUp(1)).accepted, isTrue);
  expect(simulator.mode, PendulumMode.swingUp);

  final outcome = _SwingUpOutcome();
  final startSeconds = simulator.elapsedSeconds;
  var previousAngleDegrees = _degrees(simulator.telemetry.rodAngleRadians);
  var unwrappedDegrees = 0.0;
  var minimumUnwrappedDegrees = 0.0;
  var maximumUnwrappedDegrees = 0.0;
  var reachedBottom = false;
  var caught = false;
  _run(
    simulator,
    20,
    onStep: (telemetry) {
      if (caught) return;
      var delta = _degrees(telemetry.rodAngleRadians) - previousAngleDegrees;
      if (delta > 180) delta -= 360;
      if (delta < -180) delta += 360;
      if (previousAngleDegrees * _degrees(telemetry.rodAngleRadians) < 0 &&
          previousAngleDegrees.abs() > 90 &&
          _degrees(telemetry.rodAngleRadians).abs() > 90) {
        outcome.bottomCrossings++;
      }
      previousAngleDegrees = _degrees(telemetry.rodAngleRadians);
      unwrappedDegrees += delta;
      minimumUnwrappedDegrees = math.min(
        minimumUnwrappedDegrees,
        unwrappedDegrees,
      );
      maximumUnwrappedDegrees = math.max(
        maximumUnwrappedDegrees,
        unwrappedDegrees,
      );
      outcome.angleSpanDegrees =
          maximumUnwrappedDegrees - minimumUnwrappedDegrees;
      if (_degrees(telemetry.rodAngleRadians).abs() > 150) reachedBottom = true;
      // Swing amplitude is measured while swinging low, before the final run-up.
      if (reachedBottom &&
          outcome.bottomCrossings < swingLowEnergyBottomCrossings) {
        outcome.maxSwingFromHangingDegrees = math.max(
          outcome.maxSwingFromHangingDegrees,
          180 - _degrees(telemetry.rodAngleRadians).abs(),
        );
      }
      outcome.maxCartSpeedMetersPerSecond = math.max(
        outcome.maxCartSpeedMetersPerSecond,
        telemetry.cartVelocityMetersPerSecond.abs(),
      );
      if (telemetry.fault != null) outcome.sawFault = true;
      if (telemetry.mode == PendulumMode.stabilize) {
        caught = true;
        outcome.caughtAtSeconds = simulator.elapsedSeconds - startSeconds;
      }
    },
  );
  return outcome;
}

/// Runs [command] until the catch (or [limitSeconds]), then holds [holdSeconds]; null if all went well.
String? _catchAndHold(
  CartPoleSimulator simulator,
  Command command, {
  required double limitSeconds,
  required double holdSeconds,
}) {
  simulator.handleCommand(command);
  var caught = false;
  final stepCount = (limitSeconds / _stepSeconds).round();
  for (var index = 0; index < stepCount && !caught; index++) {
    simulator.step(_stepSeconds);
    final telemetry = simulator.telemetry;
    if (telemetry.fault != null) return 'fault ${telemetry.fault} before catch';
    caught = telemetry.mode == PendulumMode.stabilize;
  }
  if (!caught) return 'never caught';
  final holdStepCount = (holdSeconds / _stepSeconds).round();
  for (var index = 0; index < holdStepCount; index++) {
    simulator.step(_stepSeconds);
    if (simulator.mode != PendulumMode.stabilize) {
      return 'lost the rod: ${simulator.fault}';
    }
  }
  return null;
}

void main() {
  group('stabilize', () {
    test('keeps the rod within 10 degrees for 10 s from a 5 degree offset', () {
      final simulator = CartPoleSimulator(
        initialRodAngleRadians: _radians(5),
        initialMode: PendulumMode.stabilize,
      );
      var worstAngleDegrees = 0.0;
      final last = _run(
        simulator,
        10,
        onStep: (telemetry) {
          worstAngleDegrees =
              worstAngleDegrees < _degrees(telemetry.rodAngleRadians).abs()
              ? _degrees(telemetry.rodAngleRadians).abs()
              : worstAngleDegrees;
        },
      );
      expect(worstAngleDegrees, lessThan(10));
      expect(last.mode, PendulumMode.stabilize);
      expect(last.fault, isNull);
    });

    test('moves the cart to target 0.5 within 0.05 in 6 s while upright', () {
      final simulator = CartPoleSimulator(
        initialRodAngleRadians: _radians(5),
        initialMode: PendulumMode.stabilize,
      );
      final ack = simulator.handleCommand(
        const Command.setTarget(1, 0.5 * railHalfTravelMeters),
      );
      expect(ack.accepted, isTrue);
      var worstAngleDegrees = 0.0;
      final last = _run(
        simulator,
        6,
        onStep: (telemetry) {
          worstAngleDegrees =
              worstAngleDegrees < _degrees(telemetry.rodAngleRadians).abs()
              ? _degrees(telemetry.rodAngleRadians).abs()
              : worstAngleDegrees;
        },
      );
      expect(
        last.cartPositionMeters,
        closeTo(0.5 * railHalfTravelMeters, 0.05 * railHalfTravelMeters),
      );
      expect(worstAngleDegrees, lessThan(10));
    });

    test('clamps set_target to the target limit', () {
      final simulator = CartPoleSimulator(
        initialRodAngleRadians: _radians(0),
        initialMode: PendulumMode.stabilize,
      );
      simulator.handleCommand(
        const Command.setTarget(1, 3 * railHalfTravelMeters),
      );
      expect(simulator.telemetry.targetCartPositionMeters, targetLimitMeters);
      simulator.handleCommand(
        const Command.setTarget(2, -3 * railHalfTravelMeters),
      );
      expect(simulator.telemetry.targetCartPositionMeters, -targetLimitMeters);
    });
  });

  group('free swing', () {
    test('released from 90 degrees the rod decays within a minute', () {
      final simulator = CartPoleSimulator(initialRodAngleRadians: _radians(90));
      double amplitudeFromHangingDegrees(Telemetry telemetry) =>
          (180 - _degrees(telemetry.rodAngleRadians).abs()).abs();
      var firstTenSeconds = 0.0;
      _run(
        simulator,
        10,
        onStep: (telemetry) {
          firstTenSeconds = math.max(
            firstTenSeconds,
            amplitudeFromHangingDegrees(telemetry),
          );
        },
      );
      var lastTenSeconds = 0.0;
      _run(
        simulator,
        50,
        onStep: (telemetry) {
          if (simulator.elapsedSeconds > 50) {
            lastTenSeconds = math.max(
              lastTenSeconds,
              amplitudeFromHangingDegrees(telemetry),
            );
          }
        },
      );
      expect(
        firstTenSeconds,
        greaterThan(60),
        reason: 'should swing for several seconds',
      );
      expect(lastTenSeconds, lessThan(1));
      expect(simulator.mode, PendulumMode.idle);
    });
  });

  group('swing_up', () {
    test('swing-up from hanging: a few growing swings, within the motor top speed and the rail', () {
      final simulator = CartPoleSimulator();
      expect(
        simulator.handleCommand(const Command.swingUp(1)).accepted,
        isTrue,
      );
      var reachedStabilizeAt = -1.0;
      var peakSpeedMetersPerSecond = 0.0;
      var peakTravelMeters = 0.0;
      var reversals = 0;
      var lastDirection = 0;
      var previousAngleDegrees = _degrees(simulator.telemetry.rodAngleRadians);
      var unwrappedAngleDegrees = previousAngleDegrees;
      var lowestUnwrappedDegrees = unwrappedAngleDegrees;
      var highestUnwrappedDegrees = unwrappedAngleDegrees;
      _run(
        simulator,
        10,
        onStep: (telemetry) {
          var change =
              _degrees(telemetry.rodAngleRadians) - previousAngleDegrees;
          if (change > 180) change -= 360;
          if (change < -180) change += 360;
          previousAngleDegrees = _degrees(telemetry.rodAngleRadians);
          unwrappedAngleDegrees += change;
          lowestUnwrappedDegrees = math.min(
            lowestUnwrappedDegrees,
            unwrappedAngleDegrees,
          );
          highestUnwrappedDegrees = math.max(
            highestUnwrappedDegrees,
            unwrappedAngleDegrees,
          );
          peakSpeedMetersPerSecond = math.max(
            peakSpeedMetersPerSecond,
            telemetry.cartVelocityMetersPerSecond.abs(),
          );
          peakTravelMeters = math.max(
            peakTravelMeters,
            telemetry.cartPositionMeters.abs(),
          );
          expect(
            telemetry.fault,
            isNull,
            reason: 'no limit hit or other fault',
          );
          if (reachedStabilizeAt < 0) {
            // A swing ends where the rod's direction of rotation flips (30 deg/s hysteresis).
            final rate = _degrees(telemetry.rodAngularVelocityRadiansPerSecond);
            if (rate.abs() > 30) {
              final direction = rate > 0 ? 1 : -1;
              if (lastDirection != 0 && direction != lastDirection) {
                reversals++;
              }
              lastDirection = direction;
            }
            if (telemetry.mode == PendulumMode.stabilize) {
              reachedStabilizeAt = telemetry.timeMilliseconds! / 1000;
              expect(_degrees(telemetry.rodAngleRadians).abs(), lessThan(20));
            }
          }
        },
      );
      expect(
        reachedStabilizeAt,
        greaterThan(0),
        reason: 'never reached stabilize',
      );
      final swings = reversals / 2;
      // ignore: avoid_print
      print(
        'MEASURED swing-up from hanging: stabilize at $reachedStabilizeAt s, '
        '$swings swings, peak cart speed '
        '${peakSpeedMetersPerSecond.toStringAsFixed(2)} m/s, peak travel '
        '${peakTravelMeters.toStringAsFixed(3)} m',
      );
      expect(reachedStabilizeAt, inInclusiveRange(4, 9));
      // The speed fade keeps the whole run (swing-up, the catch and the balancing after it) below its hard limit.
      expect(
        peakSpeedMetersPerSecond,
        lessThanOrEqualTo(swingMaxSpeedMetersPerSecond),
      );
      expect(peakTravelMeters, lessThanOrEqualTo(0.25));
      expect(swings, inInclusiveRange(4, 6));
      final fullRotations =
          (highestUnwrappedDegrees - lowestUnwrappedDegrees) / 360;
      expect(fullRotations, lessThanOrEqualTo(1), reason: 'no spinning');
      // Caught and then balanced for the rest of the run.
      expect(simulator.telemetry.mode, PendulumMode.stabilize);
      expect(_degrees(simulator.telemetry.rodAngleRadians).abs(), lessThan(5));
    });

    test('catches within 9 s without a limit hit from every start', () {
      const starts = [
        (cart: 0.0, angle: 178.0),
        (cart: 0.4, angle: 170.0),
        (cart: -0.3, angle: 150.0),
        (cart: -0.3, angle: -175.0),
        (cart: 0.3, angle: 160.0),
        (cart: 0.0, angle: -178.0),
      ];
      for (final start in starts) {
        final simulator = CartPoleSimulator(
          initialCartPositionMeters: start.cart * railHalfTravelMeters,
          initialRodAngleRadians: _radians(start.angle),
        );
        simulator.handleCommand(const Command.swingUp(1));
        var caughtAt = -1.0;
        var peakSpeedMetersPerSecond = 0.0;
        _run(
          simulator,
          9,
          onStep: (telemetry) {
            expect(telemetry.fault, isNull, reason: 'start $start');
            peakSpeedMetersPerSecond = math.max(
              peakSpeedMetersPerSecond,
              telemetry.cartVelocityMetersPerSecond.abs(),
            );
            if (caughtAt < 0 && telemetry.mode == PendulumMode.stabilize) {
              caughtAt = simulator.elapsedSeconds;
            }
          },
        );
        expect(caughtAt, greaterThan(0), reason: 'start $start never caught');
        expect(simulator.mode, PendulumMode.stabilize, reason: 'start $start');
        expect(simulator.telemetry.fault, isNull);
        expect(
          peakSpeedMetersPerSecond,
          lessThanOrEqualTo(swingMaxSpeedMetersPerSecond),
          reason: 'start $start',
        );
      }
    });
  });

  group('catch sweeps (seeded)', () {
    test('100 random hanging starts are all caught and held for 8 s', () {
      final random = math.Random(7);
      final failures = <String>[];
      for (var index = 0; index < 100; index++) {
        final cart = (random.nextDouble() * 2 - 1) * 0.9;
        // A quarter of the starts begin far from hanging (+-90 degrees).
        final spreadDegrees = index % 4 == 0 ? 90 : 12;
        final angle = 180 + (random.nextDouble() * 2 - 1) * spreadDegrees;
        final failure = _catchAndHold(
          CartPoleSimulator(
            initialCartPositionMeters: cart * railHalfTravelMeters,
            initialRodAngleRadians: _radians(angle),
          ),
          const Command.swingUp(1),
          limitSeconds: 20,
          holdSeconds: 8,
        );
        if (failure != null) failures.add('cart $cart angle $angle: $failure');
      }
      expect(failures, isEmpty);
    });

    test('30 swing-ups from upright are all caught again and held for 8 s', () {
      final random = math.Random(11);
      final failures = <String>[];
      for (var index = 0; index < 30; index++) {
        final cart = (random.nextDouble() * 2 - 1) * 0.9;
        final simulator = CartPoleSimulator(
          initialCartPositionMeters: cart * railHalfTravelMeters,
          initialRodAngleRadians: _radians((random.nextDouble() * 2 - 1) * 4),
          initialMode: PendulumMode.stabilize,
        );
        _run(simulator, 2);
        final failure = _catchAndHold(
          simulator,
          const Command.swingUp(1),
          limitSeconds: 25,
          holdSeconds: 8,
        );
        if (failure != null) failures.add('cart $cart: $failure');
      }
      expect(failures, isEmpty);
    });

    test('hold_upright from hanging at the rail ends and centre holds 8 s', () {
      final failures = <String>[];
      for (final cart in [-0.9, -0.5, 0.0, 0.5, 0.9]) {
        final failure = _catchAndHold(
          CartPoleSimulator(
            initialCartPositionMeters: cart * railHalfTravelMeters,
            initialRodAngleRadians: _radians(178),
          ),
          const Command.holdUpright(1),
          limitSeconds: 30,
          holdSeconds: 8,
        );
        if (failure != null) failures.add('cart $cart: $failure');
      }
      expect(failures, isEmpty);
    });
  });

  group('stabilized at rest', () {
    test('a caught cart sits still: low velocity noise, no hunting', () {
      final simulator = CartPoleSimulator();
      simulator.handleCommand(const Command.swingUp(1));
      _run(simulator, 8);
      expect(simulator.mode, PendulumMode.stabilize);
      // Let the catch transient die out, then watch 5 s at target 0.
      _run(simulator, 4);
      var count = 0;
      var velocitySquares = 0.0;
      var rateSquares = 0.0;
      var lowestPosition = double.infinity;
      var highestPosition = -double.infinity;
      _run(
        simulator,
        5,
        onStep: (telemetry) {
          count++;
          velocitySquares +=
              telemetry.cartVelocityMetersPerSecond *
              telemetry.cartVelocityMetersPerSecond;
          rateSquares +=
              _degrees(telemetry.rodAngularVelocityRadiansPerSecond) *
              _degrees(telemetry.rodAngularVelocityRadiansPerSecond);
          lowestPosition = math.min(
            lowestPosition,
            telemetry.cartPositionMeters,
          );
          highestPosition = math.max(
            highestPosition,
            telemetry.cartPositionMeters,
          );
        },
      );
      expect(math.sqrt(velocitySquares / count), lessThan(0.05));
      expect(math.sqrt(rateSquares / count), lessThan(5));
      expect(highestPosition - lowestPosition, lessThan(0.01));
      expect(simulator.mode, PendulumMode.stabilize);
    });
  });

  group('stabilize after swing-up', () {
    test('holds through a target step to 0.5 with |angle| < 10 degrees', () {
      final simulator = CartPoleSimulator();
      simulator.handleCommand(const Command.swingUp(1));
      _run(simulator, 8);
      expect(simulator.mode, PendulumMode.stabilize);
      expect(
        simulator
            .handleCommand(
              const Command.setTarget(2, 0.5 * railHalfTravelMeters),
            )
            .accepted,
        isTrue,
      );
      var worstAngleDegrees = 0.0;
      final last = _run(
        simulator,
        12,
        onStep: (telemetry) {
          worstAngleDegrees = math.max(
            worstAngleDegrees,
            _degrees(telemetry.rodAngleRadians).abs(),
          );
        },
      );
      expect(worstAngleDegrees, lessThan(10));
      expect(last.mode, PendulumMode.stabilize);
      expect(
        last.cartPositionMeters,
        closeTo(0.5 * railHalfTravelMeters, 0.05 * railHalfTravelMeters),
      );
    });

    test('settles within 2 % of a 0.5 target step in 3 s', () {
      final simulator = CartPoleSimulator(
        initialRodAngleRadians: _radians(1),
        initialMode: PendulumMode.stabilize,
      );
      _run(simulator, 2);
      simulator.handleCommand(
        const Command.setTarget(1, 0.5 * railHalfTravelMeters),
      );
      var lastOutsideSeconds = 0.0;
      var peakSpeedMetersPerSecond = 0.0;
      final startSeconds = simulator.elapsedSeconds;
      _run(
        simulator,
        8,
        onStep: (telemetry) {
          if ((telemetry.cartPositionMeters - 0.5 * railHalfTravelMeters)
                  .abs() >
              0.02 * railHalfTravelMeters) {
            lastOutsideSeconds = simulator.elapsedSeconds - startSeconds;
          }
          peakSpeedMetersPerSecond = math.max(
            peakSpeedMetersPerSecond,
            telemetry.cartVelocityMetersPerSecond.abs(),
          );
        },
      );
      // ignore: avoid_print
      print(
        'MEASURED 0.5 step: settled within 2 % after $lastOutsideSeconds s, '
        'peak cart speed ${peakSpeedMetersPerSecond.toStringAsFixed(2)} m/s',
      );
      expect(lastOutsideSeconds, lessThan(3));
      // A 0.5 step is a 0.21 m move: the ramped target keeps the cart well below the motor top speed.
      expect(peakSpeedMetersPerSecond, lessThanOrEqualTo(0.35));
    });
  });

  group('rig model', () {
    test('simulated time tracks the elapsed time despite irregular steps', () {
      final simulator = CartPoleSimulator();
      var wallSeconds = 0.0;
      for (var index = 0; index < 400; index++) {
        final delta = 0.011 + 0.017 * ((index * 7) % 5) / 4;
        wallSeconds += delta;
        simulator.step(delta);
      }
      expect(simulator.elapsedSeconds, closeTo(wallSeconds, 0.001));
      expect(
        simulator.telemetry.timeMilliseconds,
        closeTo(wallSeconds * 1000, 1.5),
      );
    });

    test('reported angle is quantised to 2400 counts per revolution', () {
      final simulator = CartPoleSimulator(
        initialRodAngleRadians: _radians(90.3),
      );
      _run(simulator, 0.5);
      const degreesPerCount = 360 / 2400;
      final counts =
          _degrees(simulator.telemetry.rodAngleRadians) / degreesPerCount;
      expect(counts, closeTo(counts.roundToDouble(), 1e-6));
    });

    test(
      'hitting the rail end stops the cart and reports the limit switch',
      () {
        final simulator = CartPoleSimulator(
          initialCartPositionMeters: 0.99 * railHalfTravelMeters,
          initialRodAngleRadians: _radians(30),
          initialMode: PendulumMode.stabilize,
        );
        Telemetry? atFirstFault;
        _run(
          simulator,
          4,
          onStep: (telemetry) {
            if (atFirstFault == null && telemetry.mode == PendulumMode.fault) {
              atFirstFault = telemetry;
            }
          },
        );
        expect(atFirstFault, isNotNull);
        expect(atFirstFault!.fault, 'limit_switch_right');
        expect(
          atFirstFault!.cartPositionMeters,
          closeTo(limitSwitchPositionMeters, 0.0015 * railHalfTravelMeters),
        );
        // The reported speed is the firmware's low-pass estimate: it still shows the speed from
        // before the stop in the first tick and has died out 0.3 s later.
        _run(simulator, 0.3);
        expect(
          simulator.telemetry.cartVelocityMetersPerSecond,
          closeTo(0, 0.05 * railHalfTravelMeters),
        );
        expect(simulator.mode, PendulumMode.fault);
        // The old idle rod drop (-60 deg at the end, no drive) cannot reach the rail end any more:
        // the 25 g rod faces a 2.8 kg cart (reflected rotor inertia), gearbox friction and idle drag.
      },
    );

    test('rod, cart and motor parameters match the new hardware', () {
      expect(rodLengthMeters, 0.33);
      expect(rodDiameterMeters, 0.006);
      expect(rodMassKilograms, closeTo(0.025, 0.001));
      expect(pendulumMassKilograms, rodMassKilograms);
      expect(pendulumCentreOfMassMeters, rodLengthMeters / 2);
      expect(
        pendulumInertiaKilogramMetersSquared,
        closeTo(rodMassKilograms * 0.33 * 0.33 / 3, 1e-12),
      );
      expect(cartMassKilograms, inInclusiveRange(0.25, 0.35));
      expect(pulleyRadiusMeters, closeTo(0.00637, 1e-5));
      expect(maximumCartSpeedMetersPerSecond, closeTo(0.67, 0.01));
      expect(motorEncoderCountsPerRevolution, 440);
      expect(motorReflectedMassKilograms, closeTo(2.47, 0.05));
      // Ideal motor: Kt = Ke, so the stall torque is Kt times the stall current.
      expect(
        motorTorqueConstantNewtonMetersPerAmpere,
        motorBackEmfConstantVoltSecondsPerRadian,
      );
      expect(motorTorqueConstantNewtonMetersPerAmpere, closeTo(0.1146, 1e-4));
      expect(motorStallTorqueNewtonMeters, closeTo(0.344, 0.001));
      // Stall force at the belt: stall torque / pulley radius.
      expect(
        forcePerVoltNewtons * motorSupplyVolts,
        closeTo(motorStallTorqueNewtonMeters / pulleyRadiusMeters, 1e-9),
      );
    });

    test('reported cart position is quantised to the motor encoder counts', () {
      final simulator = CartPoleSimulator(
        initialCartPositionMeters: 0.2 * railHalfTravelMeters,
      );
      simulator.handleCommand(
        const Command.setTarget(1, 0.5 * railHalfTravelMeters),
      );
      var sawIntermediate = false;
      _run(
        simulator,
        3,
        onStep: (telemetry) {
          final counts =
              telemetry.cartPositionMeters / cartMetersPerEncoderCount;
          expect(counts, closeTo(counts.roundToDouble(), 1e-6));
          if (telemetry.cartPositionMeters > 0.25 * railHalfTravelMeters &&
              telemetry.cartPositionMeters < 0.45 * railHalfTravelMeters) {
            sawIntermediate = true;
          }
        },
      );
      expect(sawIntermediate, isTrue);
    });
  });

  group('swing-up from upright and hold_upright from anywhere', () {
    test('swing_up from stabilize swings visibly, then is caught without a loop', () {
      final outcome = _swingUpFromUpright(0);
      // ignore: avoid_print
      print(
        'MEASURED swing-up from upright: caught after ${outcome.caughtAtSeconds} s, '
        '${outcome.bottomCrossings} bottom crossings, swing up to '
        '${outcome.maxSwingFromHangingDegrees.toStringAsFixed(1)} deg from hanging, '
        'angle span ${outcome.angleSpanDegrees.toStringAsFixed(1)} deg, '
        'max cart speed ${outcome.maxCartSpeedMetersPerSecond.toStringAsFixed(2)} m/s',
      );
      expect(outcome.caughtAtSeconds.isNaN, isFalse);
      expect(outcome.caughtAtSeconds, inInclusiveRange(5, 10));
      expect(outcome.sawFault, isFalse);
      // Never over the top before the catch: the unwrapped angle covers less than a turn.
      expect(outcome.angleSpanDegrees, lessThan(360));
      expect(
        outcome.bottomCrossings,
        greaterThanOrEqualTo(swingLowEnergyBottomCrossings),
      );
      expect(outcome.maxSwingFromHangingDegrees, inInclusiveRange(80, 130));
      expect(
        outcome.maxCartSpeedMetersPerSecond,
        lessThanOrEqualTo(swingMaxSpeedMetersPerSecond),
      );
    });

    for (final cartPosition in [-0.4, 0.4]) {
      test(
        'swing_up from upright with the cart at $cartPosition has no fault',
        () {
          final outcome = _swingUpFromUpright(
            cartPosition * railHalfTravelMeters,
          );
          expect(outcome.sawFault, isFalse);
          expect(outcome.caughtAtSeconds.isNaN, isFalse);
          expect(outcome.angleSpanDegrees, lessThan(360));
        },
      );
    }

    test(
      'hold_upright from hanging at +0.5 centres first, then stabilizes',
      () {
        final simulator = CartPoleSimulator(
          initialCartPositionMeters: 0.5 * railHalfTravelMeters,
        );
        expect(
          simulator.handleCommand(const Command.holdUpright(1)).accepted,
          isTrue,
        );
        var centredBeforeRise = false;
        var risen = false;
        var stabilizedAtSeconds = double.nan;
        var sawFault = false;
        _run(
          simulator,
          25,
          onStep: (telemetry) {
            if (telemetry.fault != null) sawFault = true;
            if (!risen && _degrees(telemetry.rodAngleRadians).abs() < 90) {
              risen = true;
            }
            final cartMeters = telemetry.cartPositionMeters;
            if (!risen && cartMeters.abs() < 0.02) centredBeforeRise = true;
            if (stabilizedAtSeconds.isNaN &&
                telemetry.mode == PendulumMode.stabilize) {
              stabilizedAtSeconds = simulator.elapsedSeconds;
            }
          },
        );
        // ignore: avoid_print
        print(
          'MEASURED hold_upright from +0.5 hanging: stabilize at '
          '$stabilizedAtSeconds s',
        );
        expect(centredBeforeRise, isTrue);
        expect(sawFault, isFalse);
        expect(simulator.mode, PendulumMode.stabilize);
        expect(
          _degrees(simulator.telemetry.rodAngleRadians).abs(),
          lessThan(10),
        );
      },
    );

    test(
      'hold_upright while stabilizing at target 0.5 returns the cart to 0',
      () {
        final simulator = CartPoleSimulator(
          initialRodAngleRadians: _radians(2),
          initialMode: PendulumMode.stabilize,
        );
        simulator.handleCommand(
          const Command.setTarget(1, 0.5 * railHalfTravelMeters),
        );
        _run(simulator, 5);
        expect(
          simulator.telemetry.cartPositionMeters,
          closeTo(0.5 * railHalfTravelMeters, 0.05 * railHalfTravelMeters),
        );
        expect(
          simulator.handleCommand(const Command.holdUpright(2)).accepted,
          isTrue,
        );
        expect(simulator.telemetry.targetCartPositionMeters, 0);
        _run(simulator, 6);
        expect(simulator.mode, PendulumMode.stabilize);
        expect(
          simulator.telemetry.cartPositionMeters.abs(),
          lessThan(0.05 * railHalfTravelMeters),
        );
      },
    );

    test('idle after Hold upright stays idle for 10 s and never restarts', () {
      for (final startUpright in [true, false]) {
        final simulator = CartPoleSimulator(
          initialCartPositionMeters:
              (startUpright ? 0 : 0.3) * railHalfTravelMeters,
          initialRodAngleRadians: _radians(startUpright ? 2 : 178),
          initialMode: startUpright
              ? PendulumMode.stabilize
              : PendulumMode.idle,
        );
        simulator.handleCommand(const Command.holdUpright(1));
        _run(simulator, 1.5);
        simulator.handleCommand(const Command.idle(2));
        var leftIdle = false;
        _run(
          simulator,
          10,
          onStep: (telemetry) {
            if (telemetry.mode != PendulumMode.idle) leftIdle = true;
          },
        );
        expect(leftIdle, isFalse);
        expect(simulator.mode, PendulumMode.idle);
      }
    });

    test('idle during the centring phase stays idle', () {
      final simulator = CartPoleSimulator(
        initialCartPositionMeters: 0.5 * railHalfTravelMeters,
      );
      simulator.handleCommand(const Command.holdUpright(1));
      _run(simulator, 1);
      simulator.handleCommand(const Command.idle(2));
      _run(simulator, 10);
      expect(simulator.mode, PendulumMode.idle);
    });
  });

  group('idle jog', () {
    test('set_target 0.5 in idle moves the cart with the rod hanging free', () {
      final simulator = CartPoleSimulator();
      final ack = simulator.handleCommand(
        const Command.setTarget(1, 0.5 * railHalfTravelMeters),
      );
      expect(ack.accepted, isTrue);
      expect(
        simulator.telemetry.targetCartPositionMeters,
        0.5 * railHalfTravelMeters,
      );
      var maxSwingDegrees = 0.0;
      var modeChanged = false;
      var reachedAtSeconds = double.nan;
      _run(
        simulator,
        5,
        onStep: (telemetry) {
          maxSwingDegrees = math.max(
            maxSwingDegrees,
            180 - _degrees(telemetry.rodAngleRadians).abs(),
          );
          if (telemetry.mode != PendulumMode.idle) modeChanged = true;
          if (reachedAtSeconds.isNaN &&
              (telemetry.cartPositionMeters - 0.5 * railHalfTravelMeters)
                      .abs() <
                  0.03 * railHalfTravelMeters) {
            reachedAtSeconds = simulator.elapsedSeconds;
          }
        },
      );
      // ignore: avoid_print
      print(
        'MEASURED jog to 0.5: reached at $reachedAtSeconds s, '
        'rod swing $maxSwingDegrees deg',
      );
      expect(
        simulator.telemetry.cartPositionMeters,
        closeTo(0.5 * railHalfTravelMeters, 0.03 * railHalfTravelMeters),
      );
      expect(modeChanged, isFalse);
      expect(maxSwingDegrees, lessThan(12));
    });

    test('set_target is clamped to the target limit in idle', () {
      final simulator = CartPoleSimulator();
      simulator.handleCommand(
        const Command.setTarget(1, 5 * railHalfTravelMeters),
      );
      expect(simulator.telemetry.targetCartPositionMeters, targetLimitMeters);
    });

    test('an idle cart without a received target keeps motor off', () {
      final simulator = CartPoleSimulator(
        initialCartPositionMeters: 0.4 * railHalfTravelMeters,
      );
      _run(simulator, 3);
      expect(
        simulator.telemetry.cartPositionMeters,
        closeTo(0.4 * railHalfTravelMeters, 1e-3 * railHalfTravelMeters),
      );
    });

    test('idle command stops the jog', () {
      final simulator = CartPoleSimulator();
      simulator.handleCommand(
        const Command.setTarget(1, 0.8 * railHalfTravelMeters),
      );
      _run(simulator, 1);
      simulator.handleCommand(const Command.idle(2));
      _run(simulator, 3);
      final settled = simulator.telemetry.cartPositionMeters;
      _run(simulator, 3);
      expect(
        simulator.telemetry.cartPositionMeters,
        closeTo(settled, 1e-3 * railHalfTravelMeters),
      );
      expect(settled, lessThan(0.75 * railHalfTravelMeters));
    });
  });

  group('idle direct drive', () {
    // Sends a `drive` line every 40 ms (above the 300 ms dead-man rate) for [seconds].
    int driveFor(
      CartPoleSimulator simulator,
      double velocity,
      double seconds, {
      int firstId = 1,
      void Function(Telemetry telemetry)? onStep,
    }) {
      var id = firstId;
      final tickCount = (seconds / _stepSeconds).round();
      for (var tick = 0; tick < tickCount; tick++) {
        if (tick % 2 == 0) {
          simulator.handleCommand(Command.drive(id++, velocity));
        }
        simulator.step(_stepSeconds);
        onStep?.call(simulator.telemetry);
      }
      return id;
    }

    double swingDegrees(Telemetry telemetry) =>
        180 - _degrees(telemetry.rodAngleRadians).abs();

    test('reaches the speed under the acceleration limit', () {
      final simulator = CartPoleSimulator();
      final speedAfter = <double, double>{};
      var seconds = 0.0;
      var maxSwingDegrees = 0.0;
      // 1.2 s at up to 0.3 m/s from the middle ends before the end-fade zone starts.
      driveFor(
        simulator,
        0.3,
        1.2,
        onStep: (telemetry) {
          seconds += _stepSeconds;
          maxSwingDegrees = math.max(maxSwingDegrees, swingDegrees(telemetry));
          for (final mark in [0.25, 0.5, 1.0]) {
            if ((seconds - mark).abs() < _stepSeconds / 2) {
              speedAfter[mark] = telemetry.cartVelocityMetersPerSecond;
            }
          }
        },
      );
      // ignore: avoid_print
      print(
        'MEASURED drive 0.3: speed at 0.25 s ${speedAfter[0.25]}, 0.5 s '
        '${speedAfter[0.5]}, 1.0 s ${speedAfter[1.0]}; rod swing $maxSwingDegrees deg',
      );
      // 0.6 m/s^2 gives 0.15 m/s after 0.25 s and 0.3 m/s after 0.5 s at the earliest.
      expect(speedAfter[0.25]!, inInclusiveRange(0.03, 0.2));
      expect(speedAfter[0.5]!, lessThan(0.33));
      expect(speedAfter[1.0]!, closeTo(0.3, 0.03));
      expect(simulator.mode, PendulumMode.idle);
      expect(maxSwingDegrees, lessThan(15));
    });

    test('a velocity above 0.3 m/s is clamped to 0.3', () {
      final simulator = CartPoleSimulator();
      var maxSpeed = 0.0;
      driveFor(
        simulator,
        1.0,
        1.0,
        onStep: (telemetry) => maxSpeed = math.max(
          maxSpeed,
          telemetry.cartVelocityMetersPerSecond,
        ),
      );
      expect(maxSpeed, lessThan(0.33));
      expect(
        simulator.telemetry.cartVelocityMetersPerSecond,
        closeTo(0.3, 0.03),
      );
    });

    test('drives to the left with a negative velocity', () {
      final simulator = CartPoleSimulator();
      driveFor(simulator, -0.2, 1.5);
      expect(
        simulator.telemetry.cartVelocityMetersPerSecond,
        closeTo(-0.2, 0.03),
      );
      expect(simulator.telemetry.cartPositionMeters, lessThan(-0.2));
    });

    test('drive 0 stops the cart and the motor holds it there', () {
      final simulator = CartPoleSimulator();
      var id = driveFor(simulator, 0.3, 1.0);
      var maxSwingDegrees = 0.0;
      id = driveFor(
        simulator,
        0,
        2,
        firstId: id,
        onStep: (telemetry) => maxSwingDegrees = math.max(
          maxSwingDegrees,
          swingDegrees(telemetry),
        ),
      );
      expect(
        simulator.telemetry.cartVelocityMetersPerSecond.abs(),
        lessThan(0.02),
      );
      final stopped = simulator.telemetry.cartPositionMeters;
      // Even without any more lines the cart stays where it stopped (held, not coasting).
      _run(simulator, 2);
      expect(simulator.telemetry.cartPositionMeters, closeTo(stopped, 0.003));
      expect(simulator.mode, PendulumMode.idle);
      expect(maxSwingDegrees, lessThan(15));
    });

    test('without a new drive line for 300 ms it ramps to 0 and holds', () {
      final simulator = CartPoleSimulator();
      driveFor(simulator, 0.2, 1.5);
      expect(
        simulator.telemetry.cartVelocityMetersPerSecond,
        closeTo(0.2, 0.03),
      );
      // 150 ms after the last line the dead-man time has not run out: still moving.
      _run(simulator, 0.12);
      expect(
        simulator.telemetry.cartVelocityMetersPerSecond,
        greaterThan(0.12),
      );
      var maxSwingDegrees = 0.0;
      _run(
        simulator,
        1.5,
        onStep: (telemetry) => maxSwingDegrees = math.max(
          maxSwingDegrees,
          swingDegrees(telemetry),
        ),
      );
      expect(
        simulator.telemetry.cartVelocityMetersPerSecond.abs(),
        lessThan(0.02),
      );
      final stopped = simulator.telemetry.cartPositionMeters;
      _run(simulator, 2);
      expect(simulator.telemetry.cartPositionMeters, closeTo(stopped, 0.003));
      expect(maxSwingDegrees, lessThan(15));
    });

    test('the end fade keeps the cart off the limit switch at 0.3 m/s', () {
      for (final direction in [1.0, -1.0]) {
        final simulator = CartPoleSimulator(
          initialCartPositionMeters: direction * 0.2,
        );
        var farthestMeters = 0.0;
        var sawFault = false;
        driveFor(
          simulator,
          direction * 0.3,
          6,
          onStep: (telemetry) {
            farthestMeters = math.max(
              farthestMeters,
              telemetry.cartPositionMeters.abs(),
            );
            if (telemetry.mode != PendulumMode.idle) sawFault = true;
          },
        );
        // ignore: avoid_print
        print('MEASURED end fade at 0.3 m/s: farthest $farthestMeters m');
        expect(sawFault, isFalse);
        expect(simulator.fault, isNull);
        expect(farthestMeters, lessThan(limitSwitchPositionMeters - 0.01));
        // It does get close to the soft limit, it is not stopped early.
        expect(farthestMeters, greaterThan(targetLimitMeters - 0.03));
        expect(
          simulator.telemetry.cartVelocityMetersPerSecond.abs(),
          lessThan(0.02),
        );
      }
    });

    test('at 0.1, 0.2 and 0.3 m/s the cart stops within the soft limit', () {
      for (final speed in [0.1, 0.2, 0.3]) {
        for (final direction in [1.0, -1.0]) {
          final simulator = CartPoleSimulator(
            initialCartPositionMeters: direction * 0.1,
          );
          var farthestMeters = 0.0;
          var sawFault = false;
          driveFor(
            simulator,
            direction * speed,
            8,
            onStep: (telemetry) {
              farthestMeters = math.max(
                farthestMeters,
                telemetry.cartPositionMeters.abs(),
              );
              if (telemetry.mode != PendulumMode.idle) sawFault = true;
            },
          );
          // ignore: avoid_print
          print('MEASURED end stop at $speed m/s: farthest $farthestMeters m');
          final reason = 'speed $speed direction $direction';
          expect(sawFault, isFalse, reason: reason);
          expect(simulator.fault, isNull, reason: reason);
          expect(
            farthestMeters,
            lessThanOrEqualTo(targetLimitMeters + 1e-9),
            reason: reason,
          );
          expect(
            simulator.telemetry.cartVelocityMetersPerSecond.abs(),
            lessThan(0.02),
            reason: reason,
          );
        }
      }
    });

    test('drive is rejected in stabilize, swing_up, fault and e-stop', () {
      final stabilize = CartPoleSimulator(
        initialRodAngleRadians: 0.01,
        initialMode: PendulumMode.stabilize,
      );
      final ack = stabilize.handleCommand(const Command.drive(1, 0.2));
      expect(ack.accepted, isFalse);
      expect(ack.reason, 'not_idle');
      _run(stabilize, 1);
      expect(stabilize.mode, PendulumMode.stabilize);
      expect(
        stabilize.telemetry.cartVelocityMetersPerSecond.abs(),
        lessThan(0.05),
      );

      final swingUp = CartPoleSimulator();
      swingUp.handleCommand(const Command.swingUp(1));
      expect(
        swingUp.handleCommand(const Command.drive(2, 0.2)).accepted,
        isFalse,
      );

      final fault = CartPoleSimulator(initialMode: PendulumMode.fault);
      expect(
        fault.handleCommand(const Command.drive(1, 0.2)).accepted,
        isFalse,
      );

      final emergencyStop = CartPoleSimulator();
      emergencyStop.handleCommand(const Command.emergencyStop(1));
      expect(
        emergencyStop.handleCommand(const Command.drive(2, 0.2)).accepted,
        isFalse,
      );
      _run(emergencyStop, 1);
      expect(emergencyStop.mode, PendulumMode.emergencyStop);
    });

    test('drive is accepted in idle and idle releases the motor', () {
      final simulator = CartPoleSimulator();
      expect(
        simulator.handleCommand(const Command.drive(1, 0.2)).accepted,
        isTrue,
      );
      driveFor(simulator, 0.2, 1, firstId: 2);
      simulator.handleCommand(const Command.idle(99));
      _run(simulator, 3);
      final settled = simulator.telemetry.cartPositionMeters;
      _run(simulator, 2);
      expect(simulator.telemetry.cartPositionMeters, closeTo(settled, 0.002));
      // The driver is off: no more lines and no holding torque; a late drive line works again.
      expect(
        simulator.handleCommand(const Command.drive(100, 0.1)).accepted,
        isTrue,
      );
    });

    test('hold_upright from a driven idle cart ends the drive', () {
      final simulator = CartPoleSimulator(initialRodAngleRadians: _radians(5));
      simulator.handleCommand(const Command.drive(1, 0.2));
      _run(simulator, 0.2);
      simulator.handleCommand(const Command.holdUpright(2));
      expect(simulator.mode, PendulumMode.stabilize);
      expect(
        simulator.handleCommand(const Command.drive(3, 0.2)).accepted,
        isFalse,
      );
    });
  });

  group('modes and acks', () {
    test(
      'hold_upright from hanging starts swing-up, near upright stabilizes',
      () {
        final hanging = CartPoleSimulator();
        final ack = hanging.handleCommand(const Command.holdUpright(1));
        expect(ack.accepted, isTrue);
        expect(ack.id, 1);
        expect(hanging.mode, PendulumMode.swingUp);

        final upright = CartPoleSimulator(initialRodAngleRadians: _radians(3));
        expect(
          upright.handleCommand(const Command.holdUpright(2)).accepted,
          isTrue,
        );
        expect(upright.mode, PendulumMode.stabilize);
      },
    );

    test('hold_upright and swing_up are rejected in emergency stop', () {
      final simulator = CartPoleSimulator(initialRodAngleRadians: _radians(3));
      simulator.handleCommand(const Command.emergencyStop(1));
      for (final command in const [
        Command.holdUpright(2),
        Command.swingUp(3),
      ]) {
        final ack = simulator.handleCommand(command);
        expect(ack.accepted, isFalse);
        expect(ack.reason, 'not_idle');
      }
    });

    test('set_target is rejected in swing_up and emergency_stop', () {
      final swinging = CartPoleSimulator();
      swinging.handleCommand(const Command.swingUp(1));
      final ack = swinging.handleCommand(
        const Command.setTarget(5, 0.2 * railHalfTravelMeters),
      );
      expect(ack.accepted, isFalse);
      expect(ack.reason, 'not_stabilizing');

      final stopped = CartPoleSimulator();
      stopped.handleCommand(const Command.emergencyStop(1));
      expect(
        stopped
            .handleCommand(
              const Command.setTarget(2, 0.2 * railHalfTravelMeters),
            )
            .accepted,
        isFalse,
      );
    });

    test('emergency_stop holds until idle is sent', () {
      final simulator = CartPoleSimulator(
        initialRodAngleRadians: _radians(2),
        initialMode: PendulumMode.stabilize,
      );
      simulator.handleCommand(const Command.emergencyStop(1));
      expect(simulator.mode, PendulumMode.emergencyStop);
      expect(
        simulator.handleCommand(const Command.swingUp(2)).accepted,
        isFalse,
      );
      _run(simulator, 1);
      expect(simulator.mode, PendulumMode.emergencyStop);
      expect(simulator.handleCommand(const Command.idle(3)).accepted, isTrue);
      expect(simulator.mode, PendulumMode.idle);
    });

    test('telemetry is SI, finite, wrapped, and fills the optional fields', () {
      final simulator = CartPoleSimulator(
        initialRodAngleRadians: _radians(5),
        initialMode: PendulumMode.stabilize,
      );
      final telemetry = _run(simulator, 1);
      for (final value in [
        telemetry.cartPositionMeters,
        telemetry.cartVelocityMetersPerSecond,
        telemetry.rodAngleRadians,
        telemetry.rodAngularVelocityRadiansPerSecond,
        telemetry.targetCartPositionMeters!,
      ]) {
        expect(value.isFinite, isTrue);
      }
      expect(telemetry.rodAngleRadians, inInclusiveRange(-math.pi, math.pi));
      expect(telemetry.timeMilliseconds, closeTo(1000, 20));
      expect(telemetry.mode, PendulumMode.stabilize);
      expect(telemetry.controller, ControllerKind.lqr);
      expect(telemetry.fault, isNull);
      // Hanging rod at start: the angle is reported near +-pi, not as degrees.
      expect(
        CartPoleSimulator().telemetry.rodAngleRadians.abs(),
        closeTo(_radians(178), 0.01),
      );
    });

    test('ignores non-finite and negative time steps', () {
      final simulator = CartPoleSimulator(
        initialRodAngleRadians: _radians(5),
        initialMode: PendulumMode.stabilize,
      );
      simulator.step(double.nan);
      simulator.step(double.infinity);
      simulator.step(-1);
      expect(simulator.elapsedSeconds, 0);
      _run(simulator, 1);
      expect(simulator.elapsedSeconds, closeTo(1, 0.0015));
      expect(_degrees(simulator.telemetry.rodAngleRadians).isFinite, isTrue);
    });
  });

  group('reported target and rail limits', () {
    test(
      'target_x is 0 during centring and swing_up, not the old jog target',
      () {
        final simulator = CartPoleSimulator();
        simulator.handleCommand(
          const Command.setTarget(1, 0.6 * railHalfTravelMeters),
        );
        _run(simulator, 4);
        expect(
          simulator.telemetry.targetCartPositionMeters,
          0.6 * railHalfTravelMeters,
        );

        simulator.handleCommand(const Command.holdUpright(2));
        expect(simulator.mode, PendulumMode.swingUp);
        expect(simulator.telemetry.targetCartPositionMeters, 0);
        _run(simulator, 2);
        expect(simulator.telemetry.targetCartPositionMeters, 0);
      },
    );

    test('target_x follows the cart in idle without a jog', () {
      final simulator = CartPoleSimulator(
        initialCartPositionMeters: 0.3 * railHalfTravelMeters,
      );
      expect(
        simulator.telemetry.targetCartPositionMeters,
        closeTo(0.3 * railHalfTravelMeters, 1e-9),
      );
      simulator.handleCommand(
        const Command.setTarget(1, 0.6 * railHalfTravelMeters),
      );
      simulator.handleCommand(const Command.idle(2));
      _run(simulator, 1);
      expect(
        simulator.telemetry.targetCartPositionMeters,
        closeTo(simulator.telemetry.cartPositionMeters, 1e-9),
      );
    });

    test('the target limit keeps an idle jog off the limit switch', () {
      final simulator = CartPoleSimulator(
        initialCartPositionMeters: 0.85 * railHalfTravelMeters,
      );
      simulator.handleCommand(
        const Command.setTarget(1, 5 * railHalfTravelMeters),
      );
      var sawFault = false;
      _run(
        simulator,
        10,
        onStep: (telemetry) {
          if (telemetry.fault != null) sawFault = true;
        },
      );
      expect(sawFault, isFalse);
      expect(simulator.mode, PendulumMode.idle);
      expect(
        simulator.telemetry.cartPositionMeters,
        closeTo(targetLimitMeters, 0.03 * railHalfTravelMeters),
      );
      expect(targetLimitMeters, lessThan(limitSwitchPositionMeters));
    });

    for (final cartPosition in [-0.9, 0.9]) {
      test(
        'centring from the cart at ${(cartPosition * railHalfTravelMeters).toStringAsFixed(3)} m raises no limit fault',
        () {
          final simulator = CartPoleSimulator(
            initialCartPositionMeters: cartPosition * railHalfTravelMeters,
          );
          simulator.handleCommand(const Command.holdUpright(1));
          var sawFault = false;
          _run(
            simulator,
            12,
            onStep: (telemetry) {
              if (telemetry.fault != null) sawFault = true;
            },
          );
          expect(sawFault, isFalse);
          expect(simulator.telemetry.cartPositionMeters.abs(), lessThan(0.05));
        },
      );
    }
  });
}
