import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/simulation/simulation_constants.dart';
import 'package:pendulum_mobile_app/simulation/cart_pole_simulator.dart';
import 'package:pendulum_mobile_app/communication/protocol.dart';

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
    if (telemetry.mode == PendulumMode.fault) return 'fault before catch';
    caught = telemetry.mode == PendulumMode.stabilize;
  }
  if (!caught) return 'never caught';
  final holdStepCount = (holdSeconds / _stepSeconds).round();
  for (var index = 0; index < holdStepCount; index++) {
    simulator.step(_stepSeconds);
    if (simulator.mode != PendulumMode.stabilize) {
      return 'lost the rod: ${simulator.mode}';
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
      expect(last.mode, isNot(PendulumMode.fault));
    });

    test('moves the cart to target 0.5 within 0.05 in 6 s while upright', () {
      final simulator = CartPoleSimulator(
        initialRodAngleRadians: _radians(5),
        initialMode: PendulumMode.stabilize,
      );
      simulator.handleCommand(
        const Command.setTarget(0.5 * railHalfTravelMeters),
      );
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
        const Command.setTarget(3 * railHalfTravelMeters),
      );
      expect(simulator.telemetry.targetCartPositionMeters, targetLimitMeters);
      simulator.handleCommand(
        const Command.setTarget(-3 * railHalfTravelMeters),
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

  group('swing-up', () {
    test('swing-up from hanging: a few growing swings, within the motor top speed and the rail', () {
      final simulator = CartPoleSimulator();
      simulator.handleCommand(const Command.start());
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
            telemetry.mode,
            isNot(PendulumMode.fault),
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

    test('catches within 20 s (centring included) without a limit hit from every start', () {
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
        simulator.handleCommand(const Command.start());
        var caughtAt = -1.0;
        var peakSpeedMetersPerSecond = 0.0;
        _run(
          simulator,
          20,
          onStep: (telemetry) {
            expect(
              telemetry.mode,
              isNot(PendulumMode.fault),
              reason: 'start $start',
            );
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
        expect(simulator.telemetry.mode, isNot(PendulumMode.fault));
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
          const Command.start(),
          limitSeconds: 20,
          holdSeconds: 8,
        );
        if (failure != null) failures.add('cart $cart angle $angle: $failure');
      }
      expect(failures, isEmpty);
    });

    test('Start from hanging at the rail ends and centre holds 8 s', () {
      final failures = <String>[];
      for (final cart in [-0.9, -0.5, 0.0, 0.5, 0.9]) {
        final failure = _catchAndHold(
          CartPoleSimulator(
            initialCartPositionMeters: cart * railHalfTravelMeters,
            initialRodAngleRadians: _radians(178),
          ),
          const Command.start(),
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
      simulator.handleCommand(const Command.start());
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
      simulator.handleCommand(const Command.start());
      _run(simulator, 8);
      expect(simulator.mode, PendulumMode.stabilize);
      simulator.handleCommand(
        const Command.setTarget(0.5 * railHalfTravelMeters),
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
        const Command.setTarget(0.5 * railHalfTravelMeters),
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
        initialRodAngleRadians: _radians(2),
        initialMode: PendulumMode.stabilize,
      );
      simulator.handleCommand(
        const Command.setTarget(0.5 * railHalfTravelMeters),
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

  group('start and reset', () {
    test('Start from hanging at +0.5 centres first, then stabilizes', () {
      final simulator = CartPoleSimulator(
        initialCartPositionMeters: 0.5 * railHalfTravelMeters,
      );
      simulator.handleCommand(const Command.start());
      var centredBeforeRise = false;
      var risen = false;
      var sawFault = false;
      _run(
        simulator,
        25,
        onStep: (telemetry) {
          if (telemetry.mode == PendulumMode.fault) sawFault = true;
          if (!risen && _degrees(telemetry.rodAngleRadians).abs() < 90) {
            risen = true;
          }
          final cartMeters = telemetry.cartPositionMeters;
          if (!risen && cartMeters.abs() < 0.02) centredBeforeRise = true;
        },
      );
      expect(centredBeforeRise, isTrue);
      expect(sawFault, isFalse);
      expect(simulator.mode, PendulumMode.stabilize);
      expect(_degrees(simulator.telemetry.rodAngleRadians).abs(), lessThan(10));
    });

    for (final (name, mode, angle) in [
      ('balancing', PendulumMode.stabilize, 2.0),
      ('a fault', PendulumMode.fault, 120.0),
    ]) {
      test('Reset from $name drives the cart back to the centre in idle', () {
        final simulator = CartPoleSimulator(
          initialCartPositionMeters: 0.6 * railHalfTravelMeters,
          initialRodAngleRadians: _radians(angle),
          initialMode: mode,
        );
        simulator.handleCommand(const Command.reset());
        expect(simulator.mode, PendulumMode.idle);
        var sawOtherMode = false;
        _run(
          simulator,
          8,
          onStep: (telemetry) {
            if (telemetry.mode != PendulumMode.idle) sawOtherMode = true;
          },
        );
        expect(sawOtherMode, isFalse);
        expect(simulator.telemetry.cartPositionMeters.abs(), lessThan(0.01));
        // Home reached: the driver is off and the cart stays put.
        final home = simulator.telemetry.cartPositionMeters;
        _run(simulator, 2);
        expect(simulator.telemetry.cartPositionMeters, closeTo(home, 0.005));
      });
    }

    test('Start while balancing is ignored and keeps the target', () {
      final simulator = CartPoleSimulator(
        initialRodAngleRadians: _radians(2),
        initialMode: PendulumMode.stabilize,
      );
      simulator.handleCommand(
        const Command.setTarget(0.5 * railHalfTravelMeters),
      );
      simulator.handleCommand(const Command.start());
      expect(simulator.mode, PendulumMode.stabilize);
      expect(
        simulator.telemetry.targetCartPositionMeters,
        0.5 * railHalfTravelMeters,
      );
    });

    test('Reset during balancing or swing-up stays idle for 10 s', () {
      for (final startUpright in [true, false]) {
        final simulator = CartPoleSimulator(
          initialCartPositionMeters:
              (startUpright ? 0 : 0.3) * railHalfTravelMeters,
          initialRodAngleRadians: _radians(startUpright ? 2 : 178),
          initialMode: startUpright
              ? PendulumMode.stabilize
              : PendulumMode.idle,
        );
        if (!startUpright) simulator.handleCommand(const Command.start());
        _run(simulator, 1.5);
        simulator.handleCommand(const Command.reset());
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

    test('Reset clears a fault; Start is ignored until then', () {
      final simulator = CartPoleSimulator(initialMode: PendulumMode.fault);
      simulator.handleCommand(const Command.start());
      expect(simulator.mode, PendulumMode.fault);
      simulator.handleCommand(const Command.reset());
      expect(simulator.mode, PendulumMode.idle);
      simulator.handleCommand(const Command.start());
      expect(simulator.mode, PendulumMode.swingUp);
    });
  });

  group('commands and telemetry', () {
    test('Start from hanging swings up, near upright balances at once', () {
      final hanging = CartPoleSimulator();
      hanging.handleCommand(const Command.start());
      expect(hanging.mode, PendulumMode.swingUp);

      final upright = CartPoleSimulator(initialRodAngleRadians: _radians(3));
      upright.handleCommand(const Command.start());
      expect(upright.mode, PendulumMode.stabilize);
    });

    test('T is ignored outside balancing', () {
      final idle = CartPoleSimulator();
      idle.handleCommand(const Command.setTarget(0.2));
      _run(idle, 2);
      expect(idle.mode, PendulumMode.idle);
      expect(idle.telemetry.cartPositionMeters.abs(), lessThan(0.01));

      final swinging = CartPoleSimulator();
      swinging.handleCommand(const Command.start());
      swinging.handleCommand(const Command.setTarget(0.2));
      expect(swinging.telemetry.targetCartPositionMeters, 0);
    });

    test('C picks the controller only in idle', () {
      final simulator = CartPoleSimulator();
      expect(simulator.telemetry.controller, ControllerKind.lqr);
      simulator.handleCommand(
        const Command.selectController(ControllerKind.rl),
      );
      expect(simulator.telemetry.controller, ControllerKind.rl);
      simulator.handleCommand(const Command.start());
      simulator.handleCommand(
        const Command.selectController(ControllerKind.lqr),
      );
      expect(simulator.telemetry.controller, ControllerKind.rl);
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
        telemetry.targetCartPositionMeters,
      ]) {
        expect(value.isFinite, isTrue);
      }
      expect(telemetry.rodAngleRadians, inInclusiveRange(-math.pi, math.pi));
      expect(telemetry.timeMilliseconds, closeTo(1000, 20));
      expect(telemetry.mode, PendulumMode.stabilize);
      expect(telemetry.controller, ControllerKind.lqr);
      expect(telemetry.mode, isNot(PendulumMode.fault));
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
    test('target is 0 during centring and swing-up', () {
      final simulator = CartPoleSimulator();
      simulator.handleCommand(const Command.start());
      expect(simulator.mode, PendulumMode.swingUp);
      expect(simulator.telemetry.targetCartPositionMeters, 0);
      _run(simulator, 2);
      expect(simulator.telemetry.targetCartPositionMeters, 0);
    });

    test('target follows the cart in idle', () {
      final simulator = CartPoleSimulator(
        initialCartPositionMeters: 0.3 * railHalfTravelMeters,
      );
      expect(
        simulator.telemetry.targetCartPositionMeters,
        closeTo(0.3 * railHalfTravelMeters, 1e-9),
      );
    });

    for (final cartPosition in [-0.9, 0.9]) {
      test(
        'centring from the cart at ${(cartPosition * railHalfTravelMeters).toStringAsFixed(3)} m raises no limit fault',
        () {
          final simulator = CartPoleSimulator(
            initialCartPositionMeters: cartPosition * railHalfTravelMeters,
          );
          simulator.handleCommand(const Command.start());
          var sawFault = false;
          _run(
            simulator,
            12,
            onStep: (telemetry) {
              if (telemetry.mode == PendulumMode.fault) sawFault = true;
            },
          );
          expect(sawFault, isFalse);
          expect(simulator.telemetry.cartPositionMeters.abs(), lessThan(0.05));
        },
      );
    }
  });
}
