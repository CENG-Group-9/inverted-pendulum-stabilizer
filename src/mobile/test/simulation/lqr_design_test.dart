import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/simulation/lqr_design.dart';
import 'package:pendulum_mobile_app/simulation/simulation_constants.dart';

/// Closed loop `A - B K` of the discretised model for a motor rotor inertia.
List<List<double>> _closedLoop(List<double> gains, double rotorInertia) {
  final (a, b) = discreteLinearModelFor(rotorInertia: rotorInertia);
  return [
    for (var row = 0; row < 4; row++)
      [
        for (var column = 0; column < 4; column++)
          a[row][column] - b[row][0] * gains[column],
      ],
  ];
}

void main() {
  group('linear model', () {
    test('is computed once and matches the default rotor inertia', () {
      final first = discreteLinearModel;
      expect(identical(discreteLinearModel, first), isTrue);
      final (a, b) = discreteLinearModelFor();
      expect(first.$1, a);
      expect(first.$2, b);
    });

    test('warm-up solves and caches the controller design', () {
      warmUpControllerDesign();
      final model = discreteLinearModel;
      final gains = lqrGains;
      final observer = observerGains;
      warmUpControllerDesign();
      expect(identical(discreteLinearModel, model), isTrue);
      expect(identical(lqrGains, gains), isTrue);
      expect(identical(observerGains, observer), isTrue);
    });
  });

  group('lqr gains', () {
    test('current constants give finite gains and a stable closed loop', () {
      final gains = lqrGains;
      expect(gains, hasLength(4));
      expect(gains.every((value) => value.isFinite), isTrue);
      expect(
        spectralRadius(
          _closedLoop(gains, motorRotorInertiaKilogramMetersSquared),
        ),
        lessThan(1),
      );
    });

    test('weight sweep stays stable', () {
      void check(
        String name,
        List<double> Function() solve,
        double rotorInertia,
      ) {
        final gains = solve();
        expect(gains.every((value) => value.isFinite), isTrue, reason: name);
        // A garbage solution like [-8e-35, ..., -1679, -260] fails this.
        expect(
          spectralRadius(_closedLoop(gains, rotorInertia)),
          lessThan(1),
          reason: name,
        );
        // The position gain must be a real feedback, not numerically zero.
        expect(gains[0].abs(), greaterThan(1e-3), reason: name);
      }

      for (final weight in [50.0, 300.0, 600.0, 20000.0]) {
        check(
          'position $weight',
          () => solveLqrGains(positionWeight: weight),
          motorRotorInertiaKilogramMetersSquared,
        );
      }
      for (final weight in [60.0, 1000.0]) {
        check(
          'angle $weight',
          () => solveLqrGains(angleWeight: weight),
          motorRotorInertiaKilogramMetersSquared,
        );
      }
      for (final weight in [0.003, 3.0]) {
        check(
          'voltage $weight',
          () => solveLqrGains(voltageWeight: weight),
          motorRotorInertiaKilogramMetersSquared,
        );
      }
      for (final inertia in [0.3e-6, 3e-6]) {
        check(
          'rotor inertia $inertia',
          () => solveLqrGains(rotorInertia: inertia),
          inertia,
        );
      }
    });

    test('nominal gains keep the loop stable over the rotor inertia range', () {
      for (final inertia in [0.3e-6, 0.6e-6, 2e-6, 3e-6]) {
        expect(
          spectralRadius(_closedLoop(lqrGains, inertia)),
          lessThan(1),
          reason: 'rotor inertia $inertia',
        );
      }
    });

    test('is deterministic when called twice', () {
      expect(solveLqrGains(), solveLqrGains());
    });
  });

  group('observer gains', () {
    test('are finite and the error dynamics are stable', () {
      final gains = observerGains;
      expect(gains, hasLength(5));
      expect(gains.every((row) => row.length == 2), isTrue);
      expect(
        gains.every((row) => row.every((value) => value.isFinite)),
        isTrue,
      );
      final (a4, b4) = discreteLinearModel;
      final transition = [
        for (var row = 0; row < 5; row++)
          [
            for (var column = 0; column < 5; column++)
              row < 4 && column < 4
                  ? a4[row][column]
                  : row < 4
                  ? b4[row][0]
                  : (column == 4 ? 1.0 : 0.0),
          ],
      ];
      // (I - K C) F with measurements of positions 0 and 2.
      final correction = [
        for (var row = 0; row < 5; row++)
          [
            for (var column = 0; column < 5; column++)
              (row == column ? 1.0 : 0.0) -
                  (column == 0 ? gains[row][0] : 0) -
                  (column == 2 ? gains[row][1] : 0),
          ],
      ];
      final product = [
        for (var row = 0; row < 5; row++)
          [
            for (var column = 0; column < 5; column++)
              [
                for (var k = 0; k < 5; k++)
                  correction[row][k] * transition[k][column],
              ].reduce((x, y) => x + y),
          ],
      ];
      expect(spectralRadius(product), lessThan(1));
    });

    test('solver is stable for the rotor inertia range', () {
      for (final inertia in [0.3e-6, 3e-6]) {
        expect(
          solveObserverGains(rotorInertia: inertia).expand((row) => row),
          everyElement(predicate<double>((value) => value.isFinite)),
        );
      }
    });
  });

  group('spectralRadius', () {
    test('matches known values', () {
      expect(
        spectralRadius([
          [0.5, 0],
          [0, -0.9],
        ]),
        closeTo(0.9, 1e-6),
      );
      expect(
        spectralRadius([
          [1.1, 0],
          [0, 0.2],
        ]),
        closeTo(1.1, 1e-6),
      );
    });
  });
}
