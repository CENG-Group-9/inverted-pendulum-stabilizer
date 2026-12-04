import 'dart:math' as math;

import 'simulation_constants.dart';
import '../protocol/physical_constants.dart';

typedef _Matrix = List<List<double>>;

/// Gains `[position, velocity, angle, angular velocity]` for `volts = -gains . error`
/// of the linearised cart-pole about the upright position (motor voltage is the input).
List<double> get lqrGains => _cachedGains ??= solveLqrGains();

List<double>? _cachedGains;

_Matrix _zeros(int rows, int columns) =>
    List.generate(rows, (_) => List<double>.filled(columns, 0));

_Matrix _multiply(_Matrix left, _Matrix right) {
  final result = _zeros(left.length, right.first.length);
  for (var row = 0; row < left.length; row++) {
    for (var inner = 0; inner < right.length; inner++) {
      final value = left[row][inner];
      if (value == 0) continue;
      for (var column = 0; column < right.first.length; column++) {
        result[row][column] += value * right[inner][column];
      }
    }
  }
  return result;
}

_Matrix _transpose(_Matrix matrix) => [
  for (var column = 0; column < matrix.first.length; column++)
    [for (final row in matrix) row[column]],
];

/// Steady-state Kalman gains, `[row][measurement]`, 5 x 2, for the discretised model
/// augmented with a slowly varying voltage disturbance on the cart (rail and gearbox friction).
/// The measurements are cart position (motor Hall encoder, quantised) and rod angle (encoder,
/// quantised). Noise levels come from the observer constants.
List<List<double>> get observerGains =>
    _cachedObserverGains ??= solveObserverGains();

List<List<double>>? _cachedObserverGains;

/// Discrete `(stateTransition, inputTransition)` of the linearised cart-pole driven by the DC
/// motor (input = volts, back-EMF damping in the state matrix) at the controller period, from the
/// 2x2 mass matrix inverse and a Taylor series for the exponential.
/// Cached: the simulator's observer reads it every 1 ms step. Do not modify the matrices.
(_Matrix, _Matrix) get discreteLinearModel =>
    _cachedLinearModel ??= discreteLinearModelFor();

(_Matrix, _Matrix)? _cachedLinearModel;

/// Solves and caches the LQR gains, observer gains and linear model now, so the first catch in
/// the simulation does not stall a frame with tens of milliseconds of matrix work.
void warmUpControllerDesign() {
  lqrGains;
  observerGains;
  discreteLinearModel;
}

/// [discreteLinearModel] for a given motor rotor inertia (an estimate: about 0.3e-6 to 3e-6 kg*m^2
/// for a 520-size motor); it acts as extra cart mass on the belt, J * N^2 / r^2.
(_Matrix, _Matrix) discreteLinearModelFor({
  double rotorInertia = motorRotorInertiaKilogramMetersSquared,
}) {
  final reflectedMass =
      rotorInertia *
      motorGearRatio *
      motorGearRatio /
      (pulleyRadiusMeters * pulleyRadiusMeters);
  final totalMass = cartMassKilograms + reflectedMass + pendulumMassKilograms;
  const couplingMass = pendulumMassKilograms * pendulumCentreOfMassMeters;
  final determinant =
      totalMass * pendulumInertiaKilogramMetersSquared -
      couplingMass * couplingMass;
  const gravityTorqueGain = couplingMass * gravityMetersPerSecondSquared;

  // The motor force is forcePerVolt * V - backEmfDamping * velocity; the damping term lands in
  // the same two rows as the force input.
  final cartForceAcceleration =
      pendulumInertiaKilogramMetersSquared / determinant;
  final rodForceAcceleration = -couplingMass / determinant;
  const damping = motorBackEmfDampingNewtonSecondsPerMeter;

  // State derivative = A * state + B * volts.
  final stateMatrix = <List<double>>[
    [0, 1, 0, 0],
    [
      0,
      -damping * cartForceAcceleration,
      -couplingMass * gravityTorqueGain / determinant,
      0,
    ],
    [0, 0, 0, 1],
    [
      0,
      -damping * rodForceAcceleration,
      totalMass * gravityTorqueGain / determinant,
      0,
    ],
  ];
  final inputMatrix = <List<double>>[
    [0],
    [forcePerVoltNewtons * cartForceAcceleration],
    [0],
    [forcePerVoltNewtons * rodForceAcceleration],
  ];

  // exp(A dt) and the integral of exp(A s) B ds as Taylor series (dt is tiny).
  const stepSeconds = integrationStepSeconds;
  var stateTransition = _identity(4);
  var inputTransition = _zeros(4, 1);
  var powerTerm = _identity(4);
  var factorial = 1.0;
  for (var order = 0; order < 6; order++) {
    if (order > 0) {
      powerTerm = _multiply(powerTerm, stateMatrix);
      factorial *= order;
      stateTransition = _add(
        stateTransition,
        _scale(powerTerm, math.pow(stepSeconds, order) / factorial),
      );
    }
    final inputTerm = _multiply(powerTerm, inputMatrix);
    inputTransition = _add(
      inputTransition,
      _scale(
        inputTerm,
        math.pow(stepSeconds, order + 1) / (factorial * (order + 1)),
      ),
    );
  }
  return (stateTransition, inputTransition);
}

/// Iterates the filter Riccati equation to steady state (runs once, a few milliseconds).
/// Throws [StateError] if it does not converge or the error dynamics are not stable.
List<List<double>> solveObserverGains({
  double rotorInertia = motorRotorInertiaKilogramMetersSquared,
}) {
  final (stateTransition4, inputTransition) = discreteLinearModelFor(
    rotorInertia: rotorInertia,
  );
  final stateTransition = [
    for (var row = 0; row < 5; row++)
      [
        for (var column = 0; column < 5; column++)
          row < 4 && column < 4
              ? stateTransition4[row][column]
              : row < 4
              ? inputTransition[row][0]
              : (column == 4 ? 1.0 : 0.0),
      ],
  ];
  final processNoise = [
    for (var row = 0; row < 5; row++)
      [
        for (var column = 0; column < 5; column++)
          row == column ? observerProcessNoise[row] : 0.0,
      ],
  ];
  const positionVariance =
      observerPositionNoiseMeters * observerPositionNoiseMeters;
  const angleVariance = observerAngleNoiseRadians * observerAngleNoiseRadians;
  var covariance = _identity(5);
  var gains = _zeros(5, 2);
  var converged = false;
  for (var iteration = 0; iteration < 400000; iteration++) {
    final predicted = _symmetrize(
      _add(
        _multiply(
          _multiply(stateTransition, covariance),
          _transpose(stateTransition),
        ),
        processNoise,
      ),
    );
    // Innovation covariance: rows/columns 0 and 2 of the prediction plus the noise.
    final s00 = predicted[0][0] + positionVariance;
    final s01 = predicted[0][2];
    final s11 = predicted[2][2] + angleVariance;
    final determinant = s00 * s11 - s01 * s01;
    final inverse = [
      [s11 / determinant, -s01 / determinant],
      [-s01 / determinant, s00 / determinant],
    ];
    final cross = [
      for (var row = 0; row < 5; row++) [predicted[row][0], predicted[row][2]],
    ];
    gains = _multiply(cross, inverse);
    final next = _zeros(5, 5);
    var largestChange = 0.0;
    for (var row = 0; row < 5; row++) {
      for (var column = 0; column < 5; column++) {
        final value =
            predicted[row][column] -
            gains[row][0] * predicted[0][column] -
            gains[row][1] * predicted[2][column];
        next[row][column] = value;
        largestChange = math.max(
          largestChange,
          (value - covariance[row][column]).abs() / (1e-18 + value.abs()),
        );
      }
    }
    covariance = _symmetrize(next);
    if (!largestChange.isFinite) {
      throw StateError('Observer Riccati iteration diverged (non-finite).');
    }
    if (largestChange < 1e-9) {
      converged = true;
      break;
    }
  }
  if (!converged) {
    throw StateError('Observer Riccati iteration did not converge.');
  }
  if (!gains.every((row) => row.every((value) => value.isFinite))) {
    throw StateError('Observer gains are not finite.');
  }
  // Error dynamics of the corrected estimate: (I - K C) F.
  final correction = _identity(5);
  for (var row = 0; row < 5; row++) {
    correction[row][0] -= gains[row][0];
    correction[row][2] -= gains[row][1];
  }
  final radius = spectralRadius(_multiply(correction, stateTransition));
  if (!(radius < 1)) {
    throw StateError(
      'Observer error dynamics are unstable (spectral radius $radius).',
    );
  }
  return gains;
}

/// Discretises the linear model at the controller period and iterates the discrete Riccati
/// equation to its steady state (runs once at startup, a few milliseconds).
/// Throws [StateError] if it does not converge, a gain is not finite or the closed loop
/// `A - B K` is not stable.
List<double> solveLqrGains({
  double positionWeight = lqrPositionWeight,
  double velocityWeight = lqrVelocityWeight,
  double angleWeight = lqrAngleWeight,
  double angularVelocityWeight = lqrAngularVelocityWeight,
  double voltageWeight = lqrVoltageWeight,
  double rotorInertia = motorRotorInertiaKilogramMetersSquared,
}) {
  final (stateTransition, inputTransition) = discreteLinearModelFor(
    rotorInertia: rotorInertia,
  );

  final stateWeights = [
    positionWeight,
    velocityWeight,
    angleWeight,
    angularVelocityWeight,
  ];
  final transitionTransposed = _transpose(stateTransition);
  final inputTransposed = _transpose(inputTransition);
  var riccati = _zeros(4, 4);
  for (var index = 0; index < 4; index++) {
    riccati[index][index] = stateWeights[index];
  }
  var gains = <double>[0, 0, 0, 0];
  var converged = false;
  for (var iteration = 0; iteration < 20000; iteration++) {
    final inputProjection = _multiply(inputTransposed, riccati);
    final denominator =
        voltageWeight + _multiply(inputProjection, inputTransition)[0][0];
    final gainRow = _scale(
      _multiply(inputProjection, stateTransition),
      1 / denominator,
    )[0];
    final correction = _multiply(
      _multiply(transitionTransposed, _transpose(inputProjection)),
      [gainRow],
    );
    final next = _symmetrize(
      _add(
        _multiply(_multiply(transitionTransposed, riccati), stateTransition),
        _scale(correction, -1),
      ),
    );
    var largestChange = 0.0;
    for (var row = 0; row < 4; row++) {
      for (var column = 0; column < 4; column++) {
        final value =
            next[row][column] + (row == column ? stateWeights[row] : 0);
        final change = (value - riccati[row][column]).abs();
        if (change > largestChange) largestChange = change;
        next[row][column] = value;
      }
    }
    riccati = next;
    gains = gainRow;
    if (!largestChange.isFinite || !gains.every((value) => value.isFinite)) {
      throw StateError('LQR Riccati iteration diverged (non-finite).');
    }
    if (largestChange < 1e-7 * (1 + riccati[2][2])) {
      converged = true;
      break;
    }
  }
  if (!converged) {
    throw StateError('LQR Riccati iteration did not converge.');
  }
  final closedLoop = _add(
    stateTransition,
    _scale(_multiply(inputTransition, [gains]), -1),
  );
  final radius = spectralRadius(closedLoop);
  if (!(radius < 1)) {
    throw StateError(
      'LQR closed loop is unstable (spectral radius $radius, gains $gains).',
    );
  }
  return gains;
}

/// Spectral radius estimate of a square matrix by repeated squaring with renormalisation:
/// `rho = ||M^(2^k)||^(1 / 2^k)`, k = 30.
double spectralRadius(List<List<double>> matrix) {
  var power = [
    for (final row in matrix) [for (final value in row) value],
  ];
  var logScale = 0.0;
  const squarings = 30;
  double frobenius(_Matrix m) {
    var sum = 0.0;
    for (final row in m) {
      for (final value in row) {
        sum += value * value;
      }
    }
    return math.sqrt(sum);
  }

  for (var index = 0; index < squarings; index++) {
    final norm = frobenius(power);
    if (!norm.isFinite) return double.infinity;
    if (norm == 0) return 0;
    power = _multiply(_scale(power, 1 / norm), _scale(power, 1 / norm));
    logScale = 2 * (logScale + math.log(norm));
  }
  final norm = frobenius(power);
  if (norm == 0) return 0;
  return math.exp((logScale + math.log(norm)) / math.pow(2, squarings));
}

_Matrix _symmetrize(_Matrix matrix) => [
  for (var row = 0; row < matrix.length; row++)
    [
      for (var column = 0; column < matrix.length; column++)
        (matrix[row][column] + matrix[column][row]) / 2,
    ],
];

_Matrix _identity(int size) => [
  for (var row = 0; row < size; row++)
    [for (var column = 0; column < size; column++) row == column ? 1.0 : 0.0],
];

_Matrix _add(_Matrix left, _Matrix right) => [
  for (var row = 0; row < left.length; row++)
    [
      for (var column = 0; column < left.first.length; column++)
        left[row][column] + right[row][column],
    ],
];

_Matrix _scale(_Matrix matrix, num factor) => [
  for (final row in matrix) [for (final value in row) value * factor],
];
