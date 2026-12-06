import 'dart:math' as math;

import '../communication/protocol.dart';
import 'lqr_design.dart';
import 'simulation_constants.dart';

/// Local cart-pole model that imitates the firmware's states and commands.
///
/// Full coupled cart-pole dynamics (rod reaction acts on the cart), friction, a voltage-driven
/// DC gear motor (belt force from voltage, back-EMF as speed-dependent damping, gearbox dead band),
/// limit switches, an encoder-quantised rod angle and a Hall-encoder-quantised cart position.
/// The controllers run every integration step on the quantised measurements.
/// Pure Dart: advance it with [step], no timers inside.
class CartPoleSimulator {
  CartPoleSimulator({
    double initialCartPositionMeters = 0,
    double initialRodAngleRadians = 178 * math.pi / 180,
    PendulumMode initialMode = PendulumMode.idle,
  }) : _cartPositionMeters = initialCartPositionMeters,
       _rodAngleRadians = initialRodAngleRadians,
       _mode = initialMode {
    _measuredAngleRadians = _quantise(_rodAngleRadians);
    _previousMeasuredAngleRadians = _measuredAngleRadians;
    _measuredCartPositionMeters = _quantiseCartPosition(_cartPositionMeters);
    _previousMeasuredCartPositionMeters = _measuredCartPositionMeters;
    if (initialMode == PendulumMode.stabilize) {
      _targetMeters = initialCartPositionMeters;
      _rampedTargetMeters = initialCartPositionMeters;
      _observerState[0] = _measuredCartPositionMeters;
      _observerState[2] = _wrap(_measuredAngleRadians);
    }
  }

  // Constants of the model, shared by the dynamics and the swing-up inverse dynamics.
  static const double _couplingMass =
      pendulumMassKilograms * pendulumCentreOfMassMeters;
  // The motor rotor inertia acts as extra cart mass on the belt.
  static const double _totalMass =
      cartMassKilograms + motorReflectedMassKilograms + pendulumMassKilograms;
  static const double _gravityTorqueGain =
      _couplingMass * gravityMetersPerSecondSquared;
  static const double _radiansPerCount =
      2 * math.pi / encoderCountsPerRevolution;
  // Energy gap between hanging at rest and upright at rest.
  static const double _energyGapJoules = 2 * _gravityTorqueGain;
  static const double _maximumCatchUpSeconds = 1;

  // True cart position; the controllers and telemetry only see the Hall-encoder count below.
  double _cartPositionMeters;
  late double _measuredCartPositionMeters;
  // True velocity: only the dynamics use it; the firmware logic uses the estimate below.
  double _cartVelocityMetersPerSecond = 0;
  double _previousMeasuredCartPositionMeters = 0;
  double _estimatedCartVelocityMetersPerSecond = 0;
  // Continuous (unwrapped) rod angle, 0 = upright.
  double _rodAngleRadians;
  double _rodAngularVelocityRadiansPerSecond = 0;
  late double _measuredAngleRadians;
  late double _previousMeasuredAngleRadians;
  double _estimatedAngularVelocityRadiansPerSecond = 0;
  // Stabilize-mode Kalman observer state: position, velocity, wrapped angle, angular velocity
  // and the voltage disturbance on the cart (friction estimate, in volts).
  final List<double> _observerState = [0, 0, 0, 0, 0];
  double _appliedVoltageVolts = 0;
  double _slewedVoltageVolts = 0;
  double _targetMeters = 0;
  double _rampedTargetMeters = 0;
  int _stepCount = 0;
  double _pendingSeconds = 0;
  double _kickDirection = 1;
  // Swing-up is not allowed to catch until the rod has been below horizontal once.
  bool _catchArmed = true;
  // Swing-up centring phase (Start from a hanging rod): the cart goes to 0 gently first.
  bool _centring = false;
  double _centredSeconds = 0;
  // After Reset the cart drives back to 0 in idle, then the driver switches off.
  bool _returningHome = false;
  PendulumMode _mode;
  // Only for the telemetry: the model always balances with LQR.
  ControllerKind _controller = ControllerKind.lqr;

  PendulumMode get mode => _mode;
  ControllerKind get controller => _controller;

  /// Simulated time, always a whole number of integration steps.
  double get elapsedSeconds => _stepCount * integrationStepSeconds;

  Telemetry get telemetry => Telemetry(
    timeMilliseconds: (elapsedSeconds * 1000).round(),
    cartPositionMeters: _measuredCartPositionMeters,
    cartVelocityMetersPerSecond: _reportedCartVelocityMetersPerSecond,
    rodAngleRadians: _wrap(_measuredAngleRadians),
    rodAngularVelocityRadiansPerSecond:
        _reportedAngularVelocityRadiansPerSecond,
    targetCartPositionMeters: _reportedTargetMeters,
    controller: _controller,
    mode: _mode,
  );

  /// Target the firmware reports: the catch target 0 during swing-up, otherwise the cart
  /// position (nothing is being steered to a target).
  double get _reportedTargetMeters => switch (_mode) {
    PendulumMode.stabilize => _targetMeters,
    PendulumMode.swingUp => 0,
    _ => _measuredCartPositionMeters,
  };

  /// Velocities reported and controlled on come from the same estimator while stabilizing.
  bool get _observerActive => _mode == PendulumMode.stabilize;

  double get _reportedCartVelocityMetersPerSecond => _observerActive
      ? _observerState[1]
      : _estimatedCartVelocityMetersPerSecond;

  double get _reportedAngularVelocityRadiansPerSecond => _observerActive
      ? _observerState[3]
      : _estimatedAngularVelocityRadiansPerSecond;

  /// Rod angle as the encoder reports it: whole counts of 2400 per revolution.
  double _quantise(double angleRadians) =>
      (angleRadians / _radiansPerCount).round() * _radiansPerCount;

  /// Cart position as the motor's Hall encoder reports it: whole counts of 440 per revolution.
  double _quantiseCartPosition(double positionMeters) =>
      (positionMeters / cartMetersPerEncoderCount).round() *
      cartMetersPerEncoderCount;

  /// Angle wrapped to (-pi, pi], 0 = upright.
  double _wrap(double angleRadians) {
    var wrapped = angleRadians % (2 * math.pi);
    if (wrapped > math.pi) wrapped -= 2 * math.pi;
    if (wrapped <= -math.pi) wrapped += 2 * math.pi;
    return wrapped;
  }

  /// Applies a command like the firmware; one it does not take in the current state is ignored
  /// (the telemetry shows whether it took effect).
  void handleCommand(Command command) {
    switch (command.kind) {
      case CommandKind.start:
        if (_mode != PendulumMode.idle) return;
        _returningHome = false;
        if (_wrappedAngleDegreesAbsolute <= holdUprightMaxAngleDegrees) {
          _enterStabilize(0);
        } else {
          _beginSwingUp();
        }
      case CommandKind.reset:
        _mode = PendulumMode.idle;
        _centring = false;
        _returningHome = true;
      case CommandKind.selectController:
        if (_mode == PendulumMode.idle) _controller = command.controller!;
      case CommandKind.setTarget:
        if (_mode != PendulumMode.stabilize) return;
        final requested = command.targetCartPositionMeters ?? 0;
        _targetMeters = requested
            .clamp(-targetLimitMeters, targetLimitMeters)
            .toDouble();
    }
  }

  double get _wrappedAngleDegreesAbsolute =>
      _wrap(_measuredAngleRadians).abs() * 180 / math.pi;

  /// Centres the cart first, then pumps energy into the rod until it can be caught.
  void _beginSwingUp() {
    _mode = PendulumMode.swingUp;
    _centring = true;
    _centredSeconds = 0;
    _catchArmed = _wrappedAngleDegreesAbsolute > swingCatchArmAngleDegrees;
    _kickDirection = _measuredCartPositionMeters > 0 ? -1 : 1;
  }

  void _enterStabilize(double targetMeters) {
    _mode = PendulumMode.stabilize;
    _targetMeters = targetMeters;
    _rampedTargetMeters = _measuredCartPositionMeters;
    _observerState[0] = _measuredCartPositionMeters;
    _observerState[1] = _estimatedCartVelocityMetersPerSecond;
    _observerState[2] = _wrap(_measuredAngleRadians);
    _observerState[3] = _estimatedAngularVelocityRadiansPerSecond;
    _observerState[4] = 0;
  }

  /// Kalman filter on the linearised model plus a cart voltage disturbance: predicts with the
  /// voltage the driver applied and corrects with the quantised Hall-encoder position and the
  /// quantised rod angle. The disturbance state soaks up rail and gearbox friction.
  void _updateObserver() {
    final (stateTransition, inputTransition) = discreteLinearModel;
    final gains = observerGains;
    final state = _observerState;
    final predicted = [
      for (var row = 0; row < 4; row++)
        stateTransition[row][0] * state[0] +
            stateTransition[row][1] * state[1] +
            stateTransition[row][2] * state[2] +
            stateTransition[row][3] * state[3] +
            inputTransition[row][0] * (_appliedVoltageVolts + state[4]),
      state[4],
    ];
    final positionInnovation = _measuredCartPositionMeters - predicted[0];
    final angleInnovation = _wrap(_measuredAngleRadians) - predicted[2];
    for (var row = 0; row < 5; row++) {
      state[row] =
          predicted[row] +
          gains[row][0] * positionInnovation +
          gains[row][1] * angleInnovation;
    }
  }

  /// Advances simulated time by [deltaSeconds] in fixed 1 ms steps; the remainder is carried.
  void step(double deltaSeconds) {
    if (!deltaSeconds.isFinite || deltaSeconds < 0) return;
    _pendingSeconds += math.min(deltaSeconds, _maximumCatchUpSeconds);
    while (_pendingSeconds >= integrationStepSeconds) {
      _pendingSeconds -= integrationStepSeconds;
      _integrate();
    }
  }

  void _integrate() {
    _stepCount++;
    _sense();
    _updateModeTransitions();
    if (_observerActive) _updateObserver();
    final voltage = _slewVoltage(_limitVoltage(_commandedVoltage()));
    _appliedVoltageVolts = voltage;
    // Driven motor: back-EMF damping; driver off: gearbox drag.
    final damping = switch (_mode) {
      _ when _returningHome => motorBackEmfDampingNewtonSecondsPerMeter,
      PendulumMode.idle ||
      PendulumMode.fault => idleDampingNewtonSecondsPerMeter,
      _ => motorBackEmfDampingNewtonSecondsPerMeter,
    };
    _advanceDynamics(voltage * forcePerVoltNewtons, damping);
    _checkRailLimits();
  }

  /// Encoder samples plus the firmware's low-pass velocity estimates.
  void _sense() {
    _measuredCartPositionMeters = _quantiseCartPosition(_cartPositionMeters);
    _estimatedCartVelocityMetersPerSecond +=
        integrationStepSeconds /
        cartVelocityFilterSeconds *
        ((_measuredCartPositionMeters - _previousMeasuredCartPositionMeters) /
                integrationStepSeconds -
            _estimatedCartVelocityMetersPerSecond);
    _previousMeasuredCartPositionMeters = _measuredCartPositionMeters;
    _measuredAngleRadians = _quantise(_rodAngleRadians);
    final rawVelocity =
        (_measuredAngleRadians - _previousMeasuredAngleRadians) /
        integrationStepSeconds;
    _previousMeasuredAngleRadians = _measuredAngleRadians;
    _estimatedAngularVelocityRadiansPerSecond +=
        integrationStepSeconds /
        angularVelocityFilterSeconds *
        (rawVelocity - _estimatedAngularVelocityRadiansPerSecond);
  }

  void _updateModeTransitions() {
    final angleDegreesAbsolute =
        _wrap(_measuredAngleRadians).abs() * 180 / math.pi;
    if (_returningHome &&
        _measuredCartPositionMeters.abs() < centringDoneDistanceMeters &&
        _estimatedCartVelocityMetersPerSecond.abs() <
            centringDoneSpeedMetersPerSecond) {
      _returningHome = false;
    }
    if (_mode == PendulumMode.swingUp) {
      if (angleDegreesAbsolute > swingCatchArmAngleDegrees) _catchArmed = true;
      if (_centring) _updateCentring();
      if (_catchArmed && _canCatch(angleDegreesAbsolute)) {
        _enterStabilize(0);
      }
    } else if (_mode == PendulumMode.stabilize &&
        angleDegreesAbsolute > rodFallAngleDegrees) {
      _mode = PendulumMode.fault;
    }
  }

  /// Ends the centring phase once the cart sits at 0 and the hanging rod has mostly settled.
  void _updateCentring() {
    final centred =
        _measuredCartPositionMeters.abs() < centringDoneDistanceMeters &&
        _estimatedCartVelocityMetersPerSecond.abs() <
            centringDoneSpeedMetersPerSecond;
    _centredSeconds = centred ? _centredSeconds + integrationStepSeconds : 0;
    final rodSettled =
        _wrap(_measuredAngleRadians - math.pi).abs() <
            centringSettledAngleRadians &&
        _estimatedAngularVelocityRadiansPerSecond.abs() <
            centringSettledAngularVelocityRadiansPerSecond;
    if (centred &&
        (rodSettled || _centredSeconds > centringSettleTimeoutSeconds)) {
      _centring = false;
      _kickDirection = _measuredCartPositionMeters > 0 ? -1 : 1;
    }
  }

  bool _canCatch(double angleDegreesAbsolute) {
    if (angleDegreesAbsolute > catchAngleDegrees) return false;
    // Too fast or too close to a rail end: keep pumping and centring, the rod comes round again.
    if (_estimatedCartVelocityMetersPerSecond.abs() >
            catchMaxCartSpeedMetersPerSecond ||
        _measuredCartPositionMeters.abs() > catchMaxCartPositionMeters) {
      return false;
    }
    final energyRatio = _rodEnergyError() / _energyGapJoules;
    return energyRatio > catchEnergyLowestRatio &&
        energyRatio < catchEnergyHighestRatio;
  }

  /// Rod energy relative to upright at rest (0 upright, -2 m g l hanging), from measurements.
  double _rodEnergyError() {
    final kinetic =
        0.5 *
        pendulumInertiaKilogramMetersSquared *
        _estimatedAngularVelocityRadiansPerSecond *
        _estimatedAngularVelocityRadiansPerSecond;
    final potential =
        _gravityTorqueGain * (math.cos(_measuredAngleRadians) - 1);
    return kinetic + potential;
  }

  /// Motor voltage the active controller asks for (before the driver limit).
  double _commandedVoltage() {
    switch (_mode) {
      case PendulumMode.idle:
        return _returningHome
            ? _voltageForForce(_positionControlForce(0))
            : 0;
      case PendulumMode.fault:
        return 0;
      case PendulumMode.stabilize:
        return _stabilizerVoltage();
      case PendulumMode.swingUp:
        return _voltageForForce(_swingUpForce());
    }
  }

  /// Voltage that makes the motor push the belt with [forceNewtons] at the current cart speed
  /// (inverts the force per volt and the back-EMF damping).
  double _voltageForForce(double forceNewtons) =>
      (forceNewtons +
          motorBackEmfDampingNewtonSecondsPerMeter *
              _estimatedCartVelocityMetersPerSecond) /
      forcePerVoltNewtons;

  /// LQR on the measured state (output: motor voltage), with the target position ramped at a
  /// fixed speed.
  double _stabilizerVoltage() {
    final maxRamp = targetRampMetersPerSecond * integrationStepSeconds;
    final remainingMeters = _targetMeters - _rampedTargetMeters;
    _rampedTargetMeters += remainingMeters.clamp(-maxRamp, maxRamp).toDouble();

    final gains = lqrGains;
    final positionErrorMeters =
        _measuredCartPositionMeters - _rampedTargetMeters;
    final feedback =
        -(gains[0] * positionErrorMeters +
            gains[1] * _observerState[1] +
            gains[2] * _observerState[2] +
            gains[3] * _observerState[3]);
    // Cancel the estimated friction (disturbance is the voltage-equivalent acting on the cart).
    final voltage = feedback - _observerState[4];
    return voltage;
  }

  /// Energy pumping (Astrom-Furuta) plus centring and a soft wall; the wanted cart
  /// acceleration is turned into a force with the model's inverse dynamics.
  double _swingUpForce() {
    if (_centring) return _positionControlForce(0);
    // Aim a little above upright energy so friction does not stall the swing short of the top.
    final energyDeficitRatio =
        (swingEnergyOvershootRatio - _rodEnergyError() / _energyGapJoules)
            .clamp(0.0, 1.2)
            .toDouble();
    final angleRadians = _measuredAngleRadians;
    final angularVelocity = _estimatedAngularVelocityRadiansPerSecond;

    final nearHanging = _wrap(angleRadians - math.pi).abs() < 0.12;
    final wrappedAngle = _wrap(angleRadians);
    var acceleration = 0.0;
    if (!_catchArmed && wrappedAngle.abs() < swingFallKickAngleRadians) {
      // Rod is still near upright and must be let down: accelerate the cart away from its lean.
      final fallSign = wrappedAngle == 0 ? _kickDirection : wrappedAngle.sign;
      acceleration =
          -fallSign * swingFallKickAccelerationMetersPerSecondSquared;
    } else if (nearHanging &&
        angularVelocity.abs() < swingRestAngularVelocityRadiansPerSecond) {
      // Hanging at rest gives no pumping direction: kick toward the rail centre (direction fixed when swing-up starts).
      acceleration =
          _kickDirection * swingKickAccelerationMetersPerSecondSquared;
    } else if (_catchArmed && wrappedAngle.abs() < swingApproachAngleRadians) {
      // Rod is close to upright: stop pumping and bring the cart to rest so the catch can happen.
      acceleration =
          -swingApproachBrakingGainPerSecond *
          _estimatedCartVelocityMetersPerSecond;
    } else {
      final pumpDirection =
          (angularVelocity *
                  math.cos(angleRadians) /
                  swingRestAngularVelocityRadiansPerSecond)
              .clamp(-1.0, 1.0);
      final pumpStrength = (swingEnergyGain * energyDeficitRatio)
          .clamp(0.0, 1.0)
          .toDouble();
      acceleration =
          -swingMaxPumpAccelerationMetersPerSecondSquared *
          pumpStrength *
          pumpDirection;
    }
    acceleration -=
        swingCentringStiffnessPerSecondSquared * _measuredCartPositionMeters +
        swingCentringDampingPerSecond * _estimatedCartVelocityMetersPerSecond;
    final overshootMeters =
        _measuredCartPositionMeters.abs() - swingSoftWallStartMeters;
    if (overshootMeters > 0) {
      acceleration -=
          swingSoftWallStiffnessPerSecondSquared *
          overshootMeters *
          _measuredCartPositionMeters.sign;
      if (_estimatedCartVelocityMetersPerSecond *
              _measuredCartPositionMeters.sign >
          0) {
        acceleration -=
            swingSoftWallDampingPerSecond *
            _estimatedCartVelocityMetersPerSecond;
      }
    }
    // Respect the motor top speed: speeding up fades out between the soft and the hard speed.
    if (acceleration * _estimatedCartVelocityMetersPerSecond > 0) {
      final fade =
          (1 -
                  (_estimatedCartVelocityMetersPerSecond.abs() -
                          swingSoftSpeedMetersPerSecond) /
                      (swingMaxSpeedMetersPerSecond -
                          swingSoftSpeedMetersPerSecond))
              .clamp(0.0, 1.0);
      acceleration *= fade;
    }
    acceleration = acceleration
        .clamp(
          -swingMaxAccelerationMetersPerSecondSquared,
          swingMaxAccelerationMetersPerSecondSquared,
        )
        .toDouble();

    return _forceForAcceleration(acceleration) +
        _frictionCompensation(acceleration);
  }

  /// Force that cancels the cart friction (Coulomb in the wanted push direction, plus viscous)
  /// so the wanted acceleration is what the cart really does.
  double _frictionCompensation(
    double wantedAccelerationMetersPerSecondSquared,
  ) =>
      cartCoulombFrictionNewtons *
          (wantedAccelerationMetersPerSecondSquared /
                  swingFrictionBlendAccelerationMetersPerSecondSquared)
              .clamp(-1.0, 1.0) +
      railViscousFrictionNewtonSecondsPerMeter *
          _estimatedCartVelocityMetersPerSecond;

  /// Gentle speed- and acceleration-limited position controller (swing-up centring).
  double _positionControlForce(double targetMeters) {
    final error = targetMeters - _measuredCartPositionMeters;
    final speedLimit = math.min(
      gentleMaxSpeedMetersPerSecond,
      math.min(
        math.sqrt(
          2 * gentleBrakingAccelerationMetersPerSecondSquared * error.abs(),
        ),
        gentlePositionGainPerSecond * error.abs(),
      ),
    );
    final desiredSpeed = error.sign * speedLimit;
    final acceleration =
        (gentleSpeedGainPerSecond *
                (desiredSpeed - _estimatedCartVelocityMetersPerSecond))
            .clamp(
              -gentleMaxAccelerationMetersPerSecondSquared,
              gentleMaxAccelerationMetersPerSecondSquared,
            )
            .toDouble();
    // Feed forward the rail friction so the cart does not stall short of the target.
    final frictionFeedForward =
        cartCoulombFrictionNewtons *
        (error / gentleFrictionFeedForwardMeters).clamp(-1.0, 1.0);
    return _forceForAcceleration(acceleration) + frictionFeedForward;
  }

  /// Force that yields this cart acceleration given the rod's reaction.
  double _forceForAcceleration(double acceleration) {
    final angleRadians = _measuredAngleRadians;
    final angularVelocity = _estimatedAngularVelocityRadiansPerSecond;
    final cosine = math.cos(angleRadians);
    final sine = math.sin(angleRadians);
    final rodAngularAcceleration =
        (_gravityTorqueGain * sine - _couplingMass * cosine * acceleration) /
        pendulumInertiaKilogramMetersSquared;
    final force =
        _totalMass * acceleration +
        _couplingMass *
            (cosine * rodAngularAcceleration -
                sine * angularVelocity * angularVelocity);
    return force;
  }

  /// BTS7960 driver: the PWM limit caps the motor voltage (the back-EMF then caps the speed).
  double _limitVoltage(double voltage) => voltage
      .clamp(-commandedVoltageLimitVolts, commandedVoltageLimitVolts)
      .toDouble();

  /// PWM ramp: the driven voltage cannot jump (12 V in 25 ms); a disabled driver drops it at once.
  double _slewVoltage(double wantedVolts) {
    final driverEnabled =
        _mode == PendulumMode.stabilize ||
        _mode == PendulumMode.swingUp ||
        _returningHome;
    if (!driverEnabled) return _slewedVoltageVolts = 0;
    const maxStep = voltageSlewVoltsPerSecond * integrationStepSeconds;
    _slewedVoltageVolts += (wantedVolts - _slewedVoltageVolts)
        .clamp(-maxStep, maxStep)
        .toDouble();
    return _slewedVoltageVolts;
  }

  /// One RK4 step of the coupled cart-pole equations with friction.
  void _advanceDynamics(
    double driveForceNewtons,
    double extraDampingNewtonSecondsPerMeter,
  ) {
    List<double> derivative(List<double> state) {
      final velocity = state[1];
      final angle = state[2];
      final angularVelocity = state[3];
      final cartFriction =
          cartCoulombFrictionNewtons *
              _smoothSign(velocity / railCoulombSmoothingMetersPerSecond) +
          (railViscousFrictionNewtonSecondsPerMeter +
                  extraDampingNewtonSecondsPerMeter) *
              velocity;
      final pivotTorque =
          -pivotViscousFrictionNewtonMeterSecondsPerRadian * angularVelocity -
          pivotCoulombFrictionNewtonMeters *
              _smoothSign(
                angularVelocity / pivotCoulombSmoothingRadiansPerSecond,
              );
      final cosine = math.cos(angle);
      final sine = math.sin(angle);
      final cartForce =
          driveForceNewtons -
          cartFriction +
          _couplingMass * sine * angularVelocity * angularVelocity;
      final rodTorque = _gravityTorqueGain * sine + pivotTorque;
      final determinant =
          _totalMass * pendulumInertiaKilogramMetersSquared -
          _couplingMass * cosine * _couplingMass * cosine;
      final cartAcceleration =
          (pendulumInertiaKilogramMetersSquared * cartForce -
              _couplingMass * cosine * rodTorque) /
          determinant;
      final rodAcceleration =
          (_totalMass * rodTorque - _couplingMass * cosine * cartForce) /
          determinant;
      return [velocity, cartAcceleration, angularVelocity, rodAcceleration];
    }

    List<double> advance(
      List<double> state,
      List<double> slope,
      double seconds,
    ) => [
      for (var index = 0; index < 4; index++)
        state[index] + slope[index] * seconds,
    ];

    final start = [
      _cartPositionMeters,
      _cartVelocityMetersPerSecond,
      _rodAngleRadians,
      _rodAngularVelocityRadiansPerSecond,
    ];
    const half = integrationStepSeconds / 2;
    final first = derivative(start);
    final second = derivative(advance(start, first, half));
    final third = derivative(advance(start, second, half));
    final fourth = derivative(advance(start, third, integrationStepSeconds));
    double blended(int index) =>
        (first[index] + 2 * second[index] + 2 * third[index] + fourth[index]) /
        6;
    _cartPositionMeters += blended(0) * integrationStepSeconds;
    _cartVelocityMetersPerSecond += blended(1) * integrationStepSeconds;
    _rodAngleRadians += blended(2) * integrationStepSeconds;
    _rodAngularVelocityRadiansPerSecond += blended(3) * integrationStepSeconds;
  }

  double _smoothSign(double value) {
    if (value > 8) return 1;
    if (value < -8) return -1;
    final exponential = math.exp(2 * value);
    return (exponential - 1) / (exponential + 1);
  }

  /// Rubber bumper: inelastic stop. A hit raises the fault state.
  void _checkRailLimits() {
    if (_cartPositionMeters >= limitSwitchPositionMeters) {
      _hitLimit(limitSwitchPositionMeters);
    } else if (_cartPositionMeters <= -limitSwitchPositionMeters) {
      _hitLimit(-limitSwitchPositionMeters);
    }
  }

  void _hitLimit(double limitMeters) {
    _cartPositionMeters = limitMeters;
    _cartVelocityMetersPerSecond = 0;
    _mode = PendulumMode.fault;
  }
}
