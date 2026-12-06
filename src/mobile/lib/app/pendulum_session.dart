import 'dart:async';

import 'package:flutter/widgets.dart';
import 'package:sensors_plus/sensors_plus.dart';

import '../control/target_logic.dart';
import '../link/pendulum_link.dart';
import '../link/simulated_link.dart';
import '../link/web_socket_link.dart';
import '../protocol/protocol.dart';
import 'command_feedback.dart';

enum LinkKind { simulation, esp32 }

/// Whether the phone delivers accelerometer events (checked once after start).
enum TiltSensorStatus { checking, available, unavailable }

/// Delivery state of the last emergency stop request.
enum EmergencyStopState { none, pending, acknowledged, failed }

/// Button actions that can be blocked, for the "why is it disabled" message.
enum ControlAction {
  swingUp,
  holdUpright,
  stop,
  holdMove,
  centerTarget,
  tilt,
  setLevel,
}

typedef LinkFactory = PendulumLink Function(LinkKind kind);

typedef AccelerometerStreamFactory = Stream<AccelerometerEvent> Function();

Stream<AccelerometerEvent> createDefaultAccelerometerStream() =>
    accelerometerEventStream(samplingPeriod: SensorInterval.uiInterval);

PendulumLink createDefaultLink(LinkKind kind) {
  switch (kind) {
    case LinkKind.simulation:
      return SimulatedLink();
    case LinkKind.esp32:
      return WebSocketLink();
  }
}

/// Owns the active link and turns UI input into commands. UI listens to it.
class PendulumSession extends ChangeNotifier with WidgetsBindingObserver {
  PendulumSession({
    this.linkFactory = createDefaultLink,
    this.useAccelerometer = true,
    this.accelerometerStreamFactory = createDefaultAccelerometerStream,
    DateTime Function()? now,
  }) : _now = now ?? DateTime.now;

  static const double _maxTickSeconds = 0.2;
  static const Duration staleTelemetryAfter = Duration(milliseconds: 500);
  static const Duration emergencyRetryInterval = Duration(milliseconds: 200);
  static const int emergencyMaxAttempts = 10;
  static const Duration commandConfirmationTimeout = Duration(seconds: 1);
  static const Duration blockedMessageDuration = Duration(seconds: 4);
  static const Duration sensorDetectionTimeout = Duration(seconds: 1);
  static const Duration sensorStallAfter = Duration(milliseconds: 400);
  static const double maxPlausibleRollDegrees = 70;
  static const Duration landscapeFlipConfirmAfter = Duration(milliseconds: 300);
  static const Duration driveSuppressionAfterModeSwitch = Duration(seconds: 1);
  static const Duration driveStoppedMessageDuration = Duration(seconds: 3);

  final LinkFactory linkFactory;
  final bool useAccelerometer;
  final AccelerometerStreamFactory accelerometerStreamFactory;
  final DateTime Function() _now;
  final CommandIdGenerator _idGenerator = CommandIdGenerator();
  final HoldTargetController _holdController = HoldTargetController();
  final TiltController _tiltController = TiltController();

  PendulumLink? _link;
  LinkKind _linkKind = LinkKind.simulation;
  StreamSubscription<Telemetry>? _telemetrySubscription;
  StreamSubscription<Ack>? _ackSubscription;
  StreamSubscription<LinkConnectionState>? _stateSubscription;
  StreamSubscription<AccelerometerEvent>? _accelerometerSubscription;
  Timer? _targetTimer;
  Timer? _emergencyTimer;
  Timer? _feedbackTimer;
  Timer? _confirmationTimer;
  Timer? _sensorDetectionTimer;

  int _generation = 0;
  bool _disposed = false;
  bool _observingLifecycle = false;
  bool _appResumed = true;

  Telemetry? _telemetry;
  DateTime? _telemetryReceivedAt;
  Ack? _lastAck;
  LinkConnectionState _connectionState = LinkConnectionState.disconnected;
  bool _tiltEnabled = false;
  bool _userSwitchedTiltOff = false;
  bool _tiltAutoOnArmed = true;
  bool _tiltRamping = false;
  bool _tiltSampleDirty = false;
  bool _sensorStarted = false;
  DateTime? _lastAccelerometerAt;
  // Arrival of the last sample that reached the roll filter (plausible roll, side known).
  DateTime? _lastRollSampleAt;
  TiltSensorStatus _tiltSensorStatus = TiltSensorStatus.checking;
  DateTime? _lastTickAt;
  bool _wasStabilizing = false;
  bool _wasMovable = false;
  bool _wasDirectDrive = false;
  bool _wasDriveSuppressed = false;

  // Phone orientation: a rotation resets the tilt; the landscape side is read from gravity once.
  Orientation _screenOrientation = Orientation.portrait;
  PhoneOrientation? _landscapeSide;
  // Since when gravity along x has pointed to the other landscape side (a 180 degree flip under way).
  DateTime? _oppositeSideSince;

  // Direct drive in idle: the held button, the chosen speed, and whether a nonzero `drive` is on the wire.
  HoldDirection _driveDirection = HoldDirection.none;
  double _driveSpeedMetersPerSecond = driveDefaultSpeedMetersPerSecond;
  bool _driveLineActive = false;
  double _lastDriveVelocityMetersPerSecond = 0;
  DateTime? _driveStoppedAt;
  Timer? _driveStoppedTimer;
  // After hold_upright / swing_up no drive goes out until the new mode shows up in telemetry.
  DateTime? _driveSuppressedUntil;
  // Id of that hold_upright / swing_up: if the device rejects it, the mode stays and drive is free again.
  int? _modeSwitchCommandId;
  // Last `set_target` this phone put on the wire; shown when the device does not report a target.
  double? _lastSentTargetMeters;
  int? _lastSentTargetId;

  Command? _pendingEmergencyStop;
  int _emergencyAttempts = 0;
  int? _lastEmergencyStopId;
  EmergencyStopState _emergencyState = EmergencyStopState.none;
  CommandFeedback? _feedback;

  LinkKind get linkKind => _linkKind;
  Telemetry? get telemetry => _telemetry;

  /// Target for the twin and the status bar: the one the device reports, or else (team CSV has
  /// no target field) the last `set_target` this phone sent while balancing or with an unknown
  /// mode. Null in idle, where Left / Right / tilt drive the belt and there is no target.
  double? get displayTargetMeters {
    final reported = _telemetry?.targetCartPositionMeters;
    if (reported != null) return reported;
    if (!isLinkConnected || !_hasFreshTelemetry) return null;
    final mode = _telemetry?.mode;
    if (mode != null && mode != PendulumMode.stabilize) return null;
    return _lastSentTargetMeters;
  }

  Ack? get lastAck => _lastAck;
  LinkConnectionState get connectionState => _connectionState;
  bool get tiltEnabled => _tiltEnabled;
  TiltSensorStatus get tiltSensorStatus => _tiltSensorStatus;

  /// Smoothed phone roll relative to the "set level" zero, or null before the first sample.
  double? get tiltRollDegrees => _tiltController.levelRollDegrees;

  /// Target in meters the current phone roll maps to, or null before the first sample.
  double? get tiltTargetMeters => _tiltController.targetMeters;
  HoldDirection get holdDirection => _driveDirection != HoldDirection.none
      ? _driveDirection
      : _holdController.direction;

  /// Velocity of the drive being sent right now (button or tilt), or null when nothing is driving.
  double? get drivingVelocityMetersPerSecond =>
      _driveLineActive ? _lastDriveVelocityMetersPerSecond : null;

  /// True for a few seconds after a drive ended, for the status line.
  bool get driveJustStopped {
    final stoppedAt = _driveStoppedAt;
    return !_driveLineActive &&
        stoppedAt != null &&
        _now().difference(stoppedAt) < driveStoppedMessageDuration;
  }

  bool get _driveSuppressed {
    final until = _driveSuppressedUntil;
    return until != null && _now().isBefore(until);
  }

  /// Speed in m/s of the direct drive in idle (Left / Right and full tilt).
  double get driveSpeedMetersPerSecond => _driveSpeedMetersPerSecond;

  /// Drive speed in m/s the phone roll maps to in idle, or null before the first sample.
  double? get tiltDriveVelocityMetersPerSecond =>
      _tiltController.driveVelocityMetersPerSecond(_driveSpeedMetersPerSecond);

  /// True when Left, Right and tilt drive the belt directly (fresh `idle`) instead of moving
  /// the target: not while balancing, not in swing-up. With an unknown mode they move the target.
  bool get usesDirectDrive => _freshMode == PendulumMode.idle;
  EmergencyStopState get emergencyStopState => _emergencyState;
  CommandFeedback? get feedback => _feedback;
  bool get isLinkConnected =>
      _link?.connectionState == LinkConnectionState.connected;

  /// True only for fresh telemetry (newer than 500 ms) that reports `stabilize`.
  bool get isStabilizing {
    final receivedAt = _telemetryReceivedAt;
    if (_telemetry?.mode != PendulumMode.stabilize || receivedAt == null) {
      return false;
    }
    return _now().difference(receivedAt) <= staleTelemetryAfter;
  }

  /// True when a sample arrived within the last 500 ms (arrival time, not the device clock).
  bool get _hasFreshTelemetry {
    final receivedAt = _telemetryReceivedAt;
    if (_telemetry == null || receivedAt == null) return false;
    return _now().difference(receivedAt) <= staleTelemetryAfter;
  }

  /// Mode of the fresh sample; null when there is none or the device does not report a mode.
  PendulumMode? get _freshMode => _hasFreshTelemetry ? _telemetry?.mode : null;

  /// Left / Right / Center / Tilt mode work in fresh `idle` and `stabilize`; with fresh
  /// telemetry but an unknown mode they are not gated, the firmware decides.
  bool get canMoveCart {
    if (_emergencyNotCleared || !_hasFreshTelemetry) return false;
    // Any reported fault blocks movement, even when the mode is unknown.
    if (_telemetry?.fault != null) return false;
    final mode = _telemetry?.mode;
    return mode == null ||
        mode == PendulumMode.idle ||
        mode == PendulumMode.stabilize;
  }

  /// An emergency stop is pending, acknowledged or gave up, and Stop has not released it yet.
  bool get _emergencyNotCleared =>
      _pendingEmergencyStop != null ||
      _emergencyState != EmergencyStopState.none;

  /// Fault the device reported in fresh telemetry, or null.
  String? get _freshFault => _hasFreshTelemetry ? _telemetry?.fault : null;

  /// True while Hold upright is on (fresh `stabilize` or `swing_up`): pressing it again switches it off.
  bool get isHoldingUpright {
    final mode = _freshMode;
    return mode == PendulumMode.stabilize || mode == PendulumMode.swingUp;
  }

  Future<void> start() {
    if (!_observingLifecycle) {
      _observingLifecycle = true;
      WidgetsBinding.instance.addObserver(this);
    }
    _startSensor();
    return selectLink(_linkKind);
  }

  /// Switches the link. Concurrent calls are serialized: only the last one stays alive.
  Future<void> selectLink(LinkKind kind) async {
    if (_disposed) return;
    final generation = ++_generation;
    _linkKind = kind;
    _telemetry = null;
    _telemetryReceivedAt = null;
    _lastAck = null;
    _abandonPendingEmergencyStop();
    // The emergency stop line stays (it matches the banner); any other line belongs to the old link.
    if (_feedback?.label == emergencyStopLabel) {
      _feedbackTimer?.cancel();
      _feedbackTimer = null;
      _confirmationTimer?.cancel();
      _confirmationTimer = null;
    } else {
      _clearFeedback();
    }
    _releaseInputs();
    _wasStabilizing = false;
    _wasMovable = false;
    _wasDirectDrive = false;
    _tiltAutoOnArmed = true;
    notifyListeners();

    await _detachLink();
    if (_disposed || generation != _generation) return;

    final link = linkFactory(kind);
    _link = link;
    _clearSentTarget();
    _connectionState = link.connectionState;
    _telemetrySubscription = link.telemetry.listen(_handleTelemetry);
    _ackSubscription = link.acks.listen(_handleAck);
    _stateSubscription = link.connectionStates.listen(_handleConnectionState);
    _targetTimer = Timer.periodic(setTargetInterval, (_) => _targetTick());
    notifyListeners();
    await link.connect();
  }

  /// An emergency stop belongs to the link it was raised on: it is never replayed on another
  /// link, where a confirmation would say nothing about the device that needed it. A still
  /// undelivered one counts as failed, so the banner asks to stop the device physically.
  void _abandonPendingEmergencyStop() {
    _emergencyAttempts = 0;
    final pending = _pendingEmergencyStop;
    if (pending == null) return;
    _pendingEmergencyStop = null;
    _emergencyTimer?.cancel();
    _emergencyTimer = null;
    _emergencyState = EmergencyStopState.failed;
    final feedback = _feedback;
    if (feedback != null && feedback.id == pending.id) {
      _feedback = feedback.copyWith(status: CommandFeedbackStatus.unconfirmed);
    }
  }

  void swingUp() {
    final reason = blockedReason(ControlAction.swingUp);
    if (reason != null) {
      reportBlocked('Swing-up', reason);
      return;
    }
    final command = Command.swingUp(_idGenerator.next());
    _endDriveForModeSwitch(command.id);
    _sendLabeledCommand(command, 'Swing-up');
  }

  /// Before a command that leaves idle: no drive may go out any more, even though telemetry
  /// still says idle for a few ticks. A running drive gets one `drive 0`.
  void _endDriveForModeSwitch(int commandId) {
    _driveDirection = HoldDirection.none;
    _stopDrive();
    _driveSuppressedUntil = _now().add(driveSuppressionAfterModeSwitch);
    _modeSwitchCommandId = commandId;
  }

  /// Toggle: switches holding off with `idle` while it is on, otherwise sends `hold_upright`.
  void holdUpright() {
    final reason = blockedReason(ControlAction.holdUpright);
    if (reason != null) {
      reportBlocked('Hold upright', reason);
      return;
    }
    if (isHoldingUpright) {
      _releaseInputs();
      _tiltAutoOnArmed = false;
      _sendLabeledCommand(
        Command.idle(_idGenerator.next()),
        'Hold upright off',
      );
    } else {
      // Balancing starts: the belt must not keep being driven.
      final command = Command.holdUpright(_idGenerator.next());
      _endDriveForModeSwitch(command.id);
      _sendLabeledCommand(command, 'Hold upright');
    }
  }

  String? _cartMoveBlockedReason() {
    if (canMoveCart) return null;
    if (_emergencyNotCleared) return 'Press Stop first';
    final fault = _freshFault;
    if (fault != null) return 'Fault: $fault — press Stop';
    switch (_freshMode) {
      case PendulumMode.swingUp:
        return 'Swing-up in progress';
      case PendulumMode.fault:
      case PendulumMode.emergencyStop:
        return 'Press Stop first';
      default:
        return 'Rod must be upright first';
    }
  }

  /// Reason why [action] cannot run now, or null when it can.
  String? blockedReason(ControlAction action) {
    if (!isLinkConnected) return 'Not connected';
    if (_pendingEmergencyStop != null) {
      return 'Sending emergency stop, please wait';
    }
    switch (action) {
      case ControlAction.stop:
        return null;
      case ControlAction.swingUp:
        // Swing-up drives the motor hard: not before Stop has released an e-stop or a fault.
        // Fresh telemetry is not required, so firmware without a mode still works.
        return _stoppedStateBlockedReason();
      case ControlAction.holdUpright:
        // Hold upright may send `idle`, which would release an emergency stop: never guess.
        if (_emergencyNotCleared) return 'Press Stop first';
        if (!_hasFreshTelemetry) return 'No telemetry';
        return _stoppedStateBlockedReason();
      case ControlAction.holdMove:
        if (_tiltEnabled) return 'Gyro is on';
        if (usesDirectDrive && _driveSuppressed) {
          return 'Switching mode, please wait';
        }
        return _cartMoveBlockedReason();
      case ControlAction.centerTarget:
        return _cartMoveBlockedReason();
      case ControlAction.tilt:
        if (_tiltEnabled) return null;
        if (_emergencyState == EmergencyStopState.failed) {
          return 'Press Stop first';
        }
        if (_tiltSensorStatus != TiltSensorStatus.available) {
          return 'Gyro not available';
        }
        return _cartMoveBlockedReason();
      case ControlAction.setLevel:
        if (_tiltSensorStatus != TiltSensorStatus.available) {
          return 'Gyro not available';
        }
        return null;
    }
  }

  /// Reason for an e-stop that Stop has not released, a fresh fault, or a fresh
  /// `emergency_stop` / `fault` mode; null otherwise.
  String? _stoppedStateBlockedReason() {
    if (_emergencyNotCleared) return 'Press Stop first';
    final fault = _freshFault;
    if (fault != null) return 'Fault: $fault — press Stop';
    final mode = _freshMode;
    if (mode == PendulumMode.emergencyStop || mode == PendulumMode.fault) {
      return 'Press Stop first';
    }
    return null;
  }

  /// Shows why a disabled button did nothing, in the status line for a few seconds.
  void reportBlocked(String label, String reason) {
    if (_disposed) return;
    // A pending e-stop, or its line while still awaiting the ack, is never replaced by a blocked tap.
    final isEmergencyStopAwaitingAck =
        _feedback?.label == emergencyStopLabel &&
        _feedback?.status == CommandFeedbackStatus.sent;
    if (_pendingEmergencyStop != null || isEmergencyStopAwaitingAck) {
      return;
    }
    _feedback = CommandFeedback(
      label: label,
      status: CommandFeedbackStatus.blocked,
      message: reason,
    );
    _feedbackTimer?.cancel();
    _feedbackTimer = Timer(blockedMessageDuration, () {
      if (_feedback?.status == CommandFeedbackStatus.blocked) {
        _feedback = null;
        if (!_disposed) notifyListeners();
      }
    });
    notifyListeners();
  }

  /// Sets target 0. With the gyro on, it switches the gyro off first (and it stays off).
  void centerTarget() {
    if (!canMoveCart) return;
    // A held Left / Right drive must not race the move to the center.
    _driveDirection = HoldDirection.none;
    _stopDrive();
    final wasTilting = _tiltEnabled;
    if (wasTilting) {
      _userSwitchedTiltOff = true;
      _setTiltEnabled(false);
    }
    _holdController.setTarget(0);
    _sendLabeledCommand(
      Command.setTarget(_idGenerator.next(), 0),
      wasTilting ? 'Center, gyro off' : 'Center',
    );
  }

  /// `idle`. Ignored while an emergency stop is still waiting to be delivered.
  void stop() {
    _releaseInputs();
    // After Stop the gyro waits for Activate gyro (or a new balancing stint).
    _tiltAutoOnArmed = false;
    if (_pendingEmergencyStop != null) return;
    _emergencyState = EmergencyStopState.none;
    _sendLabeledCommand(Command.idle(_idGenerator.next()), 'Stop');
    notifyListeners();
  }

  /// Queues `emergency_stop` and keeps sending it until acked, also across reconnects.
  void emergencyStop() {
    // The e-stop goes out first; a drive 0 right after it only makes sure the drive is not left running.
    final hadDriveLine = _driveLineActive;
    _driveLineActive = false;
    _releaseInputs();
    _tiltAutoOnArmed = false;
    final command = Command.emergencyStop(_idGenerator.next());
    _pendingEmergencyStop = command;
    _lastEmergencyStopId = command.id;
    _setFeedback(
      CommandFeedback(
        label: emergencyStopLabel,
        status: CommandFeedbackStatus.sent,
        id: command.id,
      ),
    );
    _emergencyAttempts = 0;
    _emergencyState = EmergencyStopState.pending;
    _emergencyTimer?.cancel();
    _emergencyTimer = Timer.periodic(
      emergencyRetryInterval,
      (_) => _attemptEmergencyStop(),
    );
    _attemptEmergencyStop();
    if (hadDriveLine) _link?.send(Command.drive(_idGenerator.next(), 0));
    notifyListeners();
  }

  void startHold(HoldDirection direction) {
    if (_tiltEnabled || !isLinkConnected || !canMoveCart) return;
    if (usesDirectDrive) {
      if (_driveSuppressed) {
        reportBlocked(
          direction == HoldDirection.left ? 'Left' : 'Right',
          'Switching mode, please wait',
        );
        return;
      }
      _driveDirection = direction;
      _lastTickAt = _now();
      notifyListeners();
      return;
    }
    // Idle jog (and an unknown mode) starts from the measured cart position; stabilize continues
    // from the target: the reported one, or (team CSV) the one this phone sent and shows.
    final telemetry = _telemetry;
    final startTarget = telemetry?.mode == PendulumMode.stabilize
        ? (displayTargetMeters ?? telemetry?.cartPositionMeters)
        : telemetry?.cartPositionMeters;
    _holdController.startHold(direction, startTarget ?? 0);
    _lastTickAt = _now();
    notifyListeners();
  }

  void stopHold() {
    final wasDriving = _driveDirection != HoldDirection.none;
    _driveDirection = HoldDirection.none;
    _stopDrive();
    if (wasDriving) {
      notifyListeners();
      return;
    }
    if (!_holdController.isHolding) return;
    _holdController.stopHold();
    notifyListeners();
  }

  /// Picks the drive speed; only the listed speeds are accepted.
  void setDriveSpeed(double metersPerSecond) {
    if (!driveSpeedChoicesMetersPerSecond.contains(metersPerSecond)) return;
    if (_driveSpeedMetersPerSecond == metersPerSecond) return;
    _driveSpeedMetersPerSecond = metersPerSecond;
    notifyListeners();
  }

  /// Called when the screen rotates: the tilt filter and the "set level" zero start over and the
  /// target glides again, so the rotation never makes the cart jump.
  void setScreenOrientation(Orientation orientation) {
    if (orientation == _screenOrientation) return;
    _screenOrientation = orientation;
    _landscapeSide = null;
    _oppositeSideSince = null;
    _restartTilt();
  }

  /// Tilt starts over: filter and zero cleared, the target glides from the cart, a tilt drive stops.
  void _restartTilt() {
    _tiltController.reset();
    _tiltSampleDirty = true;
    if (_tiltEnabled) {
      _tiltRamping = true;
      _holdController.setTarget(_telemetry?.cartPositionMeters ?? 0);
    }
    _stopDrive();
  }

  /// Follows the landscape side from gravity along x; a flip to the other side counts only after
  /// it has lasted [landscapeFlipConfirmAfter]. Returns true while a flip is pending: the roll
  /// would have the wrong sign, so such samples are skipped and the drive stays stopped.
  bool _updateLandscapeSide(double accelerationX, DateTime current) {
    final candidate = landscapeSideFromAccelerationX(accelerationX);
    final side = _landscapeSide;
    if (side == null) {
      _landscapeSide = candidate;
      return false;
    }
    if (candidate == null || candidate == side) {
      _oppositeSideSince = null;
      return false;
    }
    final since = _oppositeSideSince ?? current;
    _oppositeSideSince = since;
    if (current.difference(since) >= landscapeFlipConfirmAfter) {
      _landscapeSide = candidate;
      _oppositeSideSince = null;
      _restartTilt();
      return false;
    }
    _stopDrive();
    return true;
  }

  PhoneOrientation? get _phoneOrientation =>
      _screenOrientation == Orientation.portrait
      ? PhoneOrientation.portrait
      : _landscapeSide;

  void toggleTilt() => setTiltControl(!_tiltEnabled);

  /// Switches gyro (tilt) control on or off; a blocked switch-on is explained in the status line.
  void setTiltControl(bool enabled) {
    if (!enabled) {
      if (!_tiltEnabled) return;
      _userSwitchedTiltOff = true;
      _setTiltEnabled(false);
      return;
    }
    if (_tiltEnabled) return;
    final reason = blockedReason(ControlAction.tilt);
    if (reason != null) {
      reportBlocked('Gyro', reason);
      return;
    }
    _userSwitchedTiltOff = false;
    _setTiltEnabled(true);
  }

  /// Takes the current phone roll as level; with tilt on, the target ramps to the new zero.
  void setLevel() {
    final reason = blockedReason(ControlAction.setLevel);
    if (reason != null) {
      reportBlocked('Set level', reason);
      return;
    }
    if (!_tiltController.setLevel()) return;
    if (_tiltEnabled) _tiltRamping = true;
    notifyListeners();
  }

  @override
  void didChangeAppLifecycleState(AppLifecycleState state) {
    _appResumed = state == AppLifecycleState.resumed;
    if (!_appResumed) {
      // Tilt stays off after coming back: the phone may now be held at any roll.
      _releaseInputs(
        tiltReleasedReason: 'app in background',
        rearmTiltAutoOn: false,
      );
      _tiltAutoOnArmed = false;
    } else {
      _autoEnableTilt();
    }
  }

  void _handleTelemetry(Telemetry telemetry) {
    // The last known mode, fresh or not: an idle sample that arrives just after the previous
    // stabilize sample went stale must still count as "balancing ended".
    final previousMode = _telemetry?.mode;
    _telemetry = telemetry;
    _telemetryReceivedAt = _now();
    final mode = telemetry.mode;
    // Out of balancing a sent target is over; a new stabilize stint starts without one.
    if (mode != null && mode != PendulumMode.stabilize) _clearSentTarget();
    // Balancing ended without this phone (PC GUI Stop, firmware drop to idle): tilt must not
    // turn into a direct belt drive and re-energise the motor someone just stopped.
    if (previousMode == PendulumMode.stabilize &&
        mode == PendulumMode.idle &&
        _tiltEnabled) {
      _releaseInputs(
        tiltReleasedReason: 'balancing ended',
        rearmTiltAutoOn: false,
      );
    }
    // The device itself reports the emergency stop: that confirms one that got no ack.
    if (mode == PendulumMode.emergencyStop &&
        (_emergencyState == EmergencyStopState.pending ||
            _emergencyState == EmergencyStopState.failed)) {
      _confirmEmergencyStopFromTelemetry();
    }
    if (mode != null &&
        mode != PendulumMode.stabilize &&
        mode != PendulumMode.idle) {
      _releaseInputs(
        tiltReleasedReason: 'mode changed',
        rearmTiltAutoOn: false,
      );
      _tiltAutoOnArmed = false;
    }
    // A reported fault stops the gyro at once, before a fault-free sample can hide it from the tick.
    if (telemetry.fault != null) {
      _releaseInputs(tiltReleasedReason: 'fault', rearmTiltAutoOn: false);
      _tiltAutoOnArmed = false;
    }
    if (mode != null && mode != PendulumMode.idle) _driveSuppressedUntil = null;
    // Balancing (or any other mode) starts: the belt must not keep being driven.
    if (!usesDirectDrive &&
        (_driveDirection != HoldDirection.none || _driveLineActive)) {
      _driveDirection = HoldDirection.none;
      _stopDrive();
    }
    // A new balancing stint turns the gyro on again, like the app start does; leaving balancing
    // takes that back, so a stint that never got the gyro cannot switch it on in idle.
    if (mode == PendulumMode.stabilize &&
        previousMode != PendulumMode.stabilize &&
        !_tiltEnabled) {
      _tiltAutoOnArmed = true;
    } else if (previousMode == PendulumMode.stabilize &&
        mode != null &&
        mode != PendulumMode.stabilize) {
      _tiltAutoOnArmed = false;
    }
    _autoEnableTilt();
    notifyListeners();
  }

  void _confirmEmergencyStopFromTelemetry() {
    _pendingEmergencyStop = null;
    _emergencyTimer?.cancel();
    _emergencyTimer = null;
    _emergencyState = EmergencyStopState.acknowledged;
    final feedback = _feedback;
    if (feedback != null &&
        feedback.label == emergencyStopLabel &&
        feedback.id == _lastEmergencyStopId &&
        (feedback.status == CommandFeedbackStatus.sent ||
            feedback.status == CommandFeedbackStatus.unconfirmed)) {
      _feedback = feedback.copyWith(status: CommandFeedbackStatus.accepted);
    }
  }

  void _handleAck(Ack ack) {
    _lastAck = ack;
    // The device turned down hold_upright / swing_up: it stays in its mode, so Left / Right / tilt
    // must not wait for a mode change that will not come.
    if (ack.id == _modeSwitchCommandId) {
      _modeSwitchCommandId = null;
      if (!ack.accepted) _driveSuppressedUntil = null;
    }
    // The device kept its old target: the turned-down one must not be shown.
    if (!ack.accepted && ack.id == _lastSentTargetId) _clearSentTarget();
    final feedback = _feedback;
    if (feedback != null &&
        feedback.id == ack.id &&
        (feedback.status == CommandFeedbackStatus.sent ||
            (feedback.status == CommandFeedbackStatus.unconfirmed &&
                feedback.label != emergencyStopLabel))) {
      _feedback = feedback.copyWith(
        status: ack.accepted
            ? CommandFeedbackStatus.accepted
            : CommandFeedbackStatus.rejected,
        message: ack.reason,
      );
    }
    // A late accepting ack after the e-stop gave up still confirms it; a rejection does not.
    if (_emergencyState == EmergencyStopState.failed &&
        ack.id == _lastEmergencyStopId) {
      if (ack.accepted) _emergencyState = EmergencyStopState.acknowledged;
      if (_feedback?.id == ack.id) {
        _feedback = _feedback?.copyWith(
          status: ack.accepted
              ? CommandFeedbackStatus.accepted
              : CommandFeedbackStatus.rejected,
          message: ack.reason,
        );
      }
    }
    final pending = _pendingEmergencyStop;
    if (pending != null && ack.id == pending.id) {
      _pendingEmergencyStop = null;
      _emergencyTimer?.cancel();
      _emergencyTimer = null;
      // A rejected e-stop is not a stopped device: show the "stop it physically" banner at once.
      _emergencyState = ack.accepted
          ? EmergencyStopState.acknowledged
          : EmergencyStopState.failed;
    }
    notifyListeners();
  }

  void _handleConnectionState(LinkConnectionState state) {
    _connectionState = state;
    if (state == LinkConnectionState.connected) {
      _attemptEmergencyStop();
    } else {
      // Only a gyro that was on comes back on with the link; after Stop it stays off.
      _releaseInputs(tiltReleasedReason: 'connection lost');
      _clearSentTarget();
    }
    notifyListeners();
  }

  /// True when the last accelerometer event is newer than [sensorStallAfter].
  bool get _isSensorFresh {
    final last = _lastAccelerometerAt;
    return last != null && _now().difference(last) <= sensorStallAfter;
  }

  /// Turns the gyro on once it can run (idle or balancing) after the app start, a new link, a
  /// reconnect or the start of balancing, unless the user switched it off. After Stop, an
  /// emergency stop or a drop out of balancing it stays off until switched on again.
  void _autoEnableTilt() {
    if (!_tiltAutoOnArmed || _tiltEnabled || _userSwitchedTiltOff) return;
    if (!_appResumed || !_isSensorFresh) return;
    if (blockedReason(ControlAction.tilt) != null) return;
    // hold_upright was just sent: the roll must not drive the belt before the mode changes.
    if (usesDirectDrive && _driveSuppressed) return;
    // A held Left / Right keeps the buttons; the gyro waits until it is let go.
    if (_driveDirection != HoldDirection.none || _holdController.isHolding) {
      return;
    }
    // Only from a level phone: a tilted one would move the cart the moment it turns on. The
    // roll must be current: samples the filter skips (phone on its side, a flip under way)
    // leave an old value behind.
    final roll = _tiltController.levelRollDegrees;
    if (roll == null || roll.abs() > tiltDeadZoneDegrees) return;
    final rollAt = _lastRollSampleAt;
    if (rollAt == null ||
        _now().difference(rollAt) > sensorStallAfter ||
        _oppositeSideSince != null) {
      return;
    }
    _tiltAutoOnArmed = false;
    _setTiltEnabled(true);
  }

  void _attemptEmergencyStop() {
    final command = _pendingEmergencyStop;
    if (command == null || !isLinkConnected) return;
    if (_emergencyAttempts >= emergencyMaxAttempts) {
      _pendingEmergencyStop = null;
      _emergencyTimer?.cancel();
      _emergencyTimer = null;
      _emergencyState = EmergencyStopState.failed;
      if (_feedback?.id == command.id) {
        _feedback = _feedback?.copyWith(
          status: CommandFeedbackStatus.unconfirmed,
        );
      }
      notifyListeners();
      return;
    }
    _emergencyAttempts++;
    _link?.send(command);
    _noteSentTarget(command);
  }

  /// Sends a button command and records it for the status line.
  void _sendLabeledCommand(Command command, String label) {
    if (_pendingEmergencyStop != null) {
      reportBlocked(label, 'Sending emergency stop, please wait');
      return;
    }
    if (!isLinkConnected) {
      reportBlocked(label, 'Not connected');
      return;
    }
    _setFeedback(
      CommandFeedback(
        label: label,
        status: CommandFeedbackStatus.sent,
        id: command.id,
      ),
    );
    _link?.send(command);
    _noteSentTarget(command);
    // Firmware without acks never answers: after a second the line says so.
    _confirmationTimer = Timer(commandConfirmationTimeout, () {
      final current = _feedback;
      if (current?.id == command.id &&
          current?.status == CommandFeedbackStatus.sent) {
        _feedback = current?.copyWith(
          status: CommandFeedbackStatus.unconfirmed,
        );
        if (!_disposed) notifyListeners();
      }
    });
    notifyListeners();
  }

  void _setFeedback(CommandFeedback feedback) {
    _feedbackTimer?.cancel();
    _feedbackTimer = null;
    _confirmationTimer?.cancel();
    _confirmationTimer = null;
    _feedback = feedback;
  }

  void _clearFeedback() {
    _feedbackTimer?.cancel();
    _feedbackTimer = null;
    _confirmationTimer?.cancel();
    _confirmationTimer = null;
    _feedback = null;
  }

  void _sendUserCommand(Command command) {
    if (_pendingEmergencyStop != null || !command.hasSendableTarget) return;
    _link?.send(command);
    _noteSentTarget(command);
  }

  /// Keeps the shown target in step with what this phone sent: a `set_target` becomes the target,
  /// a command that leaves the current motion (Stop, e-stop, a new balancing stint) ends it. This
  /// also covers firmware that never reports a mode.
  void _noteSentTarget(Command command) {
    if (_link == null) return;
    switch (command.kind) {
      case CommandKind.setTarget:
        _lastSentTargetMeters = command.targetCartPositionMeters;
        _lastSentTargetId = command.id;
      case CommandKind.idle:
      case CommandKind.emergencyStop:
      case CommandKind.holdUpright:
      case CommandKind.swingUp:
        _clearSentTarget();
      case CommandKind.drive:
        break;
    }
  }

  void _clearSentTarget() {
    _lastSentTargetMeters = null;
    _lastSentTargetId = null;
  }

  /// Stops hold, drive and tilt; a non-null [tiltReleasedReason] explains the release and, unless
  /// [rearmTiltAutoOn] is false, re-arms auto-on. A running drive gets one `drive 0`.
  void _releaseInputs({
    String? tiltReleasedReason,
    bool rearmTiltAutoOn = true,
  }) {
    final wasHolding =
        _holdController.isHolding || _driveDirection != HoldDirection.none;
    _holdController.stopHold();
    _driveDirection = HoldDirection.none;
    final wasTilting = _tiltEnabled;
    _setTiltEnabled(false);
    _stopDrive();
    if (wasTilting && tiltReleasedReason != null) {
      if (rearmTiltAutoOn) _tiltAutoOnArmed = true;
      reportBlocked('Gyro', 'Gyro released: $tiltReleasedReason');
    }
    if (wasHolding && !wasTilting && !_disposed) notifyListeners();
  }

  /// Sends one `drive 0` if a nonzero drive is on the wire, then stops sending. Safe at any time:
  /// it also goes out while an emergency stop is pending, since it only makes the cart stop.
  void _stopDrive() {
    if (!_driveLineActive) return;
    _driveLineActive = false;
    _driveStoppedAt = _now();
    _driveStoppedTimer?.cancel();
    _driveStoppedTimer = Timer(driveStoppedMessageDuration, () {
      if (!_disposed) notifyListeners();
    });
    _link?.send(Command.drive(_idGenerator.next(), 0));
    if (!_disposed) notifyListeners();
  }

  /// Sends the velocity for this tick: nonzero values every tick, a zero once after a nonzero one.
  void _sendDrive(double velocityMetersPerSecond) {
    if (velocityMetersPerSecond == 0) {
      _stopDrive();
      return;
    }
    final changed =
        !_driveLineActive ||
        _lastDriveVelocityMetersPerSecond != velocityMetersPerSecond;
    _driveLineActive = true;
    _lastDriveVelocityMetersPerSecond = velocityMetersPerSecond;
    _sendUserCommand(
      Command.drive(_idGenerator.next(), velocityMetersPerSecond),
    );
    if (changed && !_disposed) notifyListeners();
  }

  void _startSensor() {
    if (_sensorStarted) return;
    _sensorStarted = true;
    if (!useAccelerometer) {
      _tiltSensorStatus = TiltSensorStatus.unavailable;
      return;
    }
    // No event within the timeout means there is no accelerometer (web, desktop, emulator).
    _sensorDetectionTimer = Timer(sensorDetectionTimeout, () {
      if (_tiltSensorStatus != TiltSensorStatus.checking) return;
      _tiltSensorStatus = TiltSensorStatus.unavailable;
      if (!_disposed) notifyListeners();
    });
    try {
      _accelerometerSubscription = accelerometerStreamFactory().listen(
        _handleAccelerometer,
        onError: (Object _) => _markSensorUnavailable(),
        onDone: _markSensorUnavailable,
      );
    } catch (_) {
      _markSensorUnavailable();
    }
  }

  void _markSensorUnavailable() {
    _sensorDetectionTimer?.cancel();
    _sensorDetectionTimer = null;
    _tiltSensorStatus = TiltSensorStatus.unavailable;
    _releaseTiltForStalledSensor();
    if (!_disposed) notifyListeners();
  }

  /// Releases tilt (not a user switch-off) and re-arms auto-on for when the sensor is back.
  void _releaseTiltForStalledSensor() {
    if (!_tiltEnabled) return;
    _setTiltEnabled(false);
    _tiltAutoOnArmed = true;
    reportBlocked('Gyro', 'Gyro sensor stalled');
  }

  /// No accelerometer event for [sensorStallAfter]: release tilt and mark the sensor unavailable.
  void _checkSensorStall(DateTime current) {
    if (_tiltSensorStatus != TiltSensorStatus.available) return;
    final last = _lastAccelerometerAt;
    if (last == null || current.difference(last) <= sensorStallAfter) return;
    _tiltSensorStatus = TiltSensorStatus.unavailable;
    _releaseTiltForStalledSensor();
    notifyListeners();
  }

  /// Runs at 20 Hz: sends `set_target` while a button is held or tilt mode is on.
  void _targetTick() {
    final current = _now();
    final previous = _lastTickAt;
    _lastTickAt = current;
    final elapsedSeconds = previous == null
        ? 0.0
        : (current.difference(previous).inMicroseconds / 1e6).clamp(
            0.0,
            _maxTickSeconds,
          );

    _checkSensorStall(current);
    final stabilizing = isStabilizing;
    final movable = canMoveCart;
    // The drive suppression ends by time: the greyed Left / Right buttons must come back.
    final suppressed = _driveSuppressed;
    if (stabilizing != _wasStabilizing ||
        movable != _wasMovable ||
        suppressed != _wasDriveSuppressed) {
      _wasStabilizing = stabilizing;
      _wasMovable = movable;
      _wasDriveSuppressed = suppressed;
      notifyListeners();
    }
    if (_tiltSampleDirty) {
      _tiltSampleDirty = false;
      notifyListeners();
    }
    if (!isLinkConnected || !movable) {
      if (_holdController.isHolding ||
          _tiltEnabled ||
          _driveDirection != HoldDirection.none ||
          _driveLineActive) {
        final linkLost = !isLinkConnected || !_hasFreshTelemetry;
        _releaseInputs(
          tiltReleasedReason: !isLinkConnected
              ? 'not connected'
              : (!_hasFreshTelemetry ? 'telemetry stale' : 'mode changed'),
          // A lost link turns the gyro on again once it is back; a stop or fault does not.
          rearmTiltAutoOn: linkLost,
        );
      }
      // A fault or an unreleased emergency stop (link fine, cart not movable) keeps it off.
      if (isLinkConnected && _hasFreshTelemetry) _tiltAutoOnArmed = false;
      return;
    }
    final directDrive = usesDirectDrive;
    if (directDrive != _wasDirectDrive) {
      _wasDirectDrive = directDrive;
      _handleDriveModeChange(directDrive);
    }
    if (directDrive) {
      _driveTick();
      return;
    }
    if (_holdController.isHolding) {
      final target = _holdController.advance(elapsedSeconds);
      _sendUserCommand(Command.setTarget(_idGenerator.next(), target));
    } else if (_tiltEnabled) {
      final desiredTarget = _tiltController.targetMeters;
      if (desiredTarget == null) return;
      var target = desiredTarget;
      if (_tiltRamping) {
        // After switch-on or a new level the target glides, it never jumps.
        target = moveTowardTarget(
          _holdController.targetMeters,
          desiredTarget,
          holdTargetSpeedMetersPerSecond * elapsedSeconds,
        );
        if (target == desiredTarget) _tiltRamping = false;
      }
      _holdController.setTarget(target);
      _sendUserCommand(Command.setTarget(_idGenerator.next(), target));
    }
  }

  /// Leaving idle ends the drive; tilt then glides from the cart, in either direction, never jumps.
  void _handleDriveModeChange(bool directDrive) {
    // A target hold (from stabilize) must not stay "held" in a mode that no longer uses it.
    _holdController.stopHold();
    if (!directDrive) {
      _driveDirection = HoldDirection.none;
      _stopDrive();
    }
    if (_tiltEnabled) {
      _tiltRamping = true;
      _holdController.setTarget(_telemetry?.cartPositionMeters ?? 0);
    }
    notifyListeners();
  }

  /// Direct drive in idle: the held button or the phone roll gives a velocity, faded near the rail ends.
  void _driveTick() {
    // A landscape flip is being confirmed, or hold_upright / swing_up was just sent: no drive.
    if (_oppositeSideSince != null || _driveSuppressed) return;
    double? velocity;
    if (_driveDirection != HoldDirection.none) {
      velocity = _driveDirection.sign * _driveSpeedMetersPerSecond;
    } else if (_tiltEnabled) {
      velocity = tiltDriveVelocityMetersPerSecond;
    }
    if (velocity == null) return;
    final position = _telemetry?.cartPositionMeters ?? 0;
    _sendDrive(driveVelocityWithEndFade(velocity, position));
  }

  void _setTiltEnabled(bool enabled) {
    if (_tiltEnabled == enabled) return;
    _tiltEnabled = enabled;
    _tiltRamping = enabled;
    if (!enabled) _stopDrive();
    if (enabled) {
      // On is on: a later stint or reconnect must not re-enable it after Stop switched it off.
      _tiltAutoOnArmed = false;
      // The gyro replaces the buttons: no button drive or hold may outlive them.
      _driveDirection = HoldDirection.none;
      // Start from where the cart is, so switching tilt on does not make the cart jump.
      _holdController.stopHold();
      _holdController.setTarget(_telemetry?.cartPositionMeters ?? 0);
    }
    if (!_disposed) notifyListeners();
  }

  void _handleAccelerometer(AccelerometerEvent event) {
    // A broken sample must not poison the roll filter (and so the target).
    if (!event.x.isFinite || !event.y.isFinite || !event.z.isFinite) return;
    final current = _now();
    final previous = _lastAccelerometerAt;
    _lastAccelerometerAt = current;
    final flipPending =
        _screenOrientation == Orientation.landscape &&
        _updateLandscapeSide(event.x, current);
    final orientation = flipPending ? null : _phoneOrientation;
    // Landscape side not known yet (phone too flat): the sensor works, but no roll sample yet.
    final rollDegrees = orientation == null
        ? null
        : rollDegreesForOrientation(
            accelerationX: event.x,
            accelerationY: event.y,
            accelerationZ: event.z,
            orientation: orientation,
          );
    // A roll this large means the phone is held in another orientation than the screen shows
    // (the screen rotates a moment after the phone): such a sample must not move the cart.
    if (rollDegrees != null && rollDegrees.abs() <= maxPlausibleRollDegrees) {
      _lastRollSampleAt = current;
      if (previous != null && current.difference(previous) > sensorStallAfter) {
        // After a gap the old filter value is stale: start over and glide, never jump.
        _tiltController.resetFilter(rollDegrees);
        if (_tiltEnabled) {
          _tiltRamping = true;
          _holdController.setTarget(_telemetry?.cartPositionMeters ?? 0);
        }
      } else {
        _tiltController.addSample(
          rollDegrees,
          previous == null
              ? 0.0
              : current.difference(previous).inMicroseconds / 1e6,
        );
      }
      _tiltSampleDirty = true;
    }
    if (_tiltSensorStatus != TiltSensorStatus.available) {
      _sensorDetectionTimer?.cancel();
      _sensorDetectionTimer = null;
      _tiltSensorStatus = TiltSensorStatus.available;
      _autoEnableTilt();
      notifyListeners();
    }
  }

  /// Detaches the current link synchronously (fields are cleared before the first await).
  Future<void> _detachLink() async {
    _targetTimer?.cancel();
    _targetTimer = null;
    final subscriptions = [
      _telemetrySubscription,
      _ackSubscription,
      _stateSubscription,
    ];
    final link = _link;
    _telemetrySubscription = null;
    _ackSubscription = null;
    _stateSubscription = null;
    _link = null;
    for (final subscription in subscriptions) {
      // Not awaited: cancelling a listener must not block the switch.
      unawaited(subscription?.cancel() ?? Future<void>.value());
    }
    // Not awaited either: closing a dead socket can take seconds, and nothing listens any more.
    if (link != null) {
      unawaited(
        Future<void>.sync(link.dispose).catchError((Object error) {
          debugPrint('Closing the old link failed: $error');
        }),
      );
    }
  }

  @override
  void dispose() {
    _disposed = true;
    _generation++;
    if (_observingLifecycle) WidgetsBinding.instance.removeObserver(this);
    _targetTimer?.cancel();
    _emergencyTimer?.cancel();
    _feedbackTimer?.cancel();
    _confirmationTimer?.cancel();
    _sensorDetectionTimer?.cancel();
    _driveStoppedTimer?.cancel();
    _accelerometerSubscription?.cancel();
    _telemetrySubscription?.cancel();
    _ackSubscription?.cancel();
    _stateSubscription?.cancel();
    _link?.dispose();
    super.dispose();
  }
}
