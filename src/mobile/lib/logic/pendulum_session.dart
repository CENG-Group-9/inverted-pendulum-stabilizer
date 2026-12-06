import 'dart:async';

import 'package:flutter/widgets.dart';
import 'package:sensors_plus/sensors_plus.dart';

import 'target_logic.dart';
import '../communication/pendulum_link.dart';
import '../simulation/simulated_link.dart';
import '../communication/web_socket_link.dart';
import '../communication/protocol.dart';
import 'command_feedback.dart';

enum LinkKind { simulation, esp32 }

/// Whether the phone delivers accelerometer events (checked once after start).
enum TiltSensorStatus { checking, available, unavailable }

/// Delivery state of the last reset (`R`): it counts as done once telemetry shows idle.
enum ResetState { none, pending, failed }

/// Button actions that can be blocked, for the "why is it disabled" message.
enum ControlAction {
  start,
  reset,
  selectController,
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
///
/// The device sends no acks: a command counts as confirmed when the telemetry shows its effect
/// (state, method or target).
class PendulumSession extends ChangeNotifier with WidgetsBindingObserver {
  PendulumSession({
    this.linkFactory = createDefaultLink,
    this.useAccelerometer = true,
    this.accelerometerStreamFactory = createDefaultAccelerometerStream,
    DateTime Function()? now,
  }) : _now = now ?? DateTime.now;

  static const double _maxTickSeconds = 0.2;
  static const Duration staleTelemetryAfter = Duration(milliseconds: 500);
  static const Duration resetRetryInterval = Duration(milliseconds: 200);
  static const int resetMaxAttempts = 10;
  static const Duration commandConfirmationTimeout = Duration(seconds: 1);
  static const Duration blockedMessageDuration = Duration(seconds: 4);
  static const Duration sensorDetectionTimeout = Duration(seconds: 1);
  static const Duration sensorStallAfter = Duration(milliseconds: 400);
  static const double maxPlausibleRollDegrees = 70;
  static const Duration landscapeFlipConfirmAfter = Duration(milliseconds: 300);

  /// A target in telemetry this close to the sent one confirms Center.
  static const double _targetMatchMeters = 0.0005;

  final LinkFactory linkFactory;
  final bool useAccelerometer;
  final AccelerometerStreamFactory accelerometerStreamFactory;
  final DateTime Function() _now;
  final HoldTargetController _holdController = HoldTargetController();
  final TiltController _tiltController = TiltController();

  PendulumLink? _link;
  LinkKind _linkKind = LinkKind.simulation;
  StreamSubscription<Telemetry>? _telemetrySubscription;
  StreamSubscription<LinkConnectionState>? _stateSubscription;
  StreamSubscription<AccelerometerEvent>? _accelerometerSubscription;
  Timer? _targetTimer;
  Timer? _resetTimer;
  Timer? _feedbackTimer;
  Timer? _confirmationTimer;
  Timer? _sensorDetectionTimer;

  int _generation = 0;
  bool _disposed = false;
  bool _observingLifecycle = false;
  bool _appResumed = true;

  Telemetry? _telemetry;
  DateTime? _telemetryReceivedAt;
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
  bool _wasMovable = false;

  // Phone orientation: a rotation resets the tilt; the landscape side is read from gravity once.
  Orientation _screenOrientation = Orientation.portrait;
  PhoneOrientation? _landscapeSide;
  // Since when gravity along x has pointed to the other landscape side (a 180 degree flip under way).
  DateTime? _oppositeSideSince;

  ResetState _resetState = ResetState.none;
  int _resetAttempts = 0;
  CommandFeedback? _feedback;
  // What the telemetry must show for the last button command to count as confirmed.
  bool Function(Telemetry)? _confirmedWhen;

  LinkKind get linkKind => _linkKind;
  Telemetry? get telemetry => _telemetry;

  /// Target for the twin and the status bar while balancing; null otherwise.
  double? get displayTargetMeters => _freshMode == PendulumMode.stabilize
      ? _telemetry?.targetCartPositionMeters
      : null;

  LinkConnectionState get connectionState => _connectionState;
  bool get tiltEnabled => _tiltEnabled;
  TiltSensorStatus get tiltSensorStatus => _tiltSensorStatus;

  /// Smoothed phone roll relative to the "set level" zero, or null before the first sample.
  double? get tiltRollDegrees => _tiltController.levelRollDegrees;

  /// Target in meters the current phone roll maps to, or null before the first sample.
  double? get tiltTargetMeters => _tiltController.targetMeters;
  HoldDirection get holdDirection => _holdController.direction;
  ResetState get resetState => _resetState;
  CommandFeedback? get feedback => _feedback;
  bool get isLinkConnected =>
      _link?.connectionState == LinkConnectionState.connected;

  /// Controller the device reports, or null without fresh telemetry.
  ControllerKind? get activeController =>
      _hasFreshTelemetry ? _telemetry?.controller : null;

  /// True only for fresh telemetry (newer than 500 ms) that reports `stabilize`.
  /// Left / Center / Right show only when the gyro is not the way to move: no sensor, or the
  /// user switched the gyro off.
  bool get showsMoveButtons =>
      !_tiltEnabled &&
      (_tiltSensorStatus == TiltSensorStatus.unavailable ||
          _userSwitchedTiltOff);

  bool get isStabilizing => _freshMode == PendulumMode.stabilize;

  /// True while swing-up or balancing runs (fresh telemetry).
  bool get isRunning =>
      _freshMode == PendulumMode.swingUp ||
      _freshMode == PendulumMode.stabilize;

  /// True when a sample arrived within the last 500 ms (arrival time, not the device clock).
  bool get _hasFreshTelemetry {
    final receivedAt = _telemetryReceivedAt;
    if (_telemetry == null || receivedAt == null) return false;
    return _now().difference(receivedAt) <= staleTelemetryAfter;
  }

  /// State of the fresh sample; null when there is none.
  PendulumMode? get _freshMode => _hasFreshTelemetry ? _telemetry?.mode : null;

  /// Left / Right / Center / gyro move the target only while balancing.
  bool get canMoveCart => _resetState == ResetState.none && isStabilizing;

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
    _abandonPendingReset();
    // The reset line stays (it matches the banner); any other line belongs to the old link.
    if (_feedback?.label == resetLabel) {
      _feedbackTimer?.cancel();
      _feedbackTimer = null;
      _confirmationTimer?.cancel();
      _confirmationTimer = null;
    } else {
      _clearFeedback();
    }
    _releaseInputs();
    _wasMovable = false;
    _tiltAutoOnArmed = true;
    notifyListeners();

    await _detachLink();
    if (_disposed || generation != _generation) return;

    final link = linkFactory(kind);
    _link = link;
    _connectionState = link.connectionState;
    _telemetrySubscription = link.telemetry.listen(_handleTelemetry);
    _stateSubscription = link.connectionStates.listen(_handleConnectionState);
    _targetTimer = Timer.periodic(setTargetInterval, (_) => _targetTick());
    notifyListeners();
    await link.connect();
  }

  /// A reset belongs to the link it was raised on: it is never replayed on another link. A still
  /// unconfirmed one counts as failed, so the banner asks to stop the device physically.
  void _abandonPendingReset() {
    _resetAttempts = 0;
    if (_resetState != ResetState.pending) return;
    _resetTimer?.cancel();
    _resetTimer = null;
    _resetState = ResetState.failed;
    if (_feedback?.label == resetLabel) {
      _feedback = _feedback?.copyWith(
        status: CommandFeedbackStatus.unconfirmed,
      );
    }
  }

  /// `S`: swing up (or balance at once when near upright) with the selected controller.
  void startBalancing() {
    final reason = blockedReason(ControlAction.start);
    if (reason != null) {
      reportBlocked('Start', reason);
      return;
    }
    _sendLabeledCommand(
      const Command.start(),
      'Start',
      (t) => t.mode == PendulumMode.swingUp || t.mode == PendulumMode.stabilize,
    );
  }

  /// `C,<x>`: picks the controller; the device takes it only in idle.
  void selectController(ControllerKind controller) {
    final reason = blockedReason(ControlAction.selectController);
    if (reason != null) {
      reportBlocked(controller.label, reason);
      return;
    }
    _sendLabeledCommand(
      Command.selectController(controller),
      controller.label,
      (t) => t.controller == controller,
    );
  }

  /// `R`: stop, clear the fault, back to idle. Sent again every 200 ms until telemetry shows
  /// idle, also across reconnects; never blocked.
  void reset() {
    _releaseInputs();
    _tiltAutoOnArmed = false;
    _setFeedback(
      const CommandFeedback(
        label: resetLabel,
        status: CommandFeedbackStatus.sent,
      ),
    );
    _confirmedWhen = (t) => t.mode == PendulumMode.idle;
    _resetAttempts = 0;
    _resetState = ResetState.pending;
    _resetTimer?.cancel();
    _resetTimer = Timer.periodic(resetRetryInterval, (_) => _attemptReset());
    _attemptReset();
    notifyListeners();
  }

  String? _cartMoveBlockedReason() {
    if (canMoveCart) return null;
    if (_resetState == ResetState.failed) return 'Press Reset first';
    if (!_hasFreshTelemetry) return 'No telemetry';
    switch (_freshMode) {
      case PendulumMode.swingUp:
        return 'Swing-up in progress';
      case PendulumMode.fault:
        return 'Fault — press Reset';
      default:
        return 'Press Start first';
    }
  }

  /// Reason why [action] cannot run now, or null when it can.
  String? blockedReason(ControlAction action) {
    // Reset is never blocked: offline it waits for the connection.
    if (action == ControlAction.reset) return null;
    if (!isLinkConnected) return 'Not connected';
    if (_resetState == ResetState.pending && action != ControlAction.reset) {
      return 'Sending reset, please wait';
    }
    switch (action) {
      case ControlAction.reset:
        return null;
      case ControlAction.start:
        if (_resetState == ResetState.failed) return 'Press Reset first';
        if (!_hasFreshTelemetry) return 'No telemetry';
        if (_freshMode == PendulumMode.fault) return 'Fault — press Reset';
        if (_freshMode != PendulumMode.idle) return 'Already running';
        return null;
      case ControlAction.selectController:
        if (!_hasFreshTelemetry) return 'No telemetry';
        if (_freshMode != PendulumMode.idle) return 'Press Reset first';
        return null;
      case ControlAction.holdMove:
        if (_tiltEnabled) return 'Gyro is on';
        return _cartMoveBlockedReason();
      case ControlAction.centerTarget:
        return _cartMoveBlockedReason();
      case ControlAction.tilt:
        if (_tiltEnabled) return null;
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

  /// Shows why a disabled button did nothing, in the status line for a few seconds.
  void reportBlocked(String label, String reason) {
    if (_disposed) return;
    // A reset in progress, or its line while still unconfirmed, is never replaced by a blocked tap.
    final isResetAwaitingConfirmation =
        _feedback?.label == resetLabel &&
        _feedback?.status == CommandFeedbackStatus.sent;
    if (_resetState == ResetState.pending || isResetAwaitingConfirmation) {
      return;
    }
    _confirmedWhen = null;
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
    final wasTilting = _tiltEnabled;
    if (wasTilting) {
      _userSwitchedTiltOff = true;
      _setTiltEnabled(false);
    }
    _holdController.stopHold();
    _holdController.setTarget(0);
    _sendLabeledCommand(
      const Command.setTarget(0),
      wasTilting ? 'Center, gyro off' : 'Center',
      (t) => t.targetCartPositionMeters.abs() < _targetMatchMeters,
    );
  }

  void startHold(HoldDirection direction) {
    if (_tiltEnabled || !isLinkConnected || !canMoveCart) return;
    // Continues from the target the device reports, so the cart never jumps.
    final startTarget =
        displayTargetMeters ?? _telemetry?.cartPositionMeters ?? 0;
    _holdController.startHold(direction, startTarget);
    _lastTickAt = _now();
    notifyListeners();
  }

  void stopHold() {
    if (!_holdController.isHolding) return;
    _holdController.stopHold();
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

  /// Tilt starts over: filter and zero cleared, the target glides from the cart.
  void _restartTilt() {
    _tiltController.reset();
    _tiltSampleDirty = true;
    if (_tiltEnabled) {
      _tiltRamping = true;
      _holdController.setTarget(_telemetry?.cartPositionMeters ?? 0);
    }
  }

  /// Follows the landscape side from gravity along x; a flip to the other side counts only after
  /// it has lasted [landscapeFlipConfirmAfter]. Returns true while a flip is pending: the roll
  /// would have the wrong sign, so such samples are skipped.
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
    final previousMode = _telemetry?.mode;
    _telemetry = telemetry;
    _telemetryReceivedAt = _now();
    final mode = telemetry.mode;
    if (_resetState != ResetState.none && mode == PendulumMode.idle) {
      _confirmReset();
    }
    _confirmFeedback(telemetry);
    if (mode != PendulumMode.stabilize) {
      // Balancing ended (Reset, a fault, the PC GUI): the gyro and the buttons let go.
      if (_tiltEnabled || _holdController.isHolding) {
        _releaseInputs(
          tiltReleasedReason: mode == PendulumMode.fault
              ? 'fault'
              : 'balancing ended',
          rearmTiltAutoOn: false,
        );
      }
      _tiltAutoOnArmed = false;
    } else if (previousMode != PendulumMode.stabilize && !_tiltEnabled) {
      // A new balancing stint turns the gyro on again, like the app start does.
      _tiltAutoOnArmed = true;
    }
    _autoEnableTilt();
    notifyListeners();
  }

  void _confirmReset() {
    _resetTimer?.cancel();
    _resetTimer = null;
    _resetState = ResetState.none;
  }

  /// The last button command counts as confirmed once the telemetry shows its effect.
  void _confirmFeedback(Telemetry telemetry) {
    final feedback = _feedback;
    final confirmedWhen = _confirmedWhen;
    if (feedback == null || confirmedWhen == null) return;
    if (feedback.status != CommandFeedbackStatus.sent &&
        feedback.status != CommandFeedbackStatus.unconfirmed) {
      return;
    }
    if (!confirmedWhen(telemetry)) return;
    _confirmedWhen = null;
    _confirmationTimer?.cancel();
    _confirmationTimer = null;
    _feedback = feedback.copyWith(status: CommandFeedbackStatus.accepted);
  }

  void _handleConnectionState(LinkConnectionState state) {
    _connectionState = state;
    if (state == LinkConnectionState.connected) {
      _attemptReset();
    } else {
      // Only a gyro that was on comes back on with the link; after Reset it stays off.
      _releaseInputs(tiltReleasedReason: 'connection lost');
    }
    notifyListeners();
  }

  /// True when the last accelerometer event is newer than [sensorStallAfter].
  bool get _isSensorFresh {
    final last = _lastAccelerometerAt;
    return last != null && _now().difference(last) <= sensorStallAfter;
  }

  /// Turns the gyro on once balancing runs after the app start, a new link, a reconnect or the
  /// start of balancing, unless the user switched it off. After Reset or a drop out of
  /// balancing it stays off until switched on again.
  void _autoEnableTilt() {
    if (!_tiltAutoOnArmed || _tiltEnabled || _userSwitchedTiltOff) return;
    if (!_appResumed || !_isSensorFresh) return;
    if (blockedReason(ControlAction.tilt) != null) return;
    // A held Left / Right keeps the buttons; the gyro waits until it is let go.
    if (_holdController.isHolding) return;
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

  void _attemptReset() {
    if (_resetState != ResetState.pending || !isLinkConnected) return;
    if (_resetAttempts >= resetMaxAttempts) {
      _resetTimer?.cancel();
      _resetTimer = null;
      _resetState = ResetState.failed;
      if (_feedback?.label == resetLabel) {
        _feedback = _feedback?.copyWith(
          status: CommandFeedbackStatus.unconfirmed,
        );
      }
      notifyListeners();
      return;
    }
    _resetAttempts++;
    _link?.send(const Command.reset());
  }

  /// Sends a button command and records it for the status line; [confirmedWhen] tells from the
  /// telemetry that it took effect.
  void _sendLabeledCommand(
    Command command,
    String label,
    bool Function(Telemetry) confirmedWhen,
  ) {
    if (_resetState == ResetState.pending) {
      reportBlocked(label, 'Sending reset, please wait');
      return;
    }
    if (!isLinkConnected) {
      reportBlocked(label, 'Not connected');
      return;
    }
    _setFeedback(
      CommandFeedback(label: label, status: CommandFeedbackStatus.sent),
    );
    _confirmedWhen = confirmedWhen;
    _link?.send(command);
    // No visible effect within a second: the line says so (it may still confirm later).
    _confirmationTimer = Timer(commandConfirmationTimeout, () {
      final current = _feedback;
      if (current?.label == label &&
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
    _confirmedWhen = null;
  }

  void _sendTarget(double targetMeters) {
    if (_resetState == ResetState.pending) return;
    final command = Command.setTarget(targetMeters);
    if (!command.hasSendableTarget) return;
    _link?.send(command);
  }

  /// Stops hold and tilt; a non-null [tiltReleasedReason] explains the release and, unless
  /// [rearmTiltAutoOn] is false, re-arms auto-on.
  void _releaseInputs({
    String? tiltReleasedReason,
    bool rearmTiltAutoOn = true,
  }) {
    final wasHolding = _holdController.isHolding;
    _holdController.stopHold();
    final wasTilting = _tiltEnabled;
    _setTiltEnabled(false);
    if (wasTilting && tiltReleasedReason != null) {
      if (rearmTiltAutoOn) _tiltAutoOnArmed = true;
      reportBlocked('Gyro', 'Gyro released: $tiltReleasedReason');
    }
    if (wasHolding && !wasTilting && !_disposed) notifyListeners();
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

  /// Runs at 20 Hz: sends `T` while a button is held or the gyro is on, even when the target
  /// does not change (the stream shows the device the phone is still there).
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
    final movable = canMoveCart;
    if (movable != _wasMovable) {
      _wasMovable = movable;
      notifyListeners();
    }
    if (_tiltSampleDirty) {
      _tiltSampleDirty = false;
      notifyListeners();
    }
    if (!isLinkConnected || !movable) {
      if (_holdController.isHolding || _tiltEnabled) {
        final linkLost = !isLinkConnected || !_hasFreshTelemetry;
        _releaseInputs(
          tiltReleasedReason: !isLinkConnected
              ? 'not connected'
              : (!_hasFreshTelemetry ? 'telemetry stale' : 'balancing ended'),
          // A lost link turns the gyro on again once it is back; a reset or fault does not.
          rearmTiltAutoOn: linkLost,
        );
      }
      return;
    }
    if (_holdController.isHolding) {
      _sendTarget(_holdController.advance(elapsedSeconds));
    } else if (_tiltEnabled) {
      // A landscape flip is being confirmed: the roll has the wrong sign, keep the last target.
      if (_oppositeSideSince != null) {
        _sendTarget(_holdController.targetMeters);
        return;
      }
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
      _sendTarget(target);
    }
  }

  void _setTiltEnabled(bool enabled) {
    if (_tiltEnabled == enabled) return;
    _tiltEnabled = enabled;
    _tiltRamping = enabled;
    if (enabled) {
      // On is on: a later stint or reconnect must not re-enable it after Reset switched it off.
      _tiltAutoOnArmed = false;
      // Start from the device's target, so switching tilt on does not make the cart jump.
      _holdController.stopHold();
      _holdController.setTarget(
        displayTargetMeters ?? _telemetry?.cartPositionMeters ?? 0,
      );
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
          _holdController.setTarget(
            displayTargetMeters ?? _telemetry?.cartPositionMeters ?? 0,
          );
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
    final subscriptions = [_telemetrySubscription, _stateSubscription];
    final link = _link;
    _telemetrySubscription = null;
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
    _resetTimer?.cancel();
    _feedbackTimer?.cancel();
    _confirmationTimer?.cancel();
    _sensorDetectionTimer?.cancel();
    _accelerometerSubscription?.cancel();
    _telemetrySubscription?.cancel();
    _stateSubscription?.cancel();
    _link?.dispose();
    super.dispose();
  }
}
