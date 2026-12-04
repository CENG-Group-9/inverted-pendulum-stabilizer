import 'dart:async';

import 'package:flutter/foundation.dart';

import '../protocol/protocol.dart';
import 'cart_pole_simulator.dart';
import 'lqr_design.dart';
import 'pendulum_link.dart';

/// Runs [CartPoleSimulator] in real time at 50 Hz and acts like the firmware's link.
///
/// Simulated time follows the measured wall-clock time, not the timer period: every tick
/// advances the simulator by the time that really elapsed since the previous tick.
class SimulatedLink implements PendulumLink {
  SimulatedLink({
    CartPoleSimulator? simulator,
    Duration Function()? elapsedClock,
  }) : _simulator = simulator ?? CartPoleSimulator(),
       _elapsedClock = elapsedClock ?? _stopwatchClock() {
    // The controller design is solved here, once, rather than at the first catch.
    try {
      warmUpControllerDesign();
    } catch (error) {
      // A design that fails to solve fails again (and visibly) when the simulator needs it.
      debugPrint('Controller design warm-up failed: $error');
    }
  }

  static const Duration _tickInterval = Duration(milliseconds: 20);

  static Duration Function() _stopwatchClock() {
    final stopwatch = Stopwatch()..start();
    return () => stopwatch.elapsed;
  }

  final CartPoleSimulator _simulator;
  final Duration Function() _elapsedClock;
  final StreamController<Telemetry> _telemetryController =
      StreamController.broadcast();
  final StreamController<Ack> _ackController = StreamController.broadcast();
  final StreamController<LinkConnectionState> _stateController =
      StreamController.broadcast();
  Timer? _timer;
  Duration _lastTickElapsed = Duration.zero;
  LinkConnectionState _state = LinkConnectionState.disconnected;

  @override
  Stream<Telemetry> get telemetry => _telemetryController.stream;

  @override
  Stream<Ack> get acks => _ackController.stream;

  @override
  Stream<LinkConnectionState> get connectionStates => _stateController.stream;

  @override
  LinkConnectionState get connectionState => _state;

  @override
  Future<void> connect() async {
    if (_timer != null) return;
    _setState(LinkConnectionState.connected);
    _lastTickElapsed = _elapsedClock();
    _timer = Timer.periodic(_tickInterval, (_) {
      final elapsed = _elapsedClock();
      _simulator.step((elapsed - _lastTickElapsed).inMicroseconds / 1e6);
      _lastTickElapsed = elapsed;
      _telemetryController.add(_simulator.telemetry);
    });
  }

  @override
  Future<void> disconnect() async {
    _timer?.cancel();
    _timer = null;
    _setState(LinkConnectionState.disconnected);
  }

  @override
  void send(Command command) {
    if (_state != LinkConnectionState.connected) return;
    _ackController.add(_simulator.handleCommand(command));
  }

  @override
  Future<void> dispose() async {
    await disconnect();
    await _telemetryController.close();
    await _ackController.close();
    await _stateController.close();
  }

  void _setState(LinkConnectionState state) {
    _state = state;
    if (!_stateController.isClosed) _stateController.add(state);
  }
}
