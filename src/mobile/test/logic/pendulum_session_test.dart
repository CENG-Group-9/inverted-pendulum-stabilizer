import 'dart:async';
import 'dart:math' as math;

import 'package:flutter/widgets.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/logic/command_feedback.dart';
import 'package:pendulum_mobile_app/logic/pendulum_session.dart';
import 'package:pendulum_mobile_app/logic/target_logic.dart';
import 'package:pendulum_mobile_app/communication/pendulum_link.dart';
import 'package:pendulum_mobile_app/communication/protocol.dart';
import 'package:sensors_plus/sensors_plus.dart';

class FakeLink implements PendulumLink {
  final StreamController<Telemetry> _telemetryController =
      StreamController.broadcast();
  final StreamController<LinkConnectionState> _stateController =
      StreamController.broadcast();
  final List<Command> sent = [];
  bool disposed = false;
  LinkConnectionState _state = LinkConnectionState.disconnected;

  @override
  Stream<Telemetry> get telemetry => _telemetryController.stream;

  @override
  Stream<LinkConnectionState> get connectionStates => _stateController.stream;

  @override
  LinkConnectionState get connectionState => _state;

  @override
  Future<void> connect() async {}

  @override
  Future<void> disconnect() async {}

  @override
  void send(Command command) {
    if (_state != LinkConnectionState.connected) return;
    sent.add(command);
  }

  @override
  Future<void> dispose() async {
    disposed = true;
    // Not awaited: close() futures of broadcast controllers need real async turns under fake time.
    unawaited(_telemetryController.close());
    unawaited(_stateController.close());
  }

  void setState(LinkConnectionState state) {
    _state = state;
    _stateController.add(state);
  }

  void emitTelemetry(
    PendulumMode mode, {
    double cartPositionMeters = 0,
    double targetMeters = 0,
    ControllerKind controller = ControllerKind.lqr,
  }) {
    _telemetryController.add(
      Telemetry(
        cartPositionMeters: cartPositionMeters,
        cartVelocityMetersPerSecond: 0,
        rodAngleRadians: 0,
        rodAngularVelocityRadiansPerSecond: 0,
        targetCartPositionMeters: targetMeters,
        controller: controller,
        mode: mode,
      ),
    );
  }

  Iterable<Command> get setTargets =>
      sent.where((command) => command.kind == CommandKind.setTarget);
  Iterable<Command> get resets =>
      sent.where((command) => command.kind == CommandKind.reset);
}

/// Accelerometer sample for a phone held in [orientation] with the screen's right edge [rollDegrees] down.
AccelerometerEvent _accelerometerEvent(
  double rollDegrees, [
  PhoneOrientation orientation = PhoneOrientation.portrait,
]) {
  final radians = rollDegrees * math.pi / 180;
  final sine = 9.81 * math.sin(radians);
  final cosine = 9.81 * math.cos(radians);
  switch (orientation) {
    case PhoneOrientation.portrait:
      // Right edge down (positive roll) leans the measured "up" vector toward -x.
      return AccelerometerEvent(-sine, 0, cosine, DateTime(2026));
    case PhoneOrientation.landscapeLeft:
      // Top of the phone to the left: gravity "up" is +x, the screen's right edge is the -y edge.
      return AccelerometerEvent(cosine, sine, 0, DateTime(2026));
    case PhoneOrientation.landscapeRight:
      // Top of the phone to the right: gravity "up" is -x, the screen's right edge is the +y edge.
      return AccelerometerEvent(-cosine, -sine, 0, DateTime(2026));
  }
}

class Harness {
  Harness(this.tester) {
    session = PendulumSession(
      linkFactory: (kind) {
        final link = FakeLink();
        links.add(link);
        return link;
      },
      accelerometerStreamFactory: () => sensor.stream,
      now: () => now,
    );
  }

  final WidgetTester tester;
  final StreamController<AccelerometerEvent> sensor =
      StreamController.broadcast();

  /// Phone roll (degrees) that [run] feeds to the session every step; null means no sensor events.
  double? roll;

  /// How the simulated phone is held when [run] and [emitRoll] feed accelerometer events.
  PhoneOrientation eventOrientation = PhoneOrientation.portrait;
  late final PendulumSession session;
  final List<FakeLink> links = [];
  DateTime now = DateTime(2026, 1, 1);

  FakeLink get link => links.last;

  /// Starts the session and brings the link up in the given mode.
  Future<void> startConnected({
    PendulumMode mode = PendulumMode.stabilize,
  }) async {
    await session.start();
    link.setState(LinkConnectionState.connected);
    link.emitTelemetry(mode);
    await tester.pump();
  }

  /// Advances fake time in 50 ms steps, re-emitting fresh telemetry each step if [mode] is set.
  Future<void> run(
    int milliseconds, {
    PendulumMode? mode = PendulumMode.stabilize,
    ControllerKind controller = ControllerKind.lqr,
  }) async {
    for (var elapsed = 0; elapsed < milliseconds; elapsed += 50) {
      now = now.add(const Duration(milliseconds: 50));
      if (mode != null) {
        link.emitTelemetry(mode, controller: controller);
      }
      if (roll != null) {
        sensor.add(_accelerometerEvent(roll!, eventOrientation));
      }
      await tester.pump(const Duration(milliseconds: 50));
    }
  }

  /// Feeds a level phone so the gyro turns on by itself, then tilts to [rollDegrees].
  Future<void> autoOnThenRoll(double rollDegrees) async {
    roll = 0;
    await emitRoll(0);
    roll = rollDegrees;
    await emitRoll(rollDegrees);
  }

  /// Delivers one accelerometer event for [rollDegrees] right away.
  Future<void> emitRoll(double rollDegrees) async {
    sensor.add(_accelerometerEvent(rollDegrees, eventOrientation));
    await tester.pump();
  }

  void finish() {
    session.dispose();
    unawaited(sensor.close());
  }
}

void main() {
  group('start, controller and reset', () {
    testWidgets('Start in idle sends S and is done once swing-up shows', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startBalancing();
      expect(harness.link.sent.single.encode(), 'S\n');
      expect(harness.session.feedback!.label, 'Start');
      expect(harness.session.feedback!.status, CommandFeedbackStatus.sent);

      await harness.run(100, mode: PendulumMode.idle);
      expect(harness.session.feedback!.status, CommandFeedbackStatus.sent);
      await harness.run(50, mode: PendulumMode.swingUp);
      expect(harness.session.feedback!.status, CommandFeedbackStatus.accepted);
      expect(harness.session.isRunning, isTrue);
      harness.finish();
    });

    testWidgets('Start near upright is done once balancing shows', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startBalancing();
      await harness.run(50);
      expect(harness.session.feedback!.status, CommandFeedbackStatus.accepted);
      expect(harness.session.isStabilizing, isTrue);
      harness.finish();
    });

    testWidgets('Start is blocked unless the device is idle', (tester) async {
      final harness = Harness(tester);
      await harness.session.start();
      expect(
        harness.session.blockedReason(ControlAction.start),
        'Not connected',
      );
      harness.link.setState(LinkConnectionState.connected);
      await tester.pump();
      expect(
        harness.session.blockedReason(ControlAction.start),
        'No telemetry',
      );
      for (final (mode, reason) in [
        (PendulumMode.swingUp, 'Already running'),
        (PendulumMode.stabilize, 'Already running'),
        (PendulumMode.fault, 'Fault — press Reset'),
        (PendulumMode.idle, null),
      ]) {
        harness.link.emitTelemetry(mode);
        await tester.pump();
        expect(
          harness.session.blockedReason(ControlAction.start),
          reason,
          reason: mode.name,
        );
      }
      harness.link.emitTelemetry(PendulumMode.fault);
      await tester.pump();
      harness.session.startBalancing();
      expect(harness.link.sent, isEmpty);
      expect(harness.session.feedback!.status, CommandFeedbackStatus.blocked);
      expect(harness.session.feedback!.message, 'Fault — press Reset');
      harness.finish();
    });

    testWidgets('a controller pick sends C and waits for the telemetry', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      expect(harness.session.activeController, ControllerKind.lqr);
      harness.session.selectController(ControllerKind.rl);
      expect(harness.link.sent.single.encode(), 'C,0\n');
      await harness.run(100, mode: PendulumMode.idle);
      expect(harness.session.feedback!.status, CommandFeedbackStatus.sent);
      await harness.run(
        50,
        mode: PendulumMode.idle,
        controller: ControllerKind.rl,
      );
      expect(harness.session.feedback!.status, CommandFeedbackStatus.accepted);
      expect(harness.session.activeController, ControllerKind.rl);
      harness.finish();
    });

    testWidgets('the controller can be changed only in idle', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected();
      expect(
        harness.session.blockedReason(ControlAction.selectController),
        'Press Reset first',
      );
      harness.session.selectController(ControllerKind.rl);
      expect(harness.link.sent, isEmpty);
      harness.finish();
    });

    testWidgets('no effect within a second is unconfirmed, a late one done', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startBalancing();
      await harness.run(1100, mode: PendulumMode.idle);
      expect(
        harness.session.feedback!.status,
        CommandFeedbackStatus.unconfirmed,
      );
      await harness.run(50, mode: PendulumMode.swingUp);
      expect(harness.session.feedback!.status, CommandFeedbackStatus.accepted);
      harness.finish();
    });

    testWidgets('Reset sends R every 200 ms until the device is idle', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.reset();
      expect(harness.link.resets.length, 1);
      expect(harness.session.resetState, ResetState.pending);
      expect(harness.session.feedback!.label, resetLabel);

      await harness.run(450);
      expect(harness.link.resets.length, 3);
      expect(harness.session.resetState, ResetState.pending);

      await harness.run(50, mode: PendulumMode.idle);
      expect(harness.session.resetState, ResetState.none);
      expect(harness.session.feedback!.status, CommandFeedbackStatus.accepted);
      final count = harness.link.resets.length;
      await harness.run(500, mode: PendulumMode.idle);
      expect(harness.link.resets.length, count);
      harness.finish();
    });

    testWidgets('Reset gives up after ten sends and blocks Start', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.fault);
      harness.session.reset();
      await harness.run(3000, mode: PendulumMode.fault);
      expect(harness.link.resets.length, PendulumSession.resetMaxAttempts);
      expect(harness.session.resetState, ResetState.failed);
      expect(
        harness.session.feedback!.status,
        CommandFeedbackStatus.unconfirmed,
      );
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(
        harness.session.blockedReason(ControlAction.start),
        'Press Reset first',
      );
      expect(harness.session.canMoveCart, isFalse);

      // The device shows idle later: the failure is over.
      await harness.run(50, mode: PendulumMode.idle);
      expect(harness.session.resetState, ResetState.none);
      expect(harness.session.blockedReason(ControlAction.start), isNull);
      harness.finish();
    });

    testWidgets('Reset is never blocked and waits for the connection', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.session.start();
      expect(harness.session.blockedReason(ControlAction.reset), isNull);
      harness.session.reset();
      expect(harness.session.resetState, ResetState.pending);
      expect(harness.link.sent, isEmpty);

      harness.link.setState(LinkConnectionState.connected);
      await tester.pump();
      expect(harness.link.resets.length, 1);
      await harness.run(50, mode: PendulumMode.idle);
      expect(harness.session.resetState, ResetState.none);
      harness.finish();
    });

    testWidgets('a pending reset blocks everything else and stops T', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.startHold(HoldDirection.right);
      await harness.run(100);
      expect(harness.link.setTargets, isNotEmpty);

      harness.session.reset();
      expect(harness.session.holdDirection, HoldDirection.none);
      for (final action in [
        ControlAction.start,
        ControlAction.selectController,
        ControlAction.holdMove,
        ControlAction.centerTarget,
        ControlAction.tilt,
      ]) {
        expect(
          harness.session.blockedReason(action),
          'Sending reset, please wait',
          reason: action.name,
        );
      }
      harness.link.sent.clear();
      harness.session.startHold(HoldDirection.left);
      harness.session.centerTarget();
      await harness.run(300);
      expect(harness.link.setTargets, isEmpty);
      // A blocked tap does not replace the reset line.
      expect(harness.session.feedback!.label, resetLabel);
      harness.finish();
    });

    testWidgets('a pending reset is not replayed on another link', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.reset();
      final first = harness.link;
      await harness.session.selectLink(LinkKind.esp32);
      expect(harness.link, isNot(same(first)));
      expect(harness.session.resetState, ResetState.failed);
      harness.link.setState(LinkConnectionState.connected);
      await tester.pump();
      expect(harness.link.resets, isEmpty);
      harness.finish();
    });

    testWidgets('reportBlocked and selectLink are inert after dispose', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.dispose();
      harness.session.reportBlocked('Start', 'Not connected');
      await harness.session.selectLink(LinkKind.esp32);
      expect(harness.links.length, 1);
      await tester.pump(PendulumSession.blockedMessageDuration * 2);
    });
  });

  group('target stream and display', () {
    testWidgets('a held button sends T every 50 ms while balancing', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.startHold(HoldDirection.right);
      await harness.run(500);
      final targets = [
        for (final command in harness.link.setTargets)
          command.targetCartPositionMeters!,
      ];
      expect(targets.length, inInclusiveRange(9, 11));
      for (var i = 1; i < targets.length; i++) {
        expect(targets[i], greaterThanOrEqualTo(targets[i - 1]));
      }
      harness.finish();
    });

    testWidgets('the gyro sends T even when the target does not change', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.roll = 0;
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);
      harness.link.sent.clear();
      await harness.run(500);
      expect(harness.link.setTargets.length, inInclusiveRange(9, 11));
      expect(harness.link.setTargets.map((c) => c.encode()).toSet(), {
        'T,0.0000\n',
      });
      harness.finish();
    });

    testWidgets('the cart moves only while balancing', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      for (final (mode, reason) in [
        (PendulumMode.idle, 'Press Start first'),
        (PendulumMode.swingUp, 'Swing-up in progress'),
        (PendulumMode.fault, 'Fault — press Reset'),
        (PendulumMode.stabilize, null),
      ]) {
        harness.link.emitTelemetry(mode);
        await tester.pump();
        for (final action in [
          ControlAction.holdMove,
          ControlAction.centerTarget,
        ]) {
          expect(
            harness.session.blockedReason(action),
            reason,
            reason: '${mode.name} ${action.name}',
          );
        }
        expect(harness.session.canMoveCart, reason == null);
      }
      harness.finish();
    });

    testWidgets('nothing is sent for Left, Right or Center outside balancing', (
      tester,
    ) async {
      final harness = Harness(tester);
      for (final mode in [
        PendulumMode.idle,
        PendulumMode.swingUp,
        PendulumMode.fault,
      ]) {
        await harness.startConnected(mode: mode);
        harness.session.startHold(HoldDirection.left);
        harness.session.centerTarget();
        await harness.run(300, mode: mode);
        harness.session.stopHold();
        expect(harness.link.sent, isEmpty, reason: mode.name);
        expect(harness.session.holdDirection, HoldDirection.none);
      }
      harness.finish();
    });

    testWidgets('Center sends T 0 and is done when the target shows 0', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.link.emitTelemetry(PendulumMode.stabilize, targetMeters: 0.2);
      await tester.pump();
      harness.session.centerTarget();
      expect(harness.link.setTargets.single.encode(), 'T,0.0000\n');
      expect(harness.session.feedback!.status, CommandFeedbackStatus.sent);
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.feedback!.status, CommandFeedbackStatus.accepted);
      harness.finish();
    });

    testWidgets('the shown target is the telemetry target while balancing', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.link.emitTelemetry(PendulumMode.stabilize, targetMeters: 0.12);
      await tester.pump();
      expect(harness.session.displayTargetMeters, 0.12);
      for (final mode in [
        PendulumMode.idle,
        PendulumMode.swingUp,
        PendulumMode.fault,
      ]) {
        harness.link.emitTelemetry(mode, targetMeters: 0.12);
        await tester.pump();
        expect(harness.session.displayTargetMeters, isNull, reason: mode.name);
      }
      harness.link.emitTelemetry(PendulumMode.stabilize, targetMeters: 0.12);
      await tester.pump();
      await harness.run(600, mode: null);
      expect(harness.session.displayTargetMeters, isNull);
      harness.finish();
    });

    testWidgets('a new hold continues from the device target', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.link.emitTelemetry(PendulumMode.stabilize, targetMeters: 0.1);
      await tester.pump();
      harness.session.startHold(HoldDirection.right);
      await harness.run(50);
      expect(
        harness.link.setTargets.first.targetCartPositionMeters,
        closeTo(0.1, 0.02),
      );
      harness.finish();
    });
  });

  group('selectLink', () {
    testWidgets('concurrent switches leave exactly one live link', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.session.start();
      final original = harness.link;

      final first = harness.session.selectLink(LinkKind.esp32);
      final second = harness.session.selectLink(LinkKind.simulation);
      final third = harness.session.selectLink(LinkKind.esp32);
      await tester.runAsync(() => Future.wait([first, second, third]));
      await tester.pump();

      expect(original.disposed, isTrue);
      expect(harness.links.where((link) => !link.disposed).length, 1);
      expect(harness.links.last.disposed, isFalse);
      expect(harness.session.linkKind, LinkKind.esp32);
      harness.finish();
    });

    testWidgets(
      'start followed immediately by another switch leaves one live link',
      (tester) async {
        final harness = Harness(tester);
        final start = harness.session.start();
        final switched = harness.session.selectLink(LinkKind.esp32);
        await tester.runAsync(() => Future.wait([start, switched]));
        expect(harness.links.where((link) => !link.disposed).length, 1);
        harness.finish();
      },
    );

    testWidgets('dispose during a switch does not create a link', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.session.start();
      final switching = harness.session.selectLink(LinkKind.esp32);
      harness.finish();
      await tester.runAsync(() => switching);
      expect(harness.links.length, 1);
      expect(harness.links.every((link) => link.disposed), isTrue);
    });
  });

  group('input release', () {
    testWidgets('releasing the button stops set_target frames', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected();

      harness.session.startHold(HoldDirection.right);
      await harness.run(300);
      expect(harness.link.setTargets, isNotEmpty);

      harness.session.stopHold();
      harness.link.sent.clear();
      await harness.run(300);
      expect(harness.link.setTargets, isEmpty);
      harness.finish();
    });

    testWidgets('hold speed follows real elapsed time', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.startHold(HoldDirection.right);
      await harness.run(500);
      final lastTarget = harness.link.setTargets.last.targetCartPositionMeters!;
      expect(lastTarget, closeTo(0.5 * holdTargetSpeedMetersPerSecond, 0.03));
      harness.finish();
    });

    testWidgets(
      'disconnect during hold releases it; no set_target after reconnect',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected();
        harness.session.startHold(HoldDirection.left);
        await harness.run(200);
        expect(harness.session.holdDirection, HoldDirection.left);

        harness.link.setState(LinkConnectionState.disconnected);
        await tester.pump();
        expect(harness.session.holdDirection, HoldDirection.none);

        harness.link.setState(LinkConnectionState.connected);
        harness.link.sent.clear();
        await harness.run(400);
        expect(harness.link.setTargets, isEmpty);

        harness.session.startHold(HoldDirection.left);
        await harness.run(200);
        expect(harness.link.setTargets, isNotEmpty);
        harness.finish();
      },
    );

    testWidgets('disconnect turns tilt mode off', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);
      harness.link.setState(LinkConnectionState.disconnected);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.finish();
    });

    testWidgets('leaving idle or stabilize releases hold and tilt', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.startHold(HoldDirection.right);
      harness.link.emitTelemetry(PendulumMode.fault);
      await tester.pump();
      expect(harness.session.holdDirection, HoldDirection.none);

      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);
      harness.link.emitTelemetry(PendulumMode.swingUp);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.finish();
    });

    testWidgets('inputs are released when the mode becomes swing_up', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.startHold(HoldDirection.left);
      expect(harness.session.holdDirection, HoldDirection.left);
      harness.link.emitTelemetry(PendulumMode.swingUp);
      await tester.pump();
      expect(harness.session.holdDirection, HoldDirection.none);
      harness.finish();
    });

    testWidgets('stale telemetry is not stabilizing and releases inputs', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      expect(harness.session.isStabilizing, isTrue);
      harness.session.startHold(HoldDirection.right);
      harness.link.sent.clear();
      await harness.run(700, mode: null);
      expect(harness.session.isStabilizing, isFalse);
      expect(harness.session.holdDirection, HoldDirection.none);
      expect(harness.link.setTargets.length, lessThanOrEqualTo(10));
      harness.finish();
    });

    testWidgets('lifecycle paused releases inputs', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.startHold(HoldDirection.right);
      expect(harness.session.holdDirection, HoldDirection.right);
      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.paused);
      expect(harness.session.holdDirection, HoldDirection.none);

      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.resumed);
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      await harness.emitRoll(0);
      // Going to the background disarms auto-on: the gyro stays off until switched on by hand.
      expect(harness.session.tiltEnabled, isFalse);
      harness.session.setTiltControl(true);
      expect(harness.session.tiltEnabled, isTrue);
      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.inactive);
      expect(harness.session.tiltEnabled, isFalse);
      harness.link.sent.clear();
      await harness.run(300);
      expect(harness.link.setTargets, isEmpty);
      harness.finish();
    });
  });

  group('tilt control', () {
    testWidgets('no accelerometer event within a second means no sensor', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      expect(harness.session.tiltSensorStatus, TiltSensorStatus.checking);
      await tester.pump(const Duration(milliseconds: 1100));
      expect(harness.session.tiltSensorStatus, TiltSensorStatus.unavailable);
      expect(
        harness.session.blockedReason(ControlAction.tilt),
        'Gyro not available',
      );
      harness.session.setTiltControl(true);
      expect(harness.session.tiltEnabled, isFalse);
      expect(harness.session.feedback?.message, 'Gyro not available');
      // The buttons stay usable.
      expect(harness.session.blockedReason(ControlAction.holdMove), isNull);
      harness.session.startHold(HoldDirection.left);
      expect(harness.session.holdDirection, HoldDirection.left);
      harness.finish();
    });

    testWidgets('a failing sensor stream marks the sensor unavailable', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.sensor.addError(StateError('no sensor'));
      await tester.pump();
      expect(harness.session.tiltSensorStatus, TiltSensorStatus.unavailable);
      harness.finish();
    });

    testWidgets('a throwing stream factory does not crash', (tester) async {
      final session = PendulumSession(
        linkFactory: (_) => FakeLink(),
        accelerometerStreamFactory: () => throw StateError('no plugin'),
      );
      await session.start();
      expect(session.tiltSensorStatus, TiltSensorStatus.unavailable);
      session.dispose();
    });

    testWidgets('turns on by itself when the rod becomes balanced', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.swingUp);
      await harness.emitRoll(0);
      expect(harness.session.tiltSensorStatus, TiltSensorStatus.available);
      expect(harness.session.tiltEnabled, isFalse);

      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.tiltEnabled, isTrue);

      // Leaving stabilize releases it; a new stint of balancing turns it on again.
      harness.link.emitTelemetry(PendulumMode.swingUp);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });

    testWidgets('turns on when the sensor shows up after balancing started', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      expect(harness.session.tiltEnabled, isFalse);
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });

    testWidgets('stays off after a balancing stint ended outside the phone', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.roll = 0;
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);

      harness.link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.link.sent.clear();
      await harness.run(500, mode: PendulumMode.idle);
      expect(harness.session.tiltEnabled, isFalse);
      expect(harness.link.setTargets, isEmpty);
      harness.finish();
    });

    testWidgets(
      'stays off across a new stabilize stint after a user switch-off',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected();
        harness.roll = 0;
        await harness.emitRoll(0);
        expect(harness.session.tiltEnabled, isTrue);

        harness.session.setTiltControl(false);
        harness.link.emitTelemetry(PendulumMode.idle);
        await tester.pump();
        harness.link.emitTelemetry(PendulumMode.stabilize);
        await tester.pump();
        await harness.run(300);
        expect(harness.session.tiltEnabled, isFalse);
        harness.finish();
      },
    );

    testWidgets('a user switch-off is respected in this session', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);

      harness.session.setTiltControl(false);
      expect(harness.session.tiltEnabled, isFalse);
      harness.link.emitTelemetry(PendulumMode.swingUp);
      await tester.pump();
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);

      // Switching it on by hand clears the user's choice.
      harness.session.setTiltControl(true);
      expect(harness.session.tiltEnabled, isTrue);
      harness.link.emitTelemetry(PendulumMode.swingUp);
      await tester.pump();
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });

    testWidgets('switch-on starts at the device target and ramps to the tilt', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.link.emitTelemetry(
        PendulumMode.stabilize,
        cartPositionMeters: -0.25,
        targetMeters: -0.3,
      );
      await harness.autoOnThenRoll(tiltFullScaleDegrees + 5);
      expect(harness.session.tiltEnabled, isTrue);
      harness.link.sent.clear();

      await harness.run(200);
      final firstTargets = harness.link.setTargets
          .map((command) => command.targetCartPositionMeters!)
          .toList();
      expect(firstTargets, isNotEmpty);
      expect(firstTargets.first, closeTo(-0.3, 0.02));

      await harness.run(4000);
      final targets = harness.link.setTargets
          .map((command) => command.targetCartPositionMeters!)
          .toList();
      // Never faster than the hold speed (20 Hz ticks, small tolerance), and it arrives.
      for (var index = 1; index < targets.length; index++) {
        expect(
          targets[index] - targets[index - 1],
          lessThanOrEqualTo(holdTargetSpeedMetersPerSecond * 0.25),
        );
      }
      expect(targets.last, closeTo(targetLimitMeters, 1e-9));
      harness.finish();
    });

    testWidgets('after the ramp the target follows the phone directly', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.roll = 0;
      await harness.emitRoll(0);
      await harness.run(500);
      harness.link.sent.clear();

      harness.roll = -tiltFullScaleDegrees;
      await harness.run(1500);
      expect(
        harness.link.setTargets.last.targetCartPositionMeters,
        closeTo(-targetLimitMeters, 0.01),
      );
      // The first tilted samples already moved the target faster than the hold ramp would.
      final targets = harness.link.setTargets
          .map((command) => command.targetCartPositionMeters!)
          .toList();
      expect(
        targets[3].abs(),
        greaterThan(holdTargetSpeedMetersPerSecond * 0.2),
      );
      harness.finish();
    });

    testWidgets('Set level makes the current roll the zero', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.roll = 15;
      await harness.emitRoll(15);
      await harness.run(1500);
      expect(harness.session.tiltTargetMeters, greaterThan(0.08));

      harness.session.setLevel();
      expect(harness.session.tiltTargetMeters, closeTo(0, 1e-9));
      expect(harness.session.tiltRollDegrees, closeTo(0, 1e-9));
      harness.link.sent.clear();
      await harness.run(2500);
      expect(
        harness.link.setTargets.last.targetCartPositionMeters,
        closeTo(0, 1e-9),
      );

      // Tilting 10 degrees from the new level maps like 10 degrees from flat.
      harness.roll = 25;
      await harness.run(1000);
      expect(
        harness.session.tiltTargetMeters,
        closeTo(targetMetersFromRollDegrees(10), 0.01),
      );
      harness.finish();
    });

    testWidgets('Set level without a sensor says so', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await tester.pump(const Duration(milliseconds: 1100));
      harness.session.setLevel();
      expect(harness.session.feedback?.message, 'Gyro not available');
      harness.finish();
    });

    testWidgets('Left and Right are blocked with a reason while tilt is on', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);
      expect(
        harness.session.blockedReason(ControlAction.holdMove),
        'Gyro is on',
      );
      harness.session.startHold(HoldDirection.left);
      expect(harness.session.holdDirection, HoldDirection.none);
      harness.finish();
    });

    testWidgets('Center switches tilt off first, then sends target 0', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);
      harness.link.sent.clear();

      harness.session.centerTarget();
      expect(harness.session.tiltEnabled, isFalse);
      expect(harness.link.setTargets.length, 1);
      expect(harness.link.setTargets.single.targetCartPositionMeters, 0);
      expect(harness.session.feedback?.label, 'Center, gyro off');

      // It stays off, also across the next balancing.
      harness.link.emitTelemetry(PendulumMode.swingUp);
      await tester.pump();
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.finish();
    });

    testWidgets('stale telemetry releases tilt and stops set_target', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.autoOnThenRoll(20);
      expect(harness.session.tiltEnabled, isTrue);
      await harness.run(200);
      harness.link.sent.clear();
      await harness.run(900, mode: null);
      expect(harness.session.tiltEnabled, isFalse);
      expect(harness.link.setTargets.length, lessThanOrEqualTo(10));
      harness.finish();
    });

    testWidgets('reconnecting while balanced turns tilt on again', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.emitRoll(0);
      harness.link.setState(LinkConnectionState.disconnected);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.link.setState(LinkConnectionState.connected);
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });
  });

  group('tilt safety', () {
    testWidgets(
      'a stalled sensor releases tilt, stops set_target and returns',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected();
        await harness.autoOnThenRoll(20);
        await harness.run(200);
        expect(harness.session.tiltEnabled, isTrue);

        harness.roll = null;
        await harness.run(600);
        expect(harness.session.tiltEnabled, isFalse);
        expect(harness.session.tiltSensorStatus, TiltSensorStatus.unavailable);
        expect(harness.session.feedback?.message, 'Gyro sensor stalled');
        harness.link.sent.clear();
        await harness.run(500);
        expect(harness.link.setTargets, isEmpty);

        // Events again: the sensor is back and auto-on re-arms with fresh telemetry, from a level phone.
        harness.roll = 0;
        await harness.run(100);
        expect(harness.session.tiltSensorStatus, TiltSensorStatus.available);
        expect(harness.session.tiltEnabled, isTrue);
        harness.finish();
      },
    );

    testWidgets('a sensor stream that ends releases tilt', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);
      harness.link.sent.clear();

      await harness.sensor.close();
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      expect(harness.session.tiltSensorStatus, TiltSensorStatus.unavailable);
      expect(harness.session.feedback?.message, 'Gyro sensor stalled');
      await harness.run(300);
      expect(harness.link.setTargets, isEmpty);
      harness.finish();
    });

    testWidgets(
      'the first sample after a stall does not make the target jump',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected();
        harness.roll = 0;
        await harness.emitRoll(0);
        await harness.run(1000);
        expect(harness.session.tiltEnabled, isTrue);

        harness.roll = null;
        await harness.run(700);
        expect(harness.session.tiltEnabled, isFalse);
        harness.link.sent.clear();

        harness.roll = 0;
        await harness.run(100);
        expect(harness.session.tiltEnabled, isTrue);
        harness.roll = tiltFullScaleDegrees;
        await harness.run(500);
        final targets = harness.link.setTargets
            .map((command) => command.targetCartPositionMeters!)
            .toList();
        expect(targets, isNotEmpty);
        expect(targets.first.abs(), lessThan(0.1));
        // The smoothed roll moves the target gradually, never in one jump to the limit.
        for (var index = 1; index < targets.length; index++) {
          expect(targets[index] - targets[index - 1], lessThanOrEqualTo(0.1));
        }
        harness.finish();
      },
    );

    testWidgets('stale telemetry releases tilt, says why and re-arms auto-on', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.roll = 0;
      await harness.emitRoll(0);
      await harness.run(200);
      expect(harness.session.tiltEnabled, isTrue);

      await harness.run(900, mode: null);
      expect(harness.session.tiltEnabled, isFalse);
      expect(
        harness.session.feedback?.message,
        'Gyro released: telemetry stale',
      );

      await harness.run(100);
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });

    testWidgets(
      'lifecycle paused then resumed keeps tilt off until switched on',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected();
        await harness.emitRoll(0);
        expect(harness.session.tiltEnabled, isTrue);

        tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.paused);
        expect(harness.session.tiltEnabled, isFalse);
        expect(
          harness.session.feedback?.message,
          'Gyro released: app in background',
        );
        // Fresh telemetry while in the background does not switch it on.
        harness.link.emitTelemetry(PendulumMode.stabilize);
        await tester.pump();
        expect(harness.session.tiltEnabled, isFalse);

        // Back in the app it stays released: the phone may be held at any roll now.
        tester.binding.handleAppLifecycleStateChanged(
          AppLifecycleState.resumed,
        );
        harness.link.emitTelemetry(PendulumMode.stabilize);
        await tester.pump();
        await harness.emitRoll(0);
        expect(harness.session.tiltEnabled, isFalse);
        harness.link.sent.clear();
        await harness.run(300);
        expect(harness.link.setTargets, isEmpty);

        harness.session.setTiltControl(true);
        expect(harness.session.tiltEnabled, isTrue);
        harness.finish();
      },
    );

    testWidgets('after a background trip a reconnect leaves the gyro off', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.emitRoll(0);
      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.paused);
      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.resumed);
      expect(harness.session.tiltEnabled, isFalse);

      harness.link.setState(LinkConnectionState.disconnected);
      await tester.pump();
      harness.link.setState(LinkConnectionState.connected);
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      await harness.emitRoll(0);
      // Only a gyro that was on when the link dropped comes back with it.
      expect(harness.session.tiltEnabled, isFalse);
      harness.finish();
    });

    testWidgets('Center keeps auto-on off across a lifecycle round trip', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.emitRoll(0);
      harness.session.centerTarget();
      expect(harness.session.tiltEnabled, isFalse);

      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.paused);
      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.resumed);
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);

      harness.session.setTiltControl(true);
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });
  });

  group('phone orientation', () {
    testWidgets('right edge of the screen down is positive roll in all three', (
      tester,
    ) async {
      for (final orientation in PhoneOrientation.values) {
        final harness = Harness(tester);
        harness.eventOrientation = orientation;
        await harness.startConnected();
        if (orientation != PhoneOrientation.portrait) {
          harness.session.setScreenOrientation(Orientation.landscape);
        }
        await harness.emitRoll(15);
        expect(
          harness.session.tiltRollDegrees,
          closeTo(15, 0.01),
          reason: '$orientation',
        );
        harness.roll = -20;
        await harness.run(1000, mode: null);
        expect(
          harness.session.tiltRollDegrees,
          closeTo(-20, 0.5),
          reason: '$orientation',
        );
        harness.finish();
      }
    });

    testWidgets(
      'a rotation resets the tilt filter and the zero without a jump',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected();
        harness.roll = 0;
        await harness.run(300);
        expect(harness.session.tiltEnabled, isTrue);
        harness.roll = 10;
        await harness.run(500);
        harness.session.setLevel();
        harness.roll = 30;
        await harness.run(1500);
        expect(
          harness.link.setTargets.last.targetCartPositionMeters,
          greaterThan(0.05),
        );

        // Rotate with the phone held at 30 degrees: the zero offset and the filter start over.
        harness.eventOrientation = PhoneOrientation.landscapeLeft;
        harness.session.setScreenOrientation(Orientation.landscape);
        expect(harness.session.tiltRollDegrees, isNull);
        expect(harness.session.tiltTargetMeters, isNull);
        harness.link.sent.clear();
        await harness.run(100);
        expect(harness.session.tiltRollDegrees, closeTo(30, 0.01));
        // The target restarts from the cart (at 0) and glides: no jump to the 30 degree target.
        final first = harness.link.setTargets.first.targetCartPositionMeters!;
        expect(first.abs(), lessThan(0.02));
        harness.finish();
      },
    );

    testWidgets('after a rotation no target is sent until a roll is known', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);
      harness.session.setScreenOrientation(Orientation.landscape);
      harness.link.sent.clear();
      // The phone is flat: no landscape side can be told, so no roll sample yet.
      harness.roll = null;
      harness.sensor.add(AccelerometerEvent(0, 0, 9.81, DateTime(2026)));
      await harness.run(200);
      expect(harness.session.tiltRollDegrees, isNull);
      expect(harness.link.setTargets, isEmpty);
      harness.finish();
    });

    testWidgets('a sample from the wrong orientation is ignored', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.emitRoll(5);
      expect(harness.session.tiltRollDegrees, closeTo(5, 0.01));
      // The phone is already sideways but the screen has not rotated yet: roll would read 90.
      harness.sensor.add(
        _accelerometerEvent(0, PhoneOrientation.landscapeLeft),
      );
      await tester.pump();
      expect(harness.session.tiltRollDegrees, closeTo(5, 0.01));
      harness.finish();
    });

    testWidgets('Set level resets when the screen rotates', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      await harness.emitRoll(10);
      harness.session.setLevel();
      expect(harness.session.tiltRollDegrees, closeTo(0, 0.01));
      harness.eventOrientation = PhoneOrientation.landscapeRight;
      harness.session.setScreenOrientation(Orientation.landscape);
      await harness.emitRoll(10);
      expect(harness.session.tiltRollDegrees, closeTo(10, 0.01));
      harness.finish();
    });
  });

  group('fix round: landscape flip, mode switch, center, status line', () {
    testWidgets('a flip in stabilize never sends a wrong-way target', (
      tester,
    ) async {
      final harness = Harness(tester);
      harness.eventOrientation = PhoneOrientation.landscapeLeft;
      await harness.startConnected();
      harness.session.setScreenOrientation(Orientation.landscape);
      await harness.autoOnThenRoll(15);
      await harness.run(1500);
      expect(harness.session.tiltEnabled, isTrue);
      harness.eventOrientation = PhoneOrientation.landscapeRight;
      harness.link.sent.clear();
      await harness.run(1000);
      final targets = [
        for (final command in harness.link.setTargets)
          command.targetCartPositionMeters!,
      ];
      expect(targets, isNotEmpty);
      expect(targets.every((target) => target >= 0), isTrue);
      expect(harness.session.tiltRollDegrees, closeTo(15, 0.01));
      harness.finish();
    });

    testWidgets('a short glitch on the other side does not flip the side', (
      tester,
    ) async {
      final harness = Harness(tester);
      harness.eventOrientation = PhoneOrientation.landscapeLeft;
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.setScreenOrientation(Orientation.landscape);
      harness.roll = 15;
      await harness.run(300, mode: PendulumMode.idle);
      harness.eventOrientation = PhoneOrientation.landscapeRight;
      await harness.run(100, mode: PendulumMode.idle);
      harness.eventOrientation = PhoneOrientation.landscapeLeft;
      await harness.run(500, mode: PendulumMode.idle);
      expect(harness.session.tiltRollDegrees, closeTo(15, 0.5));
      harness.finish();
    });
  });

  testWidgets('a link switch does not wait for the old link to close', (
    tester,
  ) async {
    final closing = Completer<void>();
    final links = <PendulumLink>[];
    final session = PendulumSession(
      linkFactory: (kind) {
        final link = links.isEmpty
            ? _SlowClosingLink(closing.future)
            : FakeLink();
        links.add(link);
        return link;
      },
      useAccelerometer: false,
    );
    await session.start();
    var switched = false;
    unawaited(session.selectLink(LinkKind.esp32).then((_) => switched = true));
    await tester.pump();
    expect(links.length, 2);
    expect(switched, isTrue);
    closing.complete();
    await tester.pump();
    session.dispose();
  });
}

class _SlowClosingLink extends FakeLink {
  _SlowClosingLink(this.closed);

  final Future<void> closed;

  @override
  Future<void> dispose() async {
    await super.dispose();
    await closed;
  }
}
