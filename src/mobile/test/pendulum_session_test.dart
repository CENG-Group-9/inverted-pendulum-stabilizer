import 'dart:async';
import 'dart:math' as math;

import 'package:flutter/widgets.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/app/command_feedback.dart';
import 'package:pendulum_mobile_app/app/pendulum_session.dart';
import 'package:pendulum_mobile_app/control/target_logic.dart';
import 'package:pendulum_mobile_app/link/pendulum_link.dart';
import 'package:pendulum_mobile_app/protocol/protocol.dart';
import 'package:sensors_plus/sensors_plus.dart';

class FakeLink implements PendulumLink {
  final StreamController<Telemetry> _telemetryController =
      StreamController.broadcast();
  final StreamController<Ack> _ackController = StreamController.broadcast();
  final StreamController<LinkConnectionState> _stateController =
      StreamController.broadcast();
  final List<Command> sent = [];
  bool disposed = false;

  /// False for firmware that sends only the team CSV (no target field).
  bool reportsTarget = true;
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
    unawaited(_ackController.close());
    unawaited(_stateController.close());
  }

  void setState(LinkConnectionState state) {
    _state = state;
    _stateController.add(state);
  }

  /// A null [mode] is a sample from firmware that only sends the four SI values.
  void emitTelemetry(
    PendulumMode? mode, {
    double cartPositionMeters = 0,
    String? fault,
  }) {
    _telemetryController.add(
      Telemetry(
        timeMilliseconds: 0,
        cartPositionMeters: cartPositionMeters,
        cartVelocityMetersPerSecond: 0,
        rodAngleRadians: 0,
        rodAngularVelocityRadiansPerSecond: 0,
        targetCartPositionMeters: reportsTarget ? 0 : null,
        mode: mode,
        controller: ControllerKind.lqr,
        fault: fault,
      ),
    );
  }

  void emitAck(int id, {bool accepted = true, String? reason}) {
    _ackController.add(Ack(id: id, accepted: accepted, reason: reason));
  }

  Iterable<Command> get setTargets =>
      sent.where((command) => command.kind == CommandKind.setTarget);
  Iterable<Command> get emergencyStops =>
      sent.where((command) => command.kind == CommandKind.emergencyStop);
  Iterable<Command> get drives =>
      sent.where((command) => command.kind == CommandKind.drive);

  /// Velocities of the `drive` commands sent so far, in order.
  List<double> get driveVelocities => [
    for (final command in drives) command.velocityMetersPerSecond!,
  ];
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

  /// Starts the session and brings the link up in the given mode (or with no mode at all).
  Future<void> startConnected({
    PendulumMode mode = PendulumMode.stabilize,
    bool unknownMode = false,
  }) async {
    await session.start();
    link.setState(LinkConnectionState.connected);
    link.emitTelemetry(unknownMode ? null : mode);
    await tester.pump();
  }

  /// Advances fake time in 50 ms steps, re-emitting fresh telemetry each step if [mode] is set.
  Future<void> run(
    int milliseconds, {
    PendulumMode? mode = PendulumMode.stabilize,
    bool unknownMode = false,
  }) async {
    for (var elapsed = 0; elapsed < milliseconds; elapsed += 50) {
      now = now.add(const Duration(milliseconds: 50));
      if (unknownMode) {
        link.emitTelemetry(null);
      } else if (mode != null) {
        link.emitTelemetry(mode);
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
  group('display target', () {
    double? lastSentTarget(Harness harness) =>
        harness.link.setTargets.last.targetCartPositionMeters;

    testWidgets(
      'without a reported target the twin shows the last sent set_target while balancing',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected();
        harness.link.reportsTarget = false;
        await harness.autoOnThenRoll(20);
        await harness.run(1000);
        expect(harness.session.tiltEnabled, isTrue);
        expect(harness.link.setTargets, isNotEmpty);
        expect(harness.session.telemetry?.targetCartPositionMeters, isNull);
        expect(harness.session.displayTargetMeters, isNotNull);
        expect(harness.session.displayTargetMeters, lastSentTarget(harness));
        expect(harness.session.displayTargetMeters, isNot(0));

        harness.link.setState(LinkConnectionState.disconnected);
        await tester.pump();
        expect(harness.session.displayTargetMeters, isNull);
        harness.finish();
      },
    );

    testWidgets('a target the device reports wins over the sent one', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.autoOnThenRoll(20);
      await harness.run(1000);
      expect(lastSentTarget(harness), isNot(0));
      expect(harness.session.displayTargetMeters, 0);
      harness.finish();
    });

    testWidgets('idle shows no target, not even after Center', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.link.reportsTarget = false;
      await harness.run(100, mode: PendulumMode.idle);
      harness.session.centerTarget();
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.link.setTargets, isNotEmpty);
      expect(harness.session.displayTargetMeters, isNull);
      harness.finish();
    });

    testWidgets('a new balancing stint starts without the old target', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.link.reportsTarget = false;
      await harness.autoOnThenRoll(20);
      await harness.run(1000);
      expect(harness.session.displayTargetMeters, isNotNull);

      harness.roll = null;
      await harness.run(100, mode: PendulumMode.idle);
      expect(harness.session.displayTargetMeters, isNull);
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.displayTargetMeters, isNull);
      harness.finish();
    });

    testWidgets('firmware without a mode shows the sent target', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.link.reportsTarget = false;
      await harness.run(100, unknownMode: true);
      harness.session.startHold(HoldDirection.right);
      await harness.run(300, unknownMode: true);
      harness.session.stopHold();
      expect(harness.link.setTargets, isNotEmpty);
      expect(harness.session.displayTargetMeters, lastSentTarget(harness));
      expect(harness.session.displayTargetMeters, greaterThan(0));
      harness.finish();
    });
  });

  group('display target, review follow-ups', () {
    double? lastSentTarget(Harness harness) =>
        harness.link.setTargets.last.targetCartPositionMeters;

    Future<Harness> modelessWithTarget(WidgetTester tester) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.link.reportsTarget = false;
      await harness.run(100, unknownMode: true);
      harness.session.startHold(HoldDirection.right);
      await harness.run(300, unknownMode: true);
      harness.session.stopHold();
      expect(harness.session.displayTargetMeters, greaterThan(0));
      return harness;
    }

    testWidgets('Stop ends the shown target on firmware without a mode', (
      tester,
    ) async {
      final harness = await modelessWithTarget(tester);
      harness.session.stop();
      await harness.run(100, unknownMode: true);
      expect(harness.session.displayTargetMeters, isNull);
      harness.finish();
    });

    testWidgets(
      'the emergency stop ends the shown target on firmware without a mode',
      (tester) async {
        final harness = await modelessWithTarget(tester);
        harness.session.emergencyStop();
        await tester.pump();
        expect(harness.link.emergencyStops, isNotEmpty);
        expect(harness.session.displayTargetMeters, isNull);
        harness.finish();
      },
    );

    testWidgets('a rejected set_target is not shown', (tester) async {
      final harness = await modelessWithTarget(tester);
      harness.link.emitAck(
        harness.link.setTargets.last.id,
        accepted: false,
        reason: 'bad_value',
      );
      await tester.pump();
      expect(harness.session.displayTargetMeters, isNull);
      harness.finish();
    });

    testWidgets('a reconnect does not bring back the old target', (
      tester,
    ) async {
      final harness = await modelessWithTarget(tester);
      harness.link.setState(LinkConnectionState.disconnected);
      await tester.pump();
      harness.link.setState(LinkConnectionState.connected);
      harness.link.emitTelemetry(null);
      await tester.pump();
      expect(harness.session.displayTargetMeters, isNull);
      harness.finish();
    });

    testWidgets('switching links does not carry the target over', (
      tester,
    ) async {
      final harness = await modelessWithTarget(tester);
      await harness.session.selectLink(LinkKind.esp32);
      harness.link.reportsTarget = false;
      harness.link.setState(LinkConnectionState.connected);
      harness.link.emitTelemetry(null);
      await tester.pump();
      expect(harness.session.displayTargetMeters, isNull);
      harness.finish();
    });

    testWidgets('a new hold in balancing continues from the sent target', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.link.reportsTarget = false;
      await harness.run(100);
      harness.session.startHold(HoldDirection.right);
      await harness.run(500);
      harness.session.stopHold();
      final firstTarget = lastSentTarget(harness)!;
      expect(firstTarget, greaterThan(0.05));
      // The cart (reported at 0) has not followed yet; the next hold must not jump back to it.
      harness.link.sent.clear();
      harness.session.startHold(HoldDirection.right);
      await harness.run(50);
      harness.session.stopHold();
      expect(
        harness.link.setTargets.first.targetCartPositionMeters,
        greaterThanOrEqualTo(firstTarget),
      );
      harness.finish();
    });
  });

  group('emergency stop', () {
    testWidgets('is delivered after connect and retried until acked', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.session.start();
      expect(harness.link.connectionState, LinkConnectionState.disconnected);

      harness.session.emergencyStop();
      expect(harness.link.emergencyStops, isEmpty);
      expect(harness.session.emergencyStopState, EmergencyStopState.pending);

      harness.link.setState(LinkConnectionState.connected);
      await tester.pump();
      expect(harness.link.sent.first.kind, CommandKind.emergencyStop);
      final id = harness.link.sent.first.id;

      await harness.run(600, mode: null);
      expect(harness.link.emergencyStops.length, greaterThan(2));
      expect(
        harness.link.emergencyStops.every((command) => command.id == id),
        isTrue,
      );

      harness.link.emitAck(id);
      await tester.pump();
      expect(
        harness.session.emergencyStopState,
        EmergencyStopState.acknowledged,
      );
      final countAfterAck = harness.link.emergencyStops.length;
      await harness.run(600, mode: null);
      expect(harness.link.emergencyStops.length, countAfterAck);
      harness.finish();
    });

    testWidgets('gives up after ten unacknowledged sends', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.emergencyStop();
      await harness.run(3000);
      expect(
        harness.link.emergencyStops.length,
        PendulumSession.emergencyMaxAttempts,
      );
      expect(harness.session.emergencyStopState, EmergencyStopState.failed);
      expect(
        harness.session.feedback?.status,
        CommandFeedbackStatus.unconfirmed,
      );
      harness.finish();
    });

    testWidgets('blocks other commands while it is still pending', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.session.start();
      harness.session.emergencyStop();
      harness.link.setState(LinkConnectionState.connected);
      harness.session.swingUp();
      harness.session.stop();
      await tester.pump();
      expect(harness.link.sent.map((command) => command.kind), [
        CommandKind.emergencyStop,
      ]);
      harness.finish();
    });
  });

  group('emergency stop feedback and blocking', () {
    testWidgets(
      'a blocked tap does not overwrite the in-flight EMERGENCY STOP line',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected();
        harness.session.emergencyStop();
        final id = harness.link.emergencyStops.first.id;
        harness.session.reportBlocked('Swing-up', 'Not connected');
        expect(harness.session.feedback?.label, 'EMERGENCY STOP');
        expect(harness.session.feedback?.status, CommandFeedbackStatus.sent);

        harness.link.emitAck(id);
        await tester.pump();
        expect(harness.session.feedback?.label, 'EMERGENCY STOP');
        expect(
          harness.session.feedback?.status,
          CommandFeedbackStatus.accepted,
        );

        // Still shown after the blocked-message duration.
        await tester.pump(PendulumSession.blockedMessageDuration * 2);
        expect(harness.session.feedback?.label, 'EMERGENCY STOP');

        // Once acked, a blocked tap explains itself again.
        harness.session.reportBlocked('Swing-up', 'Not connected');
        expect(harness.session.feedback?.status, CommandFeedbackStatus.blocked);
        expect(harness.session.feedback?.message, 'Not connected');
        await tester.pump(PendulumSession.blockedMessageDuration * 2);
        harness.finish();
      },
    );

    testWidgets('blockedReason explains every action while e-stop is pending', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      expect(harness.session.blockedReason(ControlAction.stop), isNull);
      harness.session.emergencyStop();
      for (final action in ControlAction.values) {
        expect(
          harness.session.blockedReason(action),
          'Sending emergency stop, please wait',
          reason: '$action',
        );
      }
      harness.link.emitAck(harness.link.emergencyStops.first.id);
      await tester.pump();
      expect(harness.session.blockedReason(ControlAction.stop), isNull);
      harness.finish();
    });

    testWidgets('reportBlocked and selectLink are inert after dispose', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.dispose();
      harness.session.reportBlocked('Swing-up', 'Not connected');
      await harness.session.selectLink(LinkKind.esp32);
      expect(harness.links.length, 1);
      await tester.pump(PendulumSession.blockedMessageDuration * 2);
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
      await harness.startConnected(mode: PendulumMode.idle);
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

    testWidgets('Center sends in idle and stabilize, not in swing_up', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.swingUp);
      harness.session.centerTarget();
      expect(harness.link.setTargets, isEmpty);

      harness.link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      harness.session.centerTarget();
      expect(harness.link.setTargets.length, 1);

      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      harness.session.centerTarget();
      expect(harness.link.setTargets.length, 2);
      harness.finish();
    });
  });

  group('cart movement permission', () {
    testWidgets('moves are allowed in idle, blocked in swing_up and fault', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      await harness.emitRoll(0);
      // The gyro turned on by itself in idle; the user switches it off for this check.
      harness.session.setTiltControl(false);
      const actions = [
        ControlAction.holdMove,
        ControlAction.centerTarget,
        ControlAction.tilt,
      ];
      for (final action in actions) {
        expect(harness.session.blockedReason(action), isNull);
      }

      harness.link.emitTelemetry(PendulumMode.swingUp);
      await tester.pump();
      for (final action in actions) {
        expect(harness.session.blockedReason(action), 'Swing-up in progress');
      }

      harness.link.emitTelemetry(PendulumMode.fault);
      await tester.pump();
      expect(
        harness.session.blockedReason(ControlAction.holdMove),
        'Press Stop first',
      );
      harness.link.emitTelemetry(PendulumMode.emergencyStop);
      await tester.pump();
      expect(
        harness.session.blockedReason(ControlAction.centerTarget),
        'Press Stop first',
      );
      harness.finish();
    });

    testWidgets('Left/Right do not start while an e-stop is not cleared', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.emergencyStop();
      harness.session.startHold(HoldDirection.left);
      expect(harness.session.holdDirection, HoldDirection.none);

      harness.link.emitAck(harness.link.emergencyStops.first.id);
      await tester.pump();
      harness.session.startHold(HoldDirection.left);
      expect(harness.session.holdDirection, HoldDirection.none);
      expect(
        harness.session.blockedReason(ControlAction.holdMove),
        'Press Stop first',
      );

      harness.session.stop();
      harness.link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      harness.session.startHold(HoldDirection.left);
      expect(harness.session.holdDirection, HoldDirection.left);
      harness.finish();
    });

    testWidgets('holding Left in idle drives the belt, not the target', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startHold(HoldDirection.left);
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.link.setTargets, isEmpty);
      expect(harness.link.driveVelocities, isNotEmpty);
      expect(harness.link.driveVelocities.first, lessThan(0));
      harness.finish();
    });
  });

  group('Hold upright toggle', () {
    testWidgets('in stabilize it sends idle labelled Hold upright off', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.stabilize);
      harness.session.holdUpright();
      expect(harness.link.sent.single.kind, CommandKind.idle);
      expect(harness.session.feedback?.label, 'Hold upright off');
      harness.finish();
    });

    testWidgets('in swing_up it sends idle', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.swingUp);
      harness.session.holdUpright();
      expect(harness.link.sent.single.kind, CommandKind.idle);
      harness.finish();
    });

    testWidgets('in idle it sends hold_upright', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.holdUpright();
      expect(harness.link.sent.single.kind, CommandKind.holdUpright);
      expect(harness.session.feedback?.label, 'Hold upright');
      harness.finish();
    });

    testWidgets('is blocked after an acknowledged e-stop until Stop', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.stabilize);
      harness.session.emergencyStop();
      harness.link.emitAck(harness.link.emergencyStops.first.id);
      await tester.pump();
      expect(
        harness.session.emergencyStopState,
        EmergencyStopState.acknowledged,
      );
      harness.link.sent.clear();
      harness.session.holdUpright();
      expect(harness.link.sent, isEmpty);
      expect(
        harness.session.blockedReason(ControlAction.holdUpright),
        'Press Stop first',
      );

      harness.session.stop();
      harness.link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      harness.link.sent.clear();
      harness.session.holdUpright();
      expect(harness.link.sent.single.kind, CommandKind.holdUpright);
      harness.finish();
    });

    testWidgets('is blocked when telemetry shows emergency_stop or fault', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.emergencyStop);
      harness.session.holdUpright();
      expect(harness.link.sent, isEmpty);
      expect(
        harness.session.blockedReason(ControlAction.holdUpright),
        'Press Stop first',
      );
      harness.link.emitTelemetry(PendulumMode.fault);
      await tester.pump();
      harness.session.holdUpright();
      expect(harness.link.sent, isEmpty);
      harness.finish();
    });

    testWidgets('is blocked without fresh telemetry', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.stabilize);
      await harness.run(700, mode: null);
      expect(
        harness.session.blockedReason(ControlAction.holdUpright),
        'No telemetry',
      );
      harness.link.sent.clear();
      harness.session.holdUpright();
      expect(harness.link.sent, isEmpty);
      harness.finish();
    });

    testWidgets('is blocked before any telemetry arrives', (tester) async {
      final harness = Harness(tester);
      await harness.session.start();
      harness.link.setState(LinkConnectionState.connected);
      await tester.pump();
      expect(
        harness.session.blockedReason(ControlAction.holdUpright),
        'No telemetry',
      );
      harness.finish();
    });

    testWidgets('while an e-stop is pending nothing else is sent', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.stabilize);
      harness.session.emergencyStop();
      harness.link.sent.clear();
      harness.session.holdUpright();
      expect(
        harness.link.sent.where(
          (command) => command.kind != CommandKind.emergencyStop,
        ),
        isEmpty,
      );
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

    testWidgets('turns on by itself in idle and drives the belt', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      await harness.autoOnThenRoll(10);
      expect(harness.session.tiltEnabled, isTrue);
      harness.link.sent.clear();
      await harness.run(300, mode: PendulumMode.idle);
      expect(harness.session.tiltEnabled, isTrue);
      expect(harness.link.drives, isNotEmpty);
      expect(harness.link.setTargets, isEmpty);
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
      expect(harness.link.drives, isEmpty);
      harness.finish();
    });

    testWidgets('stays off after Stop and after an emergency stop plus Stop', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.roll = 0;
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);

      harness.session.stop();
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      await harness.run(300, mode: PendulumMode.idle);
      expect(harness.session.tiltEnabled, isFalse);

      harness.session.setTiltControl(true);
      expect(harness.session.tiltEnabled, isTrue);
      harness.session.emergencyStop();
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.link.emitTelemetry(PendulumMode.emergencyStop);
      await tester.pump();
      harness.session.stop();
      await harness.run(300, mode: PendulumMode.idle);
      expect(harness.session.tiltEnabled, isFalse);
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

    testWidgets('switch-on starts at the cart position and ramps to the tilt', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.link.emitTelemetry(
        PendulumMode.stabilize,
        cartPositionMeters: -0.3,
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

    testWidgets('an emergency stop releases tilt and it stays off', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);

      harness.session.emergencyStop();
      expect(harness.session.tiltEnabled, isFalse);
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.link.emitAck(harness.link.emergencyStops.first.id);
      await tester.pump();
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      expect(
        harness.session.blockedReason(ControlAction.tilt),
        'Press Stop first',
      );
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

    testWidgets('a pending or acknowledged e-stop sends no set_target', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.autoOnThenRoll(15);
      await harness.run(200);
      expect(harness.session.tiltEnabled, isTrue);

      harness.session.emergencyStop();
      harness.link.sent.clear();
      await harness.run(500);
      expect(harness.session.emergencyStopState, EmergencyStopState.pending);
      expect(harness.link.setTargets.length, 0);

      harness.link.emitAck(harness.link.emergencyStops.first.id);
      await tester.pump();
      harness.link.sent.clear();
      await harness.run(500);
      expect(
        harness.session.emergencyStopState,
        EmergencyStopState.acknowledged,
      );
      expect(harness.link.setTargets.length, 0);
      expect(harness.session.tiltEnabled, isFalse);
      harness.finish();
    });

    testWidgets('a failed e-stop blocks auto-on and manual switch-on', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.emergencyStop();
      await harness.run(3000);
      expect(harness.session.emergencyStopState, EmergencyStopState.failed);

      await harness.emitRoll(0);
      expect(harness.session.tiltSensorStatus, TiltSensorStatus.available);
      expect(harness.session.tiltEnabled, isFalse);
      expect(
        harness.session.blockedReason(ControlAction.tilt),
        'Press Stop first',
      );
      harness.session.setTiltControl(true);
      expect(harness.session.tiltEnabled, isFalse);
      expect(harness.session.feedback?.message, 'Press Stop first');

      // After Stop the gyro stays off until it is switched on by hand.
      harness.session.stop();
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.session.setTiltControl(true);
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });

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

  group('firmware that sends only the four SI values (mode unknown)', () {
    testWidgets('Left, Right and Center are not gated by the mode', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.link.emitTelemetry(null, cartPositionMeters: 0.1);
      await tester.pump();

      expect(harness.session.canMoveCart, isTrue);
      expect(harness.session.blockedReason(ControlAction.holdMove), isNull);
      expect(harness.session.blockedReason(ControlAction.centerTarget), isNull);

      harness.session.startHold(HoldDirection.right);
      await harness.run(500, unknownMode: true);
      expect(harness.session.holdDirection, HoldDirection.right);
      final targets = harness.link.setTargets
          .map((command) => command.targetCartPositionMeters!)
          .toList();
      expect(targets, isNotEmpty);
      // The hold starts from the cart position and moves right at the hold speed.
      expect(targets.first, closeTo(0.1, 0.02));
      expect(targets.last, greaterThan(targets.first));
      harness.session.stopHold();

      harness.link.sent.clear();
      harness.session.centerTarget();
      expect(harness.link.setTargets.single.targetCartPositionMeters, 0);
      harness.finish();
    });

    testWidgets('tilt turns on by itself, can be switched off and on', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.roll = 0;
      await harness.emitRoll(0);
      await harness.run(500, unknownMode: true);
      expect(harness.session.isStabilizing, isFalse);
      expect(harness.session.tiltEnabled, isTrue);
      harness.link.sent.clear();
      await harness.run(300, unknownMode: true);
      expect(harness.session.tiltEnabled, isTrue);
      expect(harness.link.setTargets, isNotEmpty);

      harness.session.setTiltControl(false);
      expect(harness.session.tiltEnabled, isFalse);
      expect(harness.session.blockedReason(ControlAction.tilt), isNull);
      await harness.run(300, unknownMode: true);
      expect(harness.session.tiltEnabled, isFalse);
      harness.session.setTiltControl(true);
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });

    testWidgets('Hold upright always sends hold_upright', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.session.holdUpright();
      harness.session.holdUpright();
      expect(harness.link.sent.map((command) => command.kind), [
        CommandKind.holdUpright,
        CommandKind.holdUpright,
      ]);
      harness.finish();
    });

    testWidgets('stale telemetry still blocks the cart buttons', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      expect(harness.session.canMoveCart, isTrue);
      harness.now = harness.now.add(const Duration(milliseconds: 600));
      expect(harness.session.canMoveCart, isFalse);
      expect(
        harness.session.blockedReason(ControlAction.holdUpright),
        'No telemetry',
      );
      harness.finish();
    });

    testWidgets('a known mode still gates the buttons', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.swingUp);
      expect(harness.session.canMoveCart, isFalse);
      harness.link.emitTelemetry(PendulumMode.fault);
      await tester.pump();
      expect(harness.session.canMoveCart, isFalse);
      harness.finish();
    });
  });

  group('commands without acks', () {
    testWidgets(
      'the line says "Sent" first, then "no confirmation" after 1 s',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected(unknownMode: true);
        harness.session.swingUp();
        expect(harness.session.feedback?.label, 'Swing-up');
        expect(harness.session.feedback?.status, CommandFeedbackStatus.sent);

        await tester.pump(const Duration(milliseconds: 900));
        expect(harness.session.feedback?.status, CommandFeedbackStatus.sent);
        await tester.pump(const Duration(milliseconds: 200));
        expect(
          harness.session.feedback?.status,
          CommandFeedbackStatus.unconfirmed,
        );
        harness.finish();
      },
    );

    testWidgets('an ack inside the second keeps the normal path', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.session.swingUp();
      harness.link.emitAck(harness.link.sent.last.id);
      await tester.pump(const Duration(seconds: 2));
      expect(harness.session.feedback?.status, CommandFeedbackStatus.accepted);
      harness.finish();
    });

    testWidgets('a late ack still turns an unconfirmed line into accepted', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.session.swingUp();
      await tester.pump(const Duration(seconds: 2));
      expect(
        harness.session.feedback?.status,
        CommandFeedbackStatus.unconfirmed,
      );
      harness.link.emitAck(harness.link.sent.last.id);
      await tester.pump();
      expect(harness.session.feedback?.status, CommandFeedbackStatus.accepted);
      harness.finish();
    });

    testWidgets('a newer command restarts the one-second wait', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.session.swingUp();
      await tester.pump(const Duration(milliseconds: 800));
      harness.session.stop();
      await tester.pump(const Duration(milliseconds: 800));
      expect(harness.session.feedback?.label, 'Stop');
      expect(harness.session.feedback?.status, CommandFeedbackStatus.sent);
      await tester.pump(const Duration(milliseconds: 300));
      expect(
        harness.session.feedback?.status,
        CommandFeedbackStatus.unconfirmed,
      );
      harness.finish();
    });

    testWidgets('emergency stop gives up after ten sends and says so', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.session.emergencyStop();
      await harness.run(500, unknownMode: true);
      // Still retrying, the line stays on "Sent" (no one-second "no confirmation" for e-stop).
      expect(harness.session.feedback?.status, CommandFeedbackStatus.sent);

      await harness.run(2500, unknownMode: true);
      expect(
        harness.link.emergencyStops.length,
        PendulumSession.emergencyMaxAttempts,
      );
      expect(harness.session.emergencyStopState, EmergencyStopState.failed);
      expect(harness.session.feedback?.label, emergencyStopLabel);
      expect(
        harness.session.feedback?.status,
        CommandFeedbackStatus.unconfirmed,
      );

      // It gave up: no more sends.
      final sends = harness.link.emergencyStops.length;
      await harness.run(1000, unknownMode: true);
      expect(harness.link.emergencyStops.length, sends);
      harness.finish();
    });

    testWidgets('an ack for the emergency stop still ends the retries', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.session.emergencyStop();
      await harness.run(400, unknownMode: true);
      harness.link.emitAck(harness.link.emergencyStops.first.id);
      await tester.pump();
      expect(
        harness.session.emergencyStopState,
        EmergencyStopState.acknowledged,
      );
      expect(harness.session.feedback?.status, CommandFeedbackStatus.accepted);
      harness.finish();
    });
  });

  group('after the emergency stop gave up', () {
    Future<Harness> giveUp(WidgetTester tester) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.roll = 0;
      await harness.emitRoll(0);
      harness.session.emergencyStop();
      await harness.run(3000, unknownMode: true);
      expect(harness.session.emergencyStopState, EmergencyStopState.failed);
      return harness;
    }

    testWidgets('movement and hold_upright stay blocked until Stop', (
      tester,
    ) async {
      final harness = await giveUp(tester);
      expect(harness.session.canMoveCart, isFalse);
      for (final action in [
        ControlAction.holdMove,
        ControlAction.centerTarget,
        ControlAction.holdUpright,
        ControlAction.tilt,
      ]) {
        expect(
          harness.session.blockedReason(action),
          'Press Stop first',
          reason: '$action',
        );
      }
      final sentBefore = harness.link.sent.length;
      harness.session.startHold(HoldDirection.right);
      harness.session.centerTarget();
      harness.session.holdUpright();
      harness.session.setTiltControl(true);
      await harness.run(500, unknownMode: true);
      expect(harness.session.holdDirection, HoldDirection.none);
      expect(harness.session.tiltEnabled, isFalse);
      expect(harness.link.sent.length, sentBefore);

      harness.session.stop();
      await harness.run(100, unknownMode: true);
      expect(harness.session.emergencyStopState, EmergencyStopState.none);
      expect(harness.session.canMoveCart, isTrue);
      harness.link.sent.clear();
      harness.session.startHold(HoldDirection.right);
      await harness.run(300, unknownMode: true);
      expect(harness.link.setTargets, isNotEmpty);
      harness.session.stopHold();
      harness.session.holdUpright();
      expect(harness.link.sent.last.kind, CommandKind.holdUpright);
      harness.finish();
    });

    testWidgets('a late ack for the last e-stop confirms it', (tester) async {
      final harness = await giveUp(tester);
      harness.link.emitAck(harness.link.emergencyStops.last.id);
      await tester.pump();
      expect(
        harness.session.emergencyStopState,
        EmergencyStopState.acknowledged,
      );
      expect(harness.session.feedback?.status, CommandFeedbackStatus.accepted);
      // Still not cleared: only Stop releases it.
      expect(harness.session.canMoveCart, isFalse);
      harness.finish();
    });

    testWidgets('an ack for some other id does not', (tester) async {
      final harness = await giveUp(tester);
      harness.link.emitAck(harness.link.emergencyStops.last.id + 50);
      await tester.pump();
      expect(harness.session.emergencyStopState, EmergencyStopState.failed);
      harness.finish();
    });
  });

  group('faults and broken samples', () {
    testWidgets('a fault alone blocks movement even with an unknown mode', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.link.emitTelemetry(null, fault: 'rod_fell');
      await tester.pump();
      expect(harness.session.canMoveCart, isFalse);
      for (final action in [
        ControlAction.holdMove,
        ControlAction.centerTarget,
        ControlAction.holdUpright,
      ]) {
        expect(
          harness.session.blockedReason(action),
          'Fault: rod_fell — press Stop',
          reason: '$action',
        );
      }
      harness.session.startHold(HoldDirection.left);
      expect(harness.session.holdDirection, HoldDirection.none);

      // A sample without the fault (cleared by idle / Stop) unblocks it.
      harness.link.emitTelemetry(null);
      await tester.pump();
      expect(harness.session.canMoveCart, isTrue);
      harness.finish();
    });

    testWidgets('a non-finite accelerometer sample never reaches set_target', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      await harness.autoOnThenRoll(20);
      await harness.run(500);
      expect(harness.session.tiltEnabled, isTrue);
      harness.sensor.add(
        AccelerometerEvent(double.nan, 0, 9.81, DateTime(2026)),
      );
      await harness.run(500);
      expect(harness.link.setTargets, isNotEmpty);
      for (final command in harness.link.setTargets) {
        expect(command.targetCartPositionMeters!.isFinite, isTrue);
      }
      harness.finish();
    });
  });

  group('direct drive in idle', () {
    testWidgets('Left held sends drive at 20 Hz with -speed, release sends 0', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.link.sent.clear();
      harness.session.startHold(HoldDirection.left);
      await harness.run(1000, mode: PendulumMode.idle);

      final held = harness.link.driveVelocities;
      expect(held.length, inInclusiveRange(19, 21));
      expect(held.every((velocity) => velocity == -0.2), isTrue);
      final ids = [for (final command in harness.link.drives) command.id];
      expect(ids.toSet().length, ids.length);
      expect(harness.link.setTargets, isEmpty);

      harness.session.stopHold();
      expect(harness.link.driveVelocities.length, held.length + 1);
      expect(harness.link.driveVelocities.last, 0);
      await harness.run(500, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities.length, held.length + 1);
      expect(harness.session.holdDirection, HoldDirection.none);
      harness.finish();
    });

    testWidgets('Right drives positive; the chosen speed is used', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      expect(harness.session.driveSpeedMetersPerSecond, 0.2);
      harness.session.setDriveSpeed(0.25);
      expect(harness.session.driveSpeedMetersPerSecond, 0.2);
      harness.session.setDriveSpeed(0.3);
      harness.session.startHold(HoldDirection.right);
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities, isNotEmpty);
      expect(harness.link.driveVelocities.every((v) => v == 0.3), isTrue);
      harness.session.stopHold();
      harness.session.setDriveSpeed(0.1);
      harness.session.startHold(HoldDirection.right);
      await harness.run(100, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities.last, 0.1);
      harness.finish();
    });

    testWidgets('the speed toward a rail end fades to 0 near the soft limit', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);

      final halfFade = targetLimitMeters - driveEndFadeDistanceMeters(0.2) / 2;
      Future<void> holdAt(
        HoldDirection direction,
        double positionMeters,
      ) async {
        harness.session.startHold(direction);
        harness.link.sent.clear();
        for (var step = 0; step < 3; step++) {
          harness.now = harness.now.add(const Duration(milliseconds: 50));
          harness.link.emitTelemetry(
            PendulumMode.idle,
            cartPositionMeters: positionMeters,
          );
          await tester.pump(const Duration(milliseconds: 50));
        }
        harness.session.stopHold();
      }

      // Halfway through the fade zone of 0.2 m/s: half speed toward the end.
      await holdAt(HoldDirection.right, halfFade);
      expect(harness.link.driveVelocities.first, closeTo(0.1, 1e-9));
      // At the soft limit the speed toward the end is 0, so nothing is sent.
      await holdAt(HoldDirection.right, 0.378);
      expect(
        harness.link.drives.where((c) => c.velocityMetersPerSecond != 0),
        isEmpty,
      );
      // Away from the end the speed is not reduced.
      await holdAt(HoldDirection.left, halfFade);
      expect(harness.link.driveVelocities.first, -0.2);
      harness.finish();
    });

    testWidgets('blocked states start no drive and send nothing', (
      tester,
    ) async {
      final cases = <String, PendulumMode>{
        'swing_up': PendulumMode.swingUp,
        'fault': PendulumMode.fault,
        'emergency_stop': PendulumMode.emergencyStop,
      };
      for (final entry in cases.entries) {
        final harness = Harness(tester);
        await harness.startConnected(mode: entry.value);
        harness.session.startHold(HoldDirection.left);
        await harness.run(300, mode: entry.value);
        expect(
          harness.session.holdDirection,
          HoldDirection.none,
          reason: entry.key,
        );
        expect(harness.link.sent, isEmpty, reason: entry.key);
        harness.finish();
      }

      // A fault flag with a known idle mode also blocks.
      final fault = Harness(tester);
      await fault.startConnected(mode: PendulumMode.idle);
      fault.link.emitTelemetry(PendulumMode.idle, fault: 'limit_switch_left');
      await tester.pump();
      fault.session.startHold(HoldDirection.left);
      expect(fault.session.holdDirection, HoldDirection.none);
      expect(fault.link.sent, isEmpty);
      fault.finish();

      // Acknowledged e-stop, even when telemetry still says idle.
      final estop = Harness(tester);
      await estop.startConnected(mode: PendulumMode.idle);
      estop.session.emergencyStop();
      estop.link.emitAck(estop.link.emergencyStops.first.id);
      await tester.pump();
      estop.link.sent.clear();
      estop.session.startHold(HoldDirection.left);
      await estop.run(300, mode: PendulumMode.idle);
      expect(estop.link.sent, isEmpty);
      estop.finish();

      // No telemetry yet.
      final silent = Harness(tester);
      await silent.session.start();
      silent.link.setState(LinkConnectionState.connected);
      await tester.pump();
      silent.session.startHold(HoldDirection.left);
      await silent.run(300, mode: null);
      expect(silent.link.sent, isEmpty);
      silent.finish();

      // Link down.
      final offline = Harness(tester);
      await offline.startConnected(mode: PendulumMode.idle);
      offline.link.setState(LinkConnectionState.disconnected);
      await tester.pump();
      offline.session.startHold(HoldDirection.left);
      await offline.run(300, mode: PendulumMode.idle);
      expect(offline.session.holdDirection, HoldDirection.none);
      expect(offline.link.sent, isEmpty);
      offline.finish();
    });

    testWidgets('stale telemetry stops a running drive with one drive 0', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startHold(HoldDirection.right);
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities.last, 0.2);
      final before = harness.link.driveVelocities.length;
      await harness.run(1000, mode: null);
      expect(harness.session.holdDirection, HoldDirection.none);
      final after = harness.link.driveVelocities;
      expect(after.last, 0);
      expect(after.where((v) => v == 0).length, 1);
      // The drive kept going only until the telemetry went stale (500 ms), then stopped.
      expect(after.length, lessThanOrEqualTo(before + 12));
      harness.finish();
    });

    testWidgets('a disconnect stops the drive and sends no more', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startHold(HoldDirection.right);
      await harness.run(200, mode: PendulumMode.idle);
      harness.link.setState(LinkConnectionState.disconnected);
      await tester.pump();
      expect(harness.session.holdDirection, HoldDirection.none);
      harness.link.sent.clear();
      await harness.run(300, mode: PendulumMode.idle);
      expect(harness.link.sent, isEmpty);
      harness.finish();
    });

    testWidgets('lifecycle pause during a drive sends 0', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startHold(HoldDirection.left);
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities.last, -0.2);
      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.paused);
      expect(harness.link.driveVelocities.last, 0);
      expect(harness.session.holdDirection, HoldDirection.none);
      final count = harness.link.driveVelocities.length;
      await harness.run(300, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities.length, count);
      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.resumed);
      harness.finish();
    });

    testWidgets('emergency stop goes out first, then a drive 0', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startHold(HoldDirection.left);
      await harness.run(200, mode: PendulumMode.idle);
      harness.link.sent.clear();
      harness.session.emergencyStop();
      expect(harness.link.sent.map((command) => command.kind), [
        CommandKind.emergencyStop,
        CommandKind.drive,
      ]);
      expect(harness.link.driveVelocities.single, 0);
      expect(harness.session.holdDirection, HoldDirection.none);
      harness.finish();
    });

    testWidgets('Stop releases the drive before sending idle', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startHold(HoldDirection.left);
      await harness.run(200, mode: PendulumMode.idle);
      harness.link.sent.clear();
      harness.session.stop();
      expect(harness.link.sent.map((command) => command.kind), [
        CommandKind.drive,
        CommandKind.idle,
      ]);
      expect(harness.link.driveVelocities.single, 0);
      harness.finish();
    });

    testWidgets('switching the link releases the drive on the old link', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startHold(HoldDirection.left);
      await harness.run(100, mode: PendulumMode.idle);
      final oldLink = harness.link;
      unawaited(harness.session.selectLink(LinkKind.esp32));
      await tester.pump();
      expect(oldLink.driveVelocities.last, 0);
      expect(harness.session.holdDirection, HoldDirection.none);
      harness.finish();
    });

    testWidgets('idle to stabilize while driving stops the drive', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startHold(HoldDirection.left);
      await harness.run(200, mode: PendulumMode.idle);
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      expect(harness.link.driveVelocities.last, 0);
      expect(harness.session.holdDirection, HoldDirection.none);
      harness.link.sent.clear();
      await harness.run(300);
      expect(harness.link.drives, isEmpty);
      harness.finish();
    });

    testWidgets('Hold upright from idle stops a running drive first', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startHold(HoldDirection.left);
      await harness.run(200, mode: PendulumMode.idle);
      harness.link.sent.clear();
      harness.session.holdUpright();
      expect(harness.link.sent.map((command) => command.kind), [
        CommandKind.drive,
        CommandKind.holdUpright,
      ]);
      expect(harness.link.driveVelocities.single, 0);
      harness.finish();
    });

    testWidgets('in stabilize Left still moves the target, never the belt', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.link.sent.clear();
      harness.session.startHold(HoldDirection.left);
      await harness.run(500);
      expect(harness.link.setTargets.length, greaterThan(5));
      final targets = [
        for (final command in harness.link.setTargets)
          command.targetCartPositionMeters!,
      ];
      expect(targets.last, lessThan(targets.first));
      expect(harness.link.drives, isEmpty);
      harness.session.stopHold();
      expect(harness.link.drives, isEmpty);
      harness.finish();
    });

    testWidgets('tilt in idle maps the roll to a drive speed', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.roll = 15;
      await harness.emitRoll(15);
      harness.session.setTiltControl(true);
      expect(harness.session.tiltEnabled, isTrue);
      harness.link.sent.clear();
      await harness.run(500, mode: PendulumMode.idle);

      // (15 - 4) / (25 - 4) of the 0.2 m/s full scale.
      final expected = 11 / 21 * 0.2;
      expect(harness.link.driveVelocities, isNotEmpty);
      expect(
        harness.link.driveVelocities.every((v) => (v - expected).abs() < 1e-4),
        isTrue,
      );
      expect(
        harness.session.tiltDriveVelocityMetersPerSecond,
        closeTo(expected, 1e-4),
      );
      expect(harness.link.setTargets, isEmpty);

      // Full tilt the other way uses the chosen full-scale speed.
      harness.session.setDriveSpeed(0.3);
      harness.roll = -40;
      await harness.run(1000, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities.last, closeTo(-0.3, 1e-3));

      // Level again: one zero, then silence.
      final zerosBefore = harness.link.driveVelocities
          .where((v) => v == 0)
          .length;
      harness.roll = 0;
      await harness.run(1000, mode: PendulumMode.idle);
      final velocities = harness.link.driveVelocities;
      expect(velocities.last, 0);
      expect(velocities.where((v) => v == 0).length, zerosBefore + 1);
      final count = velocities.length;
      await harness.run(300, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities.length, count);
      harness.finish();
    });

    testWidgets('switching tilt off while it drives sends a drive 0', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.roll = 20;
      await harness.emitRoll(20);
      harness.session.setTiltControl(true);
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities.last, greaterThan(0));
      harness.session.setTiltControl(false);
      expect(harness.link.driveVelocities.last, 0);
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
    testWidgets(
      'a 180 degree flip in landscape keeps right edge down positive',
      (tester) async {
        final harness = Harness(tester);
        harness.eventOrientation = PhoneOrientation.landscapeLeft;
        await harness.startConnected(mode: PendulumMode.idle);
        harness.session.setScreenOrientation(Orientation.landscape);
        harness.roll = 15;
        await harness.run(300, mode: PendulumMode.idle);
        expect(harness.session.tiltRollDegrees, closeTo(15, 0.01));
        harness.session.setTiltControl(true);
        harness.link.sent.clear();
        await harness.run(300, mode: PendulumMode.idle);
        expect(harness.link.driveVelocities, isNotEmpty);
        expect(harness.link.driveVelocities.every((v) => v > 0), isTrue);

        // The phone is turned over to the other landscape side, still tilted right edge down.
        harness.eventOrientation = PhoneOrientation.landscapeRight;
        harness.link.sent.clear();
        await harness.run(1000, mode: PendulumMode.idle);
        final velocities = harness.link.driveVelocities;
        // Never a wrong-way drive; the drive stops while the flip is confirmed, then resumes.
        expect(velocities.every((v) => v >= 0), isTrue);
        expect(velocities.first, 0);
        expect(velocities.last, greaterThan(0));
        expect(harness.session.tiltRollDegrees, closeTo(15, 0.01));
        expect(harness.link.setTargets, isEmpty);
        harness.finish();
      },
    );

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

    for (final useSwingUp in [false, true]) {
      testWidgets(
        '${useSwingUp ? 'swing_up' : 'hold_upright'} stops the drive even when the mode change arrives late',
        (tester) async {
          final harness = Harness(tester);
          await harness.startConnected(mode: PendulumMode.idle);
          harness.session.startHold(HoldDirection.left);
          await harness.run(200, mode: PendulumMode.idle);
          harness.link.sent.clear();
          if (useSwingUp) {
            harness.session.swingUp();
          } else {
            harness.session.holdUpright();
          }
          expect(harness.link.sent.map((command) => command.kind), [
            CommandKind.drive,
            useSwingUp ? CommandKind.swingUp : CommandKind.holdUpright,
          ]);
          expect(harness.link.driveVelocities.single, 0);
          expect(harness.session.holdDirection, HoldDirection.none);

          // Telemetry still says idle for several ticks: no drive goes out, even if Left is pressed.
          harness.session.startHold(HoldDirection.left);
          await harness.run(500, mode: PendulumMode.idle);
          expect(harness.link.driveVelocities.length, 1);
          expect(harness.session.holdDirection, HoldDirection.none);
          harness.finish();
        },
      );

      testWidgets(
        '${useSwingUp ? 'swing_up' : 'hold_upright'} also stops a tilt drive',
        (tester) async {
          final harness = Harness(tester);
          await harness.startConnected(mode: PendulumMode.idle);
          harness.roll = 20;
          await harness.emitRoll(20);
          harness.session.setTiltControl(true);
          await harness.run(300, mode: PendulumMode.idle);
          expect(harness.link.driveVelocities.last, greaterThan(0));
          harness.link.sent.clear();
          if (useSwingUp) {
            harness.session.swingUp();
          } else {
            harness.session.holdUpright();
          }
          await harness.run(500, mode: PendulumMode.idle);
          expect(harness.link.driveVelocities, [0]);
          harness.finish();
        },
      );
    }

    testWidgets('driving works again once the mode has changed and returned', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.holdUpright();
      harness.link.emitTelemetry(PendulumMode.stabilize);
      await tester.pump();
      harness.link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      harness.session.startHold(HoldDirection.right);
      expect(harness.session.holdDirection, HoldDirection.right);
      harness.finish();
    });

    testWidgets('Center in idle releases a held drive before set_target 0', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startHold(HoldDirection.left);
      await harness.run(200, mode: PendulumMode.idle);
      harness.link.sent.clear();
      harness.session.centerTarget();
      expect(harness.link.sent.map((command) => command.kind), [
        CommandKind.drive,
        CommandKind.setTarget,
      ]);
      expect(harness.link.driveVelocities.single, 0);
      expect(harness.session.holdDirection, HoldDirection.none);
      // The finger is still down, but no drive follows.
      await harness.run(300, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities.length, 1);
      harness.finish();
    });

    testWidgets('the session reports a drive and its end for the status line', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      expect(harness.session.drivingVelocityMetersPerSecond, isNull);
      expect(harness.session.driveJustStopped, isFalse);
      harness.session.startHold(HoldDirection.left);
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.session.drivingVelocityMetersPerSecond, -0.2);
      harness.session.stopHold();
      expect(harness.session.drivingVelocityMetersPerSecond, isNull);
      expect(harness.session.driveJustStopped, isTrue);
      await harness.run(3200, mode: PendulumMode.idle);
      expect(harness.session.driveJustStopped, isFalse);
      harness.finish();
    });
  });

  group('audit round: e-stop, swing-up gating, tilt, drive', () {
    testWidgets('a rejected e-stop ack is not a confirmation', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.emergencyStop();
      final id = harness.link.emergencyStops.first.id;
      harness.link.emitAck(id, accepted: false);
      await tester.pump();
      expect(harness.session.emergencyStopState, EmergencyStopState.failed);
      expect(harness.session.feedback?.status, CommandFeedbackStatus.rejected);
      // No more retries, everything stays blocked until Stop.
      final sends = harness.link.emergencyStops.length;
      await harness.run(600);
      expect(harness.link.emergencyStops.length, sends);
      expect(harness.session.canMoveCart, isFalse);
      expect(
        harness.session.blockedReason(ControlAction.swingUp),
        'Press Stop first',
      );
      harness.finish();
    });

    testWidgets('a rejected late ack does not confirm a failed e-stop', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.session.emergencyStop();
      await harness.run(3000, unknownMode: true);
      expect(harness.session.emergencyStopState, EmergencyStopState.failed);
      harness.link.emitAck(
        harness.link.emergencyStops.last.id,
        accepted: false,
      );
      await tester.pump();
      expect(harness.session.emergencyStopState, EmergencyStopState.failed);
      expect(harness.session.feedback?.status, CommandFeedbackStatus.rejected);
      harness.finish();
    });

    testWidgets('a pending e-stop is not replayed on another link', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      final first = harness.link;
      first.setState(LinkConnectionState.disconnected);
      await tester.pump();
      harness.session.emergencyStop();
      expect(harness.session.emergencyStopState, EmergencyStopState.pending);

      await harness.session.selectLink(LinkKind.esp32);
      await tester.pump();
      final second = harness.link;
      expect(second, isNot(same(first)));
      expect(harness.session.emergencyStopState, EmergencyStopState.failed);
      expect(harness.session.feedback?.label, emergencyStopLabel);
      expect(
        harness.session.feedback?.status,
        CommandFeedbackStatus.unconfirmed,
      );

      second.setState(LinkConnectionState.connected);
      second.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      await harness.run(600, mode: PendulumMode.idle);
      expect(second.emergencyStops, isEmpty);
      // Still blocked until Stop on the new link.
      expect(harness.session.canMoveCart, isFalse);
      harness.session.stop();
      expect(second.sent.last.kind, CommandKind.idle);
      expect(harness.session.emergencyStopState, EmergencyStopState.none);
      harness.finish();
    });

    testWidgets('a new e-stop after a link switch gets all its retries', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected();
      harness.session.emergencyStop();
      await harness.run(1000);
      await harness.session.selectLink(LinkKind.esp32);
      harness.link.setState(LinkConnectionState.connected);
      harness.link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      harness.session.stop();
      harness.session.emergencyStop();
      await harness.run(3000, mode: PendulumMode.idle);
      expect(
        harness.link.emergencyStops.length,
        PendulumSession.emergencyMaxAttempts,
      );
      harness.finish();
    });

    testWidgets(
      'telemetry showing emergency_stop confirms an un-acked e-stop',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected(mode: PendulumMode.idle);
        harness.session.emergencyStop();
        await harness.run(300, mode: PendulumMode.idle);
        expect(harness.session.emergencyStopState, EmergencyStopState.pending);
        await harness.run(50, mode: PendulumMode.emergencyStop);
        expect(
          harness.session.emergencyStopState,
          EmergencyStopState.acknowledged,
        );
        expect(
          harness.session.feedback?.status,
          CommandFeedbackStatus.accepted,
        );
        final sends = harness.link.emergencyStops.length;
        await harness.run(600, mode: PendulumMode.emergencyStop);
        expect(harness.link.emergencyStops.length, sends);
        expect(harness.session.canMoveCart, isFalse);
        harness.finish();
      },
    );

    testWidgets('telemetry showing emergency_stop also confirms a failed one', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.emergencyStop();
      await harness.run(3000, mode: PendulumMode.idle);
      expect(harness.session.emergencyStopState, EmergencyStopState.failed);
      await harness.run(50, mode: PendulumMode.emergencyStop);
      expect(
        harness.session.emergencyStopState,
        EmergencyStopState.acknowledged,
      );
      harness.finish();
    });

    testWidgets('Swing-up is blocked after an acknowledged e-stop until Stop', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.emergencyStop();
      harness.link.emitAck(harness.link.emergencyStops.first.id);
      await tester.pump();
      expect(
        harness.session.blockedReason(ControlAction.swingUp),
        'Press Stop first',
      );
      harness.link.sent.clear();
      harness.session.swingUp();
      expect(harness.link.sent, isEmpty);
      expect(harness.session.feedback?.label, 'Swing-up');
      expect(harness.session.feedback?.message, 'Press Stop first');

      harness.session.stop();
      harness.link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      expect(harness.session.blockedReason(ControlAction.swingUp), isNull);
      harness.session.swingUp();
      expect(harness.link.sent.last.kind, CommandKind.swingUp);
      harness.finish();
    });

    testWidgets('Swing-up is blocked after a failed e-stop', (tester) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      harness.session.emergencyStop();
      await harness.run(3000, unknownMode: true);
      expect(harness.session.emergencyStopState, EmergencyStopState.failed);
      final sends = harness.link.sent.length;
      harness.session.swingUp();
      expect(harness.link.sent.length, sends);
      expect(
        harness.session.blockedReason(ControlAction.swingUp),
        'Press Stop first',
      );
      harness.finish();
    });

    testWidgets('Swing-up is blocked in a fault and in emergency_stop mode', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.link.emitTelemetry(PendulumMode.idle, fault: 'limit_switch');
      await tester.pump();
      expect(
        harness.session.blockedReason(ControlAction.swingUp),
        'Fault: limit_switch — press Stop',
      );
      for (final mode in [PendulumMode.emergencyStop, PendulumMode.fault]) {
        harness.link.emitTelemetry(mode);
        await tester.pump();
        expect(
          harness.session.blockedReason(ControlAction.swingUp),
          'Press Stop first',
          reason: '$mode',
        );
      }
      harness.link.sent.clear();
      harness.session.swingUp();
      expect(harness.link.sent, isEmpty);
      harness.finish();
    });

    testWidgets('Swing-up works without a mode and without fresh telemetry', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(unknownMode: true);
      expect(harness.session.blockedReason(ControlAction.swingUp), isNull);
      await harness.run(1000, mode: null);
      expect(harness.session.blockedReason(ControlAction.swingUp), isNull);
      harness.session.swingUp();
      expect(harness.link.sent.last.kind, CommandKind.swingUp);
      harness.finish();
    });

    testWidgets('a blocked Swing-up does not suppress Left / Right', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.link.emitTelemetry(PendulumMode.emergencyStop);
      await tester.pump();
      harness.session.swingUp();
      expect(
        harness.link.sent.where((c) => c.kind == CommandKind.swingUp),
        isEmpty,
      );
      // The device is back in idle right away; Left must drive without a one-second wait.
      await harness.run(50, mode: PendulumMode.idle);
      harness.link.sent.clear();
      harness.session.startHold(HoldDirection.right);
      expect(harness.session.holdDirection, HoldDirection.right);
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities, isNotEmpty);
      harness.session.stopHold();
      harness.finish();
    });

    testWidgets(
      'an external stabilize to idle releases tilt, no drive is sent',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected();
        await harness.autoOnThenRoll(20);
        await harness.run(200);
        expect(harness.session.tiltEnabled, isTrue);

        // The PC GUI presses Stop: the device drops to idle.
        harness.link.sent.clear();
        await harness.run(1000, mode: PendulumMode.idle);
        expect(harness.session.tiltEnabled, isFalse);
        expect(harness.link.drives, isEmpty);
        expect(
          harness.session.feedback?.message,
          'Gyro released: balancing ended',
        );
        // Switching tilt on again in idle drives the belt as usual.
        harness.session.setTiltControl(true);
        await harness.run(200, mode: PendulumMode.idle);
        expect(harness.link.driveVelocities, isNotEmpty);
        harness.session.setTiltControl(false);
        harness.finish();
      },
    );

    testWidgets(
      'stabilize to idle across the 500 ms stale edge still releases tilt',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected();
        await harness.autoOnThenRoll(20);
        await harness.run(200);
        expect(harness.session.tiltEnabled, isTrue);

        // The idle sample lands 505 ms after the last stabilize one, before the next tick
        // has noticed the stale telemetry.
        harness.link.sent.clear();
        harness.now = harness.now.add(const Duration(milliseconds: 505));
        harness.link.emitTelemetry(PendulumMode.idle);
        await tester.pump();
        expect(harness.session.tiltEnabled, isFalse);
        await harness.run(500, mode: PendulumMode.idle);
        expect(harness.session.tiltEnabled, isFalse);
        expect(harness.link.drives, isEmpty);
        expect(
          harness.session.feedback?.message,
          'Gyro released: balancing ended',
        );
        harness.finish();
      },
    );

    testWidgets(
      'a blocked Left / Right during the mode switch explains itself',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected(mode: PendulumMode.idle);
        harness.session.holdUpright();
        expect(
          harness.session.blockedReason(ControlAction.holdMove),
          'Switching mode, please wait',
        );
        harness.session.startHold(HoldDirection.left);
        expect(harness.session.feedback?.status, CommandFeedbackStatus.blocked);
        expect(harness.session.feedback?.label, 'Left');
        expect(
          harness.session.feedback?.message,
          'Switching mode, please wait',
        );
        expect(harness.session.holdDirection, HoldDirection.none);

        // The device stays idle (the command was lost): after a second Left works again.
        var notified = 0;
        void listener() => notified++;
        harness.session.addListener(listener);
        await harness.run(
          PendulumSession.driveSuppressionAfterModeSwitch.inMilliseconds + 100,
          mode: PendulumMode.idle,
        );
        harness.session.removeListener(listener);
        expect(notified, greaterThan(0));
        expect(harness.session.blockedReason(ControlAction.holdMove), isNull);
        harness.link.sent.clear();
        harness.session.startHold(HoldDirection.left);
        await harness.run(200, mode: PendulumMode.idle);
        expect(harness.link.driveVelocities, isNotEmpty);
        harness.session.stopHold();
        harness.finish();
      },
    );

    for (final action in ['Hold upright', 'Swing-up']) {
      testWidgets('a rejected $action frees Left / Right at once', (
        tester,
      ) async {
        final harness = Harness(tester);
        await harness.startConnected(mode: PendulumMode.idle);
        if (action == 'Hold upright') {
          harness.session.holdUpright();
        } else {
          harness.session.swingUp();
        }
        final command = harness.link.sent.last;
        expect(
          command.kind,
          action == 'Hold upright'
              ? CommandKind.holdUpright
              : CommandKind.swingUp,
        );
        expect(
          harness.session.blockedReason(ControlAction.holdMove),
          'Switching mode, please wait',
        );

        // The rig has the balance modes switched off and stays idle.
        harness.link.emitAck(
          command.id,
          accepted: false,
          reason: 'not_available',
        );
        await tester.pump();
        expect(
          harness.session.feedback?.status,
          CommandFeedbackStatus.rejected,
        );
        expect(harness.session.feedback?.message, 'not_available');
        expect(harness.session.blockedReason(ControlAction.holdMove), isNull);

        harness.link.sent.clear();
        harness.session.startHold(HoldDirection.left);
        expect(harness.session.holdDirection, HoldDirection.left);
        await harness.run(200, mode: PendulumMode.idle);
        expect(harness.link.driveVelocities, isNotEmpty);
        harness.session.stopHold();
        harness.finish();
      });
    }

    testWidgets('an accepted Hold upright keeps the drive suppressed', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.holdUpright();
      harness.link.emitAck(harness.link.sent.last.id);
      await tester.pump();
      // Telemetry still says idle for a moment: no drive may go out yet.
      expect(
        harness.session.blockedReason(ControlAction.holdMove),
        'Switching mode, please wait',
      );
      harness.finish();
    });

    testWidgets(
      'a rejection of another command does not lift the suppression',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected(mode: PendulumMode.idle);
        harness.session.holdUpright();
        final holdId = harness.link.sent.last.id;
        harness.link.emitAck(
          holdId + 1000,
          accepted: false,
          reason: 'bad_value',
        );
        await tester.pump();
        expect(
          harness.session.blockedReason(ControlAction.holdMove),
          'Switching mode, please wait',
        );
        harness.finish();
      },
    );

    testWidgets('a held drive at the rail end ends with one drive 0', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.session.startHold(HoldDirection.right);
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.link.driveVelocities, isNotEmpty);
      // The cart rests just short of the soft limit, where the fade alone would creep forever.
      for (var step = 0; step < 20; step++) {
        harness.now = harness.now.add(const Duration(milliseconds: 50));
        harness.link.emitTelemetry(
          PendulumMode.idle,
          cartPositionMeters: targetLimitMeters - 0.001,
        );
        await tester.pump(const Duration(milliseconds: 50));
      }
      final velocities = harness.link.driveVelocities;
      expect(velocities.last, 0);
      expect(velocities.where((velocity) => velocity == 0).length, 1);
      expect(harness.session.drivingVelocityMetersPerSecond, isNull);
      expect(harness.session.driveJustStopped, isTrue);
      expect(harness.session.holdDirection, HoldDirection.right);
      harness.session.stopHold();
      harness.finish();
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
      unawaited(
        session.selectLink(LinkKind.esp32).then((_) => switched = true),
      );
      await tester.pump();
      expect(links.length, 2);
      expect(switched, isTrue);
      closing.complete();
      await tester.pump();
      session.dispose();
    });
  });

  group('gyro auto-on regressions', () {
    /// Idle link with the phone at [rollDegrees]; the gyro turns on by itself.
    Future<Harness> gyroOnInIdle(
      WidgetTester tester, {
      double rollDegrees = 0,
    }) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      await harness.autoOnThenRoll(rollDegrees);
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.session.tiltEnabled, isTrue);
      return harness;
    }

    /// Idle samples with changing roll: the gyro stays off and nothing nonzero is driven.
    Future<void> expectStaysOffInIdle(Harness harness) async {
      for (final rollDegrees in [0.0, 15.0, -15.0, 25.0, 0.0]) {
        harness.roll = rollDegrees;
        await harness.emitRoll(rollDegrees);
        await harness.run(300, mode: PendulumMode.idle);
        expect(harness.session.tiltEnabled, isFalse);
      }
      expect(
        harness.link.driveVelocities.where((velocity) => velocity != 0),
        isEmpty,
      );
    }

    testWidgets('Stop after balancing keeps the gyro off in idle', (
      tester,
    ) async {
      final harness = await gyroOnInIdle(tester);
      harness.session.holdUpright();
      await harness.run(300, mode: PendulumMode.stabilize);
      expect(harness.session.tiltEnabled, isTrue);

      harness.session.stop();
      harness.link.sent.clear();
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.session.tiltEnabled, isFalse);
      await expectStaysOffInIdle(harness);
      harness.finish();
    });

    testWidgets('emergency stop then Stop after balancing keeps the gyro off', (
      tester,
    ) async {
      final harness = await gyroOnInIdle(tester);
      harness.session.holdUpright();
      await harness.run(300, mode: PendulumMode.stabilize);
      expect(harness.session.tiltEnabled, isTrue);

      harness.session.emergencyStop();
      harness.link.emitAck(harness.link.emergencyStops.last.id);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.session.stop();
      harness.link.sent.clear();
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.session.tiltEnabled, isFalse);
      await expectStaysOffInIdle(harness);
      harness.finish();
    });

    for (final faultMode in [PendulumMode.fault, PendulumMode.emergencyStop]) {
      testWidgets(
        'stabilize to ${faultMode.wireName} then Stop and idle keeps the gyro off',
        (tester) async {
          final harness = await gyroOnInIdle(tester);
          harness.session.holdUpright();
          await harness.run(300, mode: PendulumMode.stabilize);
          expect(harness.session.tiltEnabled, isTrue);

          await harness.run(300, mode: faultMode);
          expect(harness.session.tiltEnabled, isFalse);
          harness.session.stop();
          harness.link.sent.clear();
          await harness.run(200, mode: PendulumMode.idle);
          expect(harness.session.tiltEnabled, isFalse);
          await expectStaysOffInIdle(harness);
          harness.finish();
        },
      );
    }

    testWidgets('a link drop after Stop in idle leaves the gyro off', (
      tester,
    ) async {
      final harness = await gyroOnInIdle(tester);
      harness.session.stop();
      expect(harness.session.tiltEnabled, isFalse);

      harness.link.setState(LinkConnectionState.disconnected);
      await tester.pump();
      harness.link.setState(LinkConnectionState.connected);
      harness.link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      harness.link.sent.clear();
      await expectStaysOffInIdle(harness);
      harness.finish();
    });

    testWidgets('a gyro that was on in idle comes back after a link drop', (
      tester,
    ) async {
      final harness = await gyroOnInIdle(tester);

      harness.link.setState(LinkConnectionState.disconnected);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.link.setState(LinkConnectionState.connected);
      harness.link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      await harness.emitRoll(0);
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });

    testWidgets('a gyro that was on in idle comes back after stale telemetry', (
      tester,
    ) async {
      final harness = await gyroOnInIdle(tester);

      await harness.run(900, mode: null);
      expect(harness.session.tiltEnabled, isFalse);
      await harness.run(200, mode: PendulumMode.idle);
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });

    testWidgets('switching the gyro on clears a held Left button', (
      tester,
    ) async {
      final harness = await gyroOnInIdle(tester, rollDegrees: 20);
      harness.session.setTiltControl(false);
      expect(harness.session.tiltEnabled, isFalse);

      harness.session.startHold(HoldDirection.left);
      expect(harness.session.holdDirection, HoldDirection.left);

      harness.session.setTiltControl(true);
      expect(harness.session.tiltEnabled, isTrue);
      expect(harness.session.holdDirection, HoldDirection.none);
      harness.link.sent.clear();
      await harness.run(400, mode: PendulumMode.idle);
      final velocities = harness.link.driveVelocities;
      expect(velocities, isNotEmpty);
      expect(velocities.where((velocity) => velocity < 0), isEmpty);
      expect(velocities.last, greaterThan(0));
      harness.finish();
    });

    testWidgets('a held Left blocks auto-on until it is let go', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      expect(harness.session.tiltEnabled, isFalse);

      harness.session.startHold(HoldDirection.left);
      expect(harness.session.holdDirection, HoldDirection.left);
      harness.roll = 0;
      await harness.emitRoll(0);
      await harness.run(300, mode: PendulumMode.idle);
      expect(harness.session.tiltSensorStatus, TiltSensorStatus.available);
      expect(harness.session.tiltEnabled, isFalse);
      expect(harness.session.holdDirection, HoldDirection.left);

      harness.session.stopHold();
      expect(harness.session.tiltEnabled, isFalse);
      harness.link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });

    testWidgets(
      'a balancing stint without a fresh sensor does not turn the gyro on in idle',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected(mode: PendulumMode.idle);
        harness.session.holdUpright();
        await harness.run(600, mode: PendulumMode.stabilize);
        expect(harness.session.tiltEnabled, isFalse);

        await harness.run(200, mode: PendulumMode.idle);
        expect(harness.session.tiltEnabled, isFalse);
        harness.link.sent.clear();
        await expectStaysOffInIdle(harness);
        harness.finish();
      },
    );

    /// After a stays-off check, switching the gyro on by hand still works.
    void expectManualSwitchOnWorks(Harness harness) {
      harness.session.setTiltControl(true);
      expect(harness.session.tiltEnabled, isTrue);
    }

    testWidgets('a tilted phone does not turn the gyro on until it is level', (
      tester,
    ) async {
      final harness = Harness(tester);
      await harness.startConnected(mode: PendulumMode.idle);
      harness.roll = 15;
      await harness.emitRoll(15);
      await harness.run(500, mode: PendulumMode.idle);
      expect(harness.session.tiltSensorStatus, TiltSensorStatus.available);
      expect(harness.session.tiltEnabled, isFalse);
      expect(harness.link.drives, isEmpty);
      expect(harness.link.setTargets, isEmpty);

      harness.roll = 0;
      await harness.run(1000, mode: PendulumMode.idle);
      expect(harness.session.tiltEnabled, isTrue);
      harness.finish();
    });

    testWidgets('Stop while offline keeps the gyro off after the reconnect', (
      tester,
    ) async {
      final harness = await gyroOnInIdle(tester);
      harness.link.setState(LinkConnectionState.disconnected);
      await tester.pump();
      expect(harness.session.tiltEnabled, isFalse);
      harness.session.stop();
      await tester.pump();

      harness.link.setState(LinkConnectionState.connected);
      harness.link.emitTelemetry(PendulumMode.idle);
      await tester.pump();
      harness.link.sent.clear();
      await expectStaysOffInIdle(harness);
      expectManualSwitchOnWorks(harness);
      harness.finish();
    });

    testWidgets(
      'an emergency stop while offline then Stop keeps the gyro off after the reconnect',
      (tester) async {
        final harness = await gyroOnInIdle(tester);
        harness.link.setState(LinkConnectionState.disconnected);
        await tester.pump();
        harness.session.emergencyStop();
        expect(harness.session.tiltEnabled, isFalse);

        harness.link.setState(LinkConnectionState.connected);
        harness.link.emitTelemetry(PendulumMode.idle);
        await tester.pump();
        expect(harness.link.emergencyStops, isNotEmpty);
        harness.link.emitAck(harness.link.emergencyStops.first.id);
        await tester.pump();
        harness.session.stop();
        await tester.pump();

        harness.link.sent.clear();
        await expectStaysOffInIdle(harness);
        expectManualSwitchOnWorks(harness);
        harness.finish();
      },
    );

    testWidgets(
      'going to the background before the first auto-on keeps the gyro off',
      (tester) async {
        final harness = Harness(tester);
        await harness.session.start();
        tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.paused);
        tester.binding.handleAppLifecycleStateChanged(
          AppLifecycleState.resumed,
        );

        harness.link.setState(LinkConnectionState.connected);
        harness.link.emitTelemetry(PendulumMode.idle);
        await tester.pump();
        await expectStaysOffInIdle(harness);
        expectManualSwitchOnWorks(harness);
        harness.finish();
      },
    );

    testWidgets(
      'a fault after the gyro was released by stale telemetry keeps it off after Stop',
      (tester) async {
        final harness = await gyroOnInIdle(tester);
        await harness.run(900, mode: null);
        expect(harness.session.tiltEnabled, isFalse);

        harness.link.emitTelemetry(PendulumMode.fault);
        await tester.pump();
        expect(harness.session.tiltEnabled, isFalse);
        harness.session.stop();
        await tester.pump();

        harness.link.sent.clear();
        await expectStaysOffInIdle(harness);
        expectManualSwitchOnWorks(harness);
        harness.finish();
      },
    );

    testWidgets(
      'a fault field in an idle sample after stale telemetry keeps the gyro off after Stop',
      (tester) async {
        final harness = await gyroOnInIdle(tester);
        await harness.run(900, mode: null);
        expect(harness.session.tiltEnabled, isFalse);

        harness.link.emitTelemetry(PendulumMode.idle, fault: 'motor_stall');
        await tester.pump(const Duration(milliseconds: 100));
        expect(harness.session.tiltEnabled, isFalse);
        harness.session.stop();
        await tester.pump();

        harness.link.sent.clear();
        await expectStaysOffInIdle(harness);
        expectManualSwitchOnWorks(harness);
        harness.finish();
      },
    );

    testWidgets(
      'Hold upright off keeps the gyro off in the idle that follows',
      (tester) async {
        final harness = Harness(tester);
        await harness.startConnected();
        harness.roll = 0;
        await harness.emitRoll(0);
        await harness.run(200);
        expect(harness.session.tiltEnabled, isTrue);
        expect(harness.session.isHoldingUpright, isTrue);

        harness.session.holdUpright();
        expect(harness.session.tiltEnabled, isFalse);
        harness.link.sent.clear();
        await expectStaysOffInIdle(harness);
        expectManualSwitchOnWorks(harness);
        harness.finish();
      },
    );

    testWidgets(
      'a stale level roll does not turn the gyro on while the phone is really tilted',
      (tester) async {
        final harness = await gyroOnInIdle(tester);
        harness.session.stop();
        expect(harness.session.tiltEnabled, isFalse);

        // Samples at 85 degrees are skipped by the roll filter, so the filter keeps its level value.
        harness.roll = 85;
        await harness.run(600, mode: PendulumMode.idle);
        harness.link.sent.clear();
        await harness.run(300, mode: PendulumMode.stabilize);
        expect(harness.session.tiltEnabled, isFalse);
        expect(harness.link.setTargets, isEmpty);
        expect(harness.link.drives, isEmpty);

        harness.roll = 0;
        await harness.run(300, mode: PendulumMode.stabilize);
        expect(harness.session.tiltEnabled, isTrue);
        harness.finish();
      },
    );

    testWidgets(
      'after a sensor stall the first tilted samples keep the gyro off until the phone is level',
      (tester) async {
        final harness = await gyroOnInIdle(tester);
        harness.roll = null;
        await harness.run(900, mode: PendulumMode.idle);
        expect(harness.session.tiltEnabled, isFalse);
        harness.link.sent.clear();

        harness.roll = 80;
        await harness.run(400, mode: PendulumMode.idle);
        expect(harness.session.tiltEnabled, isFalse);
        expect(harness.link.setTargets, isEmpty);
        expect(harness.link.drives, isEmpty);

        harness.roll = 0;
        await harness.run(300, mode: PendulumMode.idle);
        expect(harness.session.tiltEnabled, isTrue);
        harness.finish();
      },
    );

    testWidgets(
      'a fault sample followed at once by a clean idle sample keeps the gyro off',
      (tester) async {
        final harness = await gyroOnInIdle(tester, rollDegrees: 20);
        expect(harness.link.driveVelocities.last, greaterThan(0));
        harness.link.sent.clear();

        // No tick runs between the two samples.
        harness.link.emitTelemetry(PendulumMode.idle, fault: 'motor_stall');
        harness.link.emitTelemetry(PendulumMode.idle);
        await tester.pump();
        expect(harness.session.tiltEnabled, isFalse);
        expect(
          harness.link.driveVelocities.where((velocity) => velocity != 0),
          isEmpty,
        );
        await expectStaysOffInIdle(harness);
        harness.finish();
      },
    );

    testWidgets(
      'a fault sample followed at once by a clean sample keeps an armed gyro off after stale telemetry',
      (tester) async {
        final harness = await gyroOnInIdle(tester);
        await harness.run(900, mode: null);
        expect(harness.session.tiltEnabled, isFalse);
        harness.link.sent.clear();

        harness.link.emitTelemetry(PendulumMode.idle, fault: 'motor_stall');
        harness.link.emitTelemetry(PendulumMode.idle);
        await tester.pump();
        expect(harness.session.tiltEnabled, isFalse);
        await expectStaysOffInIdle(harness);
        harness.finish();
      },
    );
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
