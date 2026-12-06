import 'dart:convert';
import 'dart:io';

import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/link/pendulum_link.dart';
import 'package:pendulum_mobile_app/link/web_socket_link.dart';
import 'package:pendulum_mobile_app/protocol/protocol.dart';

const String _validTelemetryLine = '0.1,0.02,0.03,-0.04\n';

/// Local WebSocket server standing in for the ESP32 (real sockets on loopback).
class _FakeEsp32 {
  late final HttpServer _server;
  final List<String> received = [];
  final List<DateTime> heartbeatTimes = [];
  WebSocket? socket;

  Uri get uri => Uri.parse('ws://127.0.0.1:${_server.port}/ws');

  Future<void> start() async {
    _server = await HttpServer.bind(InternetAddress.loopbackIPv4, 0);
    _server.listen((request) async {
      final connected = await WebSocketTransformer.upgrade(request);
      socket = connected;
      connected.listen((message) {
        received.add(message as String);
        if (message == heartbeatLine) heartbeatTimes.add(DateTime.now());
      });
    });
  }

  Future<void> stop() async {
    await socket?.close();
    await _server.close(force: true);
  }
}

void main() {
  test('sends heartbeats every 200 ms and ignores malformed lines', () async {
    final server = _FakeEsp32();
    await server.start();
    final link = WebSocketLink(uri: server.uri);
    final telemetry = <Telemetry>[];
    link.telemetry.listen(telemetry.add);

    await link.connect();
    expect(link.connectionState, LinkConnectionState.connected);

    // Wait for the server side of the socket, then feed it good and bad messages.
    while (server.socket == null) {
      await Future<void>.delayed(const Duration(milliseconds: 10));
    }
    server.socket!
      ..add('garbage')
      ..add('1,2,3\n')
      ..add('nan,0,0,0\n')
      ..add('{"type":"telemetry"}')
      ..add(utf8.encode('binary'))
      ..add('ack,1\n')
      ..add(_validTelemetryLine);
    await Future<void>.delayed(const Duration(milliseconds: 1100));

    expect(telemetry.length, 1);
    expect(telemetry.single.cartPositionMeters, 0.1);
    expect(telemetry.single.cartVelocityMetersPerSecond, 0.02);
    expect(telemetry.single.rodAngleRadians, 0.03);
    expect(telemetry.single.rodAngularVelocityRadiansPerSecond, -0.04);
    expect(telemetry.single.mode, isNull);
    expect(link.connectionState, LinkConnectionState.connected);

    final times = server.heartbeatTimes;
    expect(times.length, inInclusiveRange(4, 6));
    for (var index = 1; index < times.length; index++) {
      final gapMilliseconds = times[index]
          .difference(times[index - 1])
          .inMilliseconds;
      expect(gapMilliseconds, inInclusiveRange(120, 320));
    }

    link.send(const Command.setTarget(7, 0.25));
    await Future<void>.delayed(const Duration(milliseconds: 100));
    expect(server.received, contains('set_target,7,0.2500\n'));

    await link.dispose();
    await server.stop();
  });

  test(
    'one message may hold several lines; tagged lines set mode, fault and acks',
    () async {
      final server = _FakeEsp32();
      await server.start();
      final link = WebSocketLink(uri: server.uri);
      final telemetry = <Telemetry>[];
      final acks = <Ack>[];
      link.telemetry.listen(telemetry.add);
      link.acks.listen(acks.add);

      await link.connect();
      while (server.socket == null) {
        await Future<void>.delayed(const Duration(milliseconds: 10));
      }
      server.socket!
        ..add('1,0,0,0\r\n2,0,0,0\r\n\r\n')
        ..add('mode,stabilize\n3,0,0,0\nack,9,0,not_idle\nbattery,12\n')
        ..add('mode,fault\nfault,rod_fell\n4,0,0,0\n')
        ..add('mode,idle\n5,0,0,0\n');
      await Future<void>.delayed(const Duration(milliseconds: 300));

      expect(telemetry.map((sample) => sample.cartPositionMeters), [
        1,
        2,
        3,
        4,
        5,
      ]);
      expect(telemetry.map((sample) => sample.mode), [
        null,
        null,
        PendulumMode.stabilize,
        PendulumMode.fault,
        PendulumMode.idle,
      ]);
      expect(telemetry.map((sample) => sample.fault), [
        null,
        null,
        null,
        'rod_fell',
        null,
      ]);
      expect(acks.single.id, 9);
      expect(acks.single.accepted, isFalse);
      expect(acks.single.reason, 'not_idle');

      await link.dispose();
      await server.stop();
    },
  );

  test('a mode line expires after the mode expiry', () async {
    final server = _FakeEsp32();
    await server.start();
    final link = WebSocketLink(
      uri: server.uri,
      modeExpiry: const Duration(milliseconds: 200),
    );
    final telemetry = <Telemetry>[];
    link.telemetry.listen(telemetry.add);
    await link.connect();
    while (server.socket == null) {
      await Future<void>.delayed(const Duration(milliseconds: 10));
    }
    server.socket!.add('mode,stabilize\n1,0,0,0\n');
    await Future<void>.delayed(const Duration(milliseconds: 100));
    server.socket!.add('2,0,0,0\n');
    await Future<void>.delayed(const Duration(milliseconds: 300));
    server.socket!.add('3,0,0,0\n');
    await Future<void>.delayed(const Duration(milliseconds: 100));
    expect(telemetry.map((sample) => sample.mode), [
      PendulumMode.stabilize,
      PendulumMode.stabilize,
      null,
    ]);
    await link.dispose();
    await server.stop();
  });

  test('mode and fault are forgotten after a reconnect', () async {
    final server = _FakeEsp32();
    await server.start();
    final link = WebSocketLink(
      uri: server.uri,
      reconnectDelay: const Duration(milliseconds: 100),
    );
    final telemetry = <Telemetry>[];
    link.telemetry.listen(telemetry.add);
    await link.connect();
    while (server.socket == null) {
      await Future<void>.delayed(const Duration(milliseconds: 10));
    }
    final first = server.socket!;
    first.add('mode,stabilize\nfault,rod_fell\n1,0,0,0\n');
    await Future<void>.delayed(const Duration(milliseconds: 100));
    expect(telemetry.single.mode, PendulumMode.stabilize);
    expect(telemetry.single.fault, 'rod_fell');

    await first.close();
    while (server.socket == first ||
        link.connectionState != LinkConnectionState.connected) {
      await Future<void>.delayed(const Duration(milliseconds: 10));
    }
    server.socket!.add('2,0,0,0\n');
    await Future<void>.delayed(const Duration(milliseconds: 100));
    expect(telemetry.last.cartPositionMeters, 2);
    expect(telemetry.last.mode, isNull);
    expect(telemetry.last.fault, isNull);
    await link.dispose();
    await server.stop();
  });

  test('idle clears the fault; non-finite targets are never sent', () async {
    final server = _FakeEsp32();
    await server.start();
    final link = WebSocketLink(uri: server.uri);
    final telemetry = <Telemetry>[];
    link.telemetry.listen(telemetry.add);
    await link.connect();
    while (server.socket == null) {
      await Future<void>.delayed(const Duration(milliseconds: 10));
    }
    server.socket!.add('fault,limit_switch_left\n1,0,0,0\n');
    await Future<void>.delayed(const Duration(milliseconds: 100));
    expect(telemetry.last.fault, 'limit_switch_left');
    link.send(const Command.idle(1));
    server.socket!.add('2,0,0,0\n');
    await Future<void>.delayed(const Duration(milliseconds: 100));
    expect(telemetry.last.fault, isNull);

    link.send(const Command.setTarget(2, double.nan));
    link.send(const Command.setTarget(3, double.infinity));
    link.send(const Command.setTarget(4, 0.1));
    await Future<void>.delayed(const Duration(milliseconds: 100));
    final targets = server.received.where((m) => m.startsWith('set_target'));
    expect(targets, ['set_target,4,0.1000\n']);
    await link.dispose();
    await server.stop();
  });

  test('reconnects after the server goes away and comes back', () async {
    final server = _FakeEsp32();
    await server.start();
    final link = WebSocketLink(
      uri: server.uri,
      reconnectDelay: const Duration(milliseconds: 100),
    );
    final states = <LinkConnectionState>[];
    link.connectionStates.listen(states.add);

    await link.connect();
    while (server.socket == null) {
      await Future<void>.delayed(const Duration(milliseconds: 10));
    }
    await server.socket!.close();
    await Future<void>.delayed(const Duration(milliseconds: 600));

    expect(states, contains(LinkConnectionState.disconnected));
    expect(link.connectionState, LinkConnectionState.connected);

    await link.dispose();
    await server.stop();
  });

  test(
    'connect then immediate disconnect leaves the link disconnected',
    () async {
      final server = _FakeEsp32();
      await server.start();
      final link = WebSocketLink(uri: server.uri);
      final connecting = link.connect();
      await link.disconnect();
      await connecting;
      await Future<void>.delayed(const Duration(milliseconds: 300));
      expect(link.connectionState, LinkConnectionState.disconnected);
      await link.dispose();
      await server.stop();
    },
  );
}
