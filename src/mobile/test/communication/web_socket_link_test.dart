import 'dart:convert';
import 'dart:io';

import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/communication/pendulum_link.dart';
import 'package:pendulum_mobile_app/communication/web_socket_link.dart';
import 'package:pendulum_mobile_app/communication/protocol.dart';

const String _validTelemetryLine = '0.1,0.02,0.03,-0.04,0.05,1,2\n';

/// Local WebSocket server standing in for the ESP32 (real sockets on loopback).
class _FakeEsp32 {
  late final HttpServer _server;
  final List<String> received = [];
  WebSocket? socket;

  Uri get uri => Uri.parse('ws://127.0.0.1:${_server.port}/ws');

  Future<void> start() async {
    _server = await HttpServer.bind(InternetAddress.loopbackIPv4, 0);
    _server.listen((request) async {
      final connected = await WebSocketTransformer.upgrade(request);
      socket = connected;
      connected.listen((message) => received.add(message as String));
    });
  }

  Future<void> stop() async {
    await socket?.close();
    await _server.close(force: true);
  }
}

void main() {
  test('sends no heartbeat and ignores malformed lines', () async {
    final server = _FakeEsp32();
    await server.start();
    final link = WebSocketLink(uri: server.uri);
    final telemetry = <Telemetry>[];
    link.telemetry.listen(telemetry.add);

    await link.connect();
    expect(link.connectionState, LinkConnectionState.connected);

    while (server.socket == null) {
      await Future<void>.delayed(const Duration(milliseconds: 10));
    }
    server.socket!
      ..add('garbage')
      ..add('1,2,3,4\n')
      ..add('nan,0,0,0,0,1,0\n')
      ..add('{"type":"telemetry"}')
      ..add(utf8.encode('binary'))
      ..add('ack,1,1\n')
      ..add(_validTelemetryLine);
    await Future<void>.delayed(const Duration(milliseconds: 600));

    expect(telemetry.length, 1);
    expect(telemetry.single.cartPositionMeters, 0.1);
    expect(telemetry.single.targetCartPositionMeters, 0.05);
    expect(telemetry.single.controller, ControllerKind.lqr);
    expect(telemetry.single.mode, PendulumMode.stabilize);
    expect(link.connectionState, LinkConnectionState.connected);
    expect(server.received, isEmpty);

    link.send(const Command.setTarget(0.25));
    link.send(const Command.start());
    await Future<void>.delayed(const Duration(milliseconds: 100));
    expect(server.received, ['T,0.2500\n', 'S\n']);

    await link.dispose();
    await server.stop();
  });

  test('one message may hold several samples', () async {
    final server = _FakeEsp32();
    await server.start();
    final link = WebSocketLink(uri: server.uri);
    final telemetry = <Telemetry>[];
    link.telemetry.listen(telemetry.add);

    await link.connect();
    while (server.socket == null) {
      await Future<void>.delayed(const Duration(milliseconds: 10));
    }
    server.socket!
      ..add('1,0,0,0,0,1,0\r\n2,0,0,0,0,1,1\r\n\r\n')
      ..add('3,0,0,0,0,0,2\nbattery,12\n');
    await Future<void>.delayed(const Duration(milliseconds: 300));

    expect(telemetry.map((sample) => sample.cartPositionMeters), [1, 2, 3]);
    expect(telemetry.map((sample) => sample.mode), [
      PendulumMode.idle,
      PendulumMode.swingUp,
      PendulumMode.stabilize,
    ]);
    expect(telemetry.last.controller, ControllerKind.rl);

    await link.dispose();
    await server.stop();
  });

  test('non-finite targets are never sent', () async {
    final server = _FakeEsp32();
    await server.start();
    final link = WebSocketLink(uri: server.uri);
    await link.connect();
    while (server.socket == null) {
      await Future<void>.delayed(const Duration(milliseconds: 10));
    }
    link.send(const Command.setTarget(double.nan));
    link.send(const Command.reset());
    await Future<void>.delayed(const Duration(milliseconds: 100));
    expect(server.received, ['R\n']);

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
