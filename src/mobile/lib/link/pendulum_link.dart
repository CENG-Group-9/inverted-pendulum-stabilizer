import '../protocol/protocol.dart';

enum LinkConnectionState { disconnected, connecting, connected }

/// Connection to the pendulum, real (ESP32) or simulated.
abstract class PendulumLink {
  Stream<Telemetry> get telemetry;
  Stream<Ack> get acks;
  Stream<LinkConnectionState> get connectionStates;
  LinkConnectionState get connectionState;

  /// Starts connecting (and keeps reconnecting where that applies). Safe to call twice.
  Future<void> connect();

  Future<void> disconnect();

  /// Sends one command; silently dropped when not connected.
  void send(Command command);

  Future<void> dispose();
}
