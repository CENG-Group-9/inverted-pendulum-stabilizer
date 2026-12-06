import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/communication/protocol.dart';

void main() {
  test('the ESP32 access point URL stays ws://192.168.4.1:80/ws', () {
    expect(defaultEsp32WebSocketUrl, 'ws://192.168.4.1:80/ws');
  });

  test('without --dart-define=ESP32_URL the app connects to the default URL', () {
    expect(esp32WebSocketUrl, defaultEsp32WebSocketUrl);
  });
}
