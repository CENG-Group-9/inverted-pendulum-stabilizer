/// Physical and protocol limits shared by the simulator, controls and UI.
const double rodLengthMeters = 0.33;
const double railHalfTravelMeters = 0.42;
const double railTotalLengthMeters = 1.0;

/// Largest target the phone sends: 90 % of the rail half travel (0.378 m).
const double targetLimitMeters = 0.9 * railHalfTravelMeters;
const double gravityMetersPerSecondSquared = 9.81;

/// Rig geometry (mechanical drawings), used by the simulator and the 3D twin.
const double railTopHeightMeters = 0.47;
const double pivotOffsetFromRailMeters = 0.09;
const double rodDiameterMeters = 0.006;

/// Address of the ESP32 access point; the WebSocket link connects here.
const String defaultEsp32WebSocketUrl = 'ws://192.168.4.1:80/ws';

/// URL the app connects to: [defaultEsp32WebSocketUrl] unless a build overrides it, e.g. to test
/// against the fake ESP32 on a PC: `flutter run --dart-define=ESP32_URL=ws://<pc-ip>:8090/ws`.
const String esp32WebSocketUrl = String.fromEnvironment(
  'ESP32_URL',
  defaultValue: defaultEsp32WebSocketUrl,
);

/// While the gyro or a Left / Right button is active, `T` goes out this often even when the
/// target does not change: the stream tells the device the phone is still there.
const Duration setTargetInterval = Duration(milliseconds: 50);
