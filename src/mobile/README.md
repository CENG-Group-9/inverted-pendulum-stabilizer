# Inverted Pendulum Mobile app

Flutter app for the GTU CSE396 (Group 9) inverted pendulum. A cart on a 1 m rail
balances a rod; an ESP32-S3 runs the control loop. The phone shows a live digital
twin (cart and rod in simple 3D perspective) and lets the user move the cart while
the rod stays upright. The phone only observes and requests; the control loop and
all safety limits live on the ESP32.

## Run

Flutter 3.50 / Dart 3.14.

```
flutter pub get
flutter run
```

- Simulation (default): choose "Simulation". A built-in cart-pole model runs at 50 Hz
  and behaves like the firmware. It starts hanging down: "Start" swings the rod up (or
  balances at once when near upright), "LQR" / "RL" pick the controller in idle, "RESET"
  stops and goes back to idle. Left / Center / Right and the gyro move the target only
  while balancing.
- ESP32: join the ESP32's Wi-Fi, then choose "ESP32". The app connects to
  `ws://192.168.4.1:80/ws` and reconnects on loss.

Tilt mode maps phone roll (accelerometer) to the target, with a dead zone and clamp
+-0.378 m. Right edge down means move right.

## Protocol

Text lines, comma separated, ending with `\n`, SI units.

| Direction | Line | Meaning |
|---|---|---|
| Phone → ESP32 | `S` | Start with the selected controller (swing up, then balance) |
| Phone → ESP32 | `R` | Reset: stop, clear the fault, back to idle |
| Phone → ESP32 | `C,x` | Controller: 0 = RL, 1 = LQR (idle only) |
| Phone → ESP32 | `T,x` | Target position in m; sent every 50 ms while the gyro or a Left / Right button is active, even when unchanged |
| ESP32 → Phone | `x,x_dot,theta,theta_dot,target,method,state` | m, m/s, rad (0 upright), rad/s, m, 0 = RL / 1 = LQR, 0 = idle / 1 = swing-up / 2 = balancing / 3 = fault; 50 Hz |

There is no heartbeat and no ack: a command counts as done when the telemetry shows its
effect. Telemetry silent for 0.5 s means the link is lost.

## Layout

| Folder | Content |
|---|---|
| `lib/protocol/` | Telemetry and Command types; CSV wire format (see Protocol), parsers return null on bad input |
| `lib/link/` | `PendulumLink`, `WebSocketLink`, `SimulatedLink`, `CartPoleSimulator` (pure physics, manual time step) |
| `lib/control/` | Hold-to-move target logic and tilt mapping (pure Dart) |
| `lib/app/` | `PendulumSession`: owns the link, turns input into commands |
| `lib/ui/` | Digital twin painter, control panel, status bar, home page |

## Test

```
flutter analyze
flutter test
flutter build apk --debug
```
