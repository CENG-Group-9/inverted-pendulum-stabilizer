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
| Phone → ESP32 | `R` | Reset: stop, clear the fault, drive the cart back to the centre, idle |
| Phone → ESP32 | `C,x` | Controller: 0 = RL, 1 = LQR (idle only) |
| Phone → ESP32 | `T,x` | Target position in m; sent every 50 ms while the gyro or a Left / Right button is active, even when unchanged |
| ESP32 → Phone | `x,x_dot,theta,theta_dot,target,method,state` | m, m/s, rad (0 upright), rad/s, m, 0 = RL / 1 = LQR, 0 = idle / 1 = swing-up / 2 = balancing / 3 = fault; 50 Hz |

There is no heartbeat and no ack: a command counts as done when the telemetry shows its
effect. Telemetry silent for 0.5 s means the link is lost.

## Layout

| Folder | Content |
|---|---|
| `lib/communication/` | Wire format (`Command`, `Telemetry`, CSV parsers that return null on bad input) and the links: `PendulumLink`, `WebSocketLink` |
| `lib/simulation/` | `CartPoleSimulator` (physics, motor and sensor model, observer, LQR and swing-up), LQR design, `SimulatedLink` |
| `lib/logic/` | `PendulumSession` (owns the link, turns input into commands, confirms them from telemetry) and the hold / tilt target logic |
| `lib/rendering/` | 3D digital twin: camera and projection, scene painter, touch gestures |
| `lib/ui/` | Home page, control panel, status bar, status line, tilt card, theme |
| `lib/shared/` | Physical constants used by every module |

Tests in `test/` use the same folders.

## Test

```
flutter analyze
flutter test
flutter build apk --debug
```
