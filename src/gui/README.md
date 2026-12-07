# GUI

Telemetry viewer and 3D digital twin for the inverted pendulum. GLFW + OpenGL,
Dear ImGui and ImPlot, C++20.

The GUI reads one telemetry line per sample from the ESP32 over USB serial and
sends Start, Reset and controller commands back on the same port. The control
loop itself runs on the microcontroller; the GUI only displays and commands. It
speaks the same protocol as the mobile app (see [Protocol](#protocol)).

## Requirements

| Component | Linux package | Windows (MSYS2 UCRT64) |
|---|---|---|
| CMake >= 3.25 | `cmake` | `mingw-w64-ucrt-x86_64-cmake` |
| Ninja | `ninja-build` | `mingw-w64-ucrt-x86_64-ninja` |
| pkg-config | `pkg-config` | `mingw-w64-ucrt-x86_64-pkgconf` |
| C++20 compiler | `g++` | `mingw-w64-ucrt-x86_64-gcc` |
| OpenGL | `libgl1-mesa-dev` | (part of the toolchain) |
| GLFW 3 | `libglfw3-dev` | `mingw-w64-ucrt-x86_64-glfw` |
| Assimp | `libassimp-dev` | `mingw-w64-ucrt-x86_64-assimp` |
| libserialport | `libserialport-dev` | `mingw-w64-ucrt-x86_64-libserialport` |

glad, glm, Dear ImGui and ImPlot are vendored under `libs/`, so nothing to
install for them.

## Linux

```bash
sudo apt-get install -y cmake ninja-build pkg-config libglfw3-dev \
    libgl1-mesa-dev libassimp-dev libserialport-dev
./build.sh                # or: cmake --preset debug && cmake --build --preset debug
./build/debug/pendulum-gui
```

`build.sh` is just the two preset commands.

## Windows

Use **MSYS2 UCRT64**, not MINGW64: `libserialport` is packaged only for
`ucrt64` and `clang64`, and UCRT has a more standards-conforming C runtime.

1. Install MSYS2 from <https://www.msys2.org/> (defaults to `C:\msys64`).
2. Open **MSYS2 UCRT64** from the Start menu.
3. Update and install:

```bash
pacman -Syu            # close the window when asked, reopen, run it again
pacman -S mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake \
          mingw-w64-ucrt-x86_64-ninja mingw-w64-ucrt-x86_64-pkgconf \
          mingw-w64-ucrt-x86_64-glfw mingw-w64-ucrt-x86_64-assimp \
          mingw-w64-ucrt-x86_64-libserialport
```

4. Build and run from the same UCRT64 terminal:

```bash
cd /c/path/to/inverted-pendulum-stabilizer/src/gui
cmake --preset debug
cmake --build --preset debug
./build/debug/pendulum-gui.exe
```

### Windows notes

- **Run the executable from the UCRT64 shell.** `libstdc++-6.dll`,
  `libgcc_s_seh-1.dll`, `winpthread-1.dll` and `libserialport-0.dll` live in
  `C:\msys64\ucrt64\bin`; double-clicking from Explorer fails to find them.
  To ship a standalone exe, add `-static-libgcc -static-libstdc++` and copy
  `libserialport-0.dll` next to it.
- **`build.bat` needs `C:\msys64\ucrt64\bin` on the system `PATH`.** It runs
  under `cmd.exe`, which does not see the UCRT64 shell's `PATH`. Inside the
  UCRT64 terminal use the preset commands instead.
- **Keep the project path ASCII and free of spaces.** The shader and model paths
  are compiled in as narrow strings, and MinGW's `std::ifstream` hands them to
  the Windows ANSI API. A directory such as `4.Sınıf` makes every file lookup
  fail with a misleading "file not successfully read". Moving or renaming the
  folder afterwards requires deleting `build/debug` and reconfiguring, because
  the path is baked in at configure time.

## Build

When everything is ready get into the gui directory and run:
```bash
cmake -B build
./build.sh
./build/debug/pendulum-gui
```
## Serial connection

The port and baud rate are chosen in the **Serial Port** window at runtime;
`/dev/ttyUSB0` and 115200 are only the defaults. On Windows the dropdown lists
`COM` ports instead.

Demo data drives the scene only when "Use demo data" is ticked or no port is
open. An open port without fresh telemetry freezes the last sample and says
"Port open, no valid telemetry", so a dead link never looks like a moving rig.

## Protocol

Same wire format as the mobile app (`src/mobile` on `mobile-mermi`). Text lines,
comma separated, ending in `\n`, SI units. Code: `app/protocol.h` (format),
`app/command_session.h` (confirmation rules).

| Direction | Line | Meaning |
|---|---|---|
| GUI → ESP32 | `S` | Start: balance at once if within 15° of upright, otherwise swing up first. Idle only |
| GUI → ESP32 | `R` | Reset: stop, clear the fault, drive the cart back to the centre, idle. Never blocked |
| GUI → ESP32 | `C,x` | Controller: 0 = RL, 1 = LQR. Idle only |
| ESP32 → GUI | `x,x_dot,theta,theta_dot,target,method,state` | m, m/s, rad (0 upright), rad/s, m, 0 = RL / 1 = LQR, 0 idle / 1 swing-up / 2 balancing / 3 fault; 50 Hz |

The GUI does not send `T,x` (cart target); only the phone moves the cart.

- There is no ack and no heartbeat. A command is done when telemetry shows its
  effect: Start → state 1 or 2, `C,x` → method x, Reset → state 0. Otherwise the
  status line says "no confirmation" after 1 s.
- Reset is resent every 200 ms until telemetry shows idle, at most 10 times,
  then the GUI reports a failure.
- Telemetry older than 500 ms counts as lost: state unknown, Start and the
  controller buttons are disabled.
- A line with a field count other than 7, a non-number, NaN or infinity, or an
  unknown code is dropped.
- The controller selection shows the device's method from telemetry; nothing is
  sent automatically on connect.
- GUI (serial) and phone (Wi-Fi) may be connected at the same time; the ESP32
  applies the last command it receives.

## Test

```bash
ctest --preset debug     # after building; protocol and confirmation tests
```

## Formatting

`.clang-format` is applied to the GUI sources:

```bash
clang-format -i $(find app -name '*.cpp' -o -name '*.h')
```
