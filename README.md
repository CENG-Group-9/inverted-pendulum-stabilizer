# inverted-pendulum-stabilizer
Project of Group-9 for Gebze Technical University CSE396 class which aims to balance a rod while it is upright, from the initial state looking downwards using RL and LQR approaches selectable from a PC GUI control panel.  

## Project layout
- `src/firmware/` — control loop on the microcontroller (separate team, own toolchain)
- `src/gui/` — C++20 desktop app (GLFW, OpenGL 3.3, Dear ImGui with docking, ImPlot, assimp, libserialport):
  - `core/` — protocol types, telemetry/ack parser, command encoder, `PendulumLink` (`pendulum_gui_core`, testable without a display or serial port)
  - `app/` — executable: serial port, docking windows, live plots, 3D digital twin, control panel, emergency stop
  - `tests/` — unit tests for `core/`, run with `ctest`
  - `libs/` — vendored ImGui, ImPlot, glad, glm
- `src/models/` — `environment.yml` plus the `rl/` and `lqr/` model work

## Setup for development and build
### GUI
Needs a C++20 compiler, CMake 3.25+, Ninja, GLFW, assimp, libserialport and pkg-config.
#### Arch
`sudo pacman -S base-devel cmake ninja glfw assimp libserialport pkgconf`

#### Ubuntu
`sudo apt-get update && sudo apt-get install -y build-essential cmake ninja-build pkg-config libglfw3-dev libgl1-mesa-dev libassimp-dev libserialport-dev libx11-dev`

#### Windows (MSYS2)
1. Install [MSYS2](https://www.msys2.org/) and open the "MSYS2 MINGW64" shell.
2. `pacman -S --needed mingw-w64-x86_64-toolchain mingw-w64-x86_64-cmake mingw-w64-x86_64-ninja mingw-w64-x86_64-pkgconf mingw-w64-x86_64-glfw mingw-w64-x86_64-assimp mingw-w64-x86_64-libserialport`
3. Add `C:\msys64\mingw64\bin` to `PATH` so CMake finds the compiler and libraries.

### Models
Run `conda env create -f src/models/environment.yml` to create the conda environment.

### Firmware

## Building
Every part is an independent project with its own build. There is no top-level
CMake file on purpose: the firmware, the GUI and the models never share compiled
code or toolchains.

### GUI
Needs Ninja, because the presets use it.
```bash
cd src/gui
cmake --preset debug          # configure into src/gui/build/debug
cmake --build --preset debug  # build
ctest --preset debug          # run unit tests
```
`src/gui/build.sh` and `src/gui/build.bat` do the first two steps for you.
Without presets: `cmake -S . -B build && cmake --build build`.
Only the core library and its tests, without GLFW/assimp/libserialport:
`cmake -S . -B build/core-only -G Ninja -DPENDULUM_BUILD_APP=OFF && cmake --build build/core-only && ctest --test-dir build/core-only`.

Recording and replay: the "Recording" window writes the live link to `recordings/pendulum_YYYYMMDD_HHMMSS.csv` (working directory, git-ignored) and replays a file into the plots and the twin; replay is only available while no link is connected, so it never touches a device.
CSV: line 1 `#pendulum_recording,version=1`, line 2 the column names, then one row per record with a `kind` column (`telemetry`, `command`, `ack`, `mode`, `fault`); load it with `pandas.read_csv(path, comment="#")` or open it in Excel. Layout details: `src/gui/core/recording_format.h`.
The "Comparison" window lists runs (swing-up/stabilize phases) of the live session or the replayed file with swing-up time, settle time, angle RMS, rail use and how each ended, per controller, and exports them as `recordings/comparison_*.csv`.
Cart control: the "Control" window has a target slider (+-0.378 m, Center) and, in idle, hold Left / Right (arrow keys while the window has focus and no text field is active, or the on-screen arrows) to drive the cart at 0.1/0.2/0.3 m/s with the mobile app's end fade; in hold upright the same keys move the target. Releasing sends `drive 0` and the device's dead-man stops the cart. Space stays the emergency stop. The 3D twin and the cart position plot mark the soft limit (+-0.378 m) and the rail ends (+-0.42 m).
Reconnect: the last port and controller are remembered in `pendulum_gui_settings.txt` (working directory) and only pre-select or hint, nothing is sent on startup. A real port that drops by itself is retried every second ("Reconnecting...", Cancel to stop); nothing is resent after it comes back, so confirm the controller again. The simulator never reconnects.
Safety: an emergency stop stays latched across a dropped cable and reconnects until the device acknowledges Idle; a dropped link with an unconfirmed or unreleased stop is not reopened automatically, and an unconfirmed stop is sent again when you reconnect. Recordings carry `source=simulation|serial:<port>` in the header (simulator files are named `sim_*.csv`); the live comparison log restarts when the source changes.
Dev flags (visual checks): `pendulum-gui --simulate [--sim-script swing_up] --screenshot out.png [--frames 900]` connects only the built-in simulator, optionally starts a swing-up, renders offscreen and writes a PNG. The window layout is saved to the git-ignored `imgui.ini`; a first launch starts from `imgui_default.ini`.
Plots: Pause freezes the view (data keeps being collected), the window is 5/10/20 s, and "Save plot data" writes the visible window to `recordings/plot_YYYYMMDD_HHMMSS.csv`.

### Models
```bash
conda env create -f src/models/environment.yml
conda activate inverted-pendulum
cd src/models && pytest
```

### Firmware




