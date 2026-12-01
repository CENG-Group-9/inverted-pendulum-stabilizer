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

### Models
```bash
conda env create -f src/models/environment.yml
conda activate inverted-pendulum
cd src/models && pytest
```

### Firmware




