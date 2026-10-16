# MISSTEP C++ / raylib smoke test

A small Windows prototype for checking the MSVC x64 toolchain, raylib rendering, first-person controls, and wall collision. It is independent of the Python/Ursina game and uses only raylib primitives.

## Requirements

- Windows 10 or 11
- Visual Studio 2022 Build Tools with the C++ x64 toolchain
- CMake 3.21 or newer
- Git
- Network access during the first configure, so CMake FetchContent can clone raylib 5.5

## Build

Open **x64 Native Tools Command Prompt for VS 2022** or a PowerShell where the Visual Studio C++ tools are available, then run:

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Debug
```

## Run

```powershell
.\build\Debug\misstep_smoke.exe
```

## Controls

- **WASD**: move; diagonal movement is normalized
- **Mouse**: look around while captured
- **Esc**: release the cursor
- **Left-click**: capture it again
- FPS is displayed in the upper-right corner

Mouse sensitivity and movement speed are the `kMouseSensitivity` and `kMoveSpeed` constants near the top of `src/main.cpp`.

Movement checks wall bounds separately on the X and Z axes, allowing the player to slide along a wall. The walls, floor, and floor grid are drawn with raylib primitives; there are no external assets.
