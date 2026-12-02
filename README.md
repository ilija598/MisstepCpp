# MISSTEP — Procedural Horror Maze Game

MISSTEP is a playable C++20 and raylib prototype of a first-person horror maze. Each run generates a seeded binary maze. Leaving the correct route can confirm a MISSTEP, which attempts a persistent SHIFT: one passage closes while one wall opens. A deterministic enemy patrols, spots and pursues the player, responds to successful SHIFTs, and can catch the player. Reaching the exit completes the run.

This repository is under active development. It contains the game, automated regression checks, and a console-only Maze Lab for studying maze generation and SHIFT topology. The original Python/Ursina game is a behavioral reference and is not included here.

## Current development status

The game has first-person movement and collision, stamina and sprinting, deterministic maze generation, an exit and escape timer, wrong-route detection, atomic SHIFT transactions, enemy patrol/perception/pursuit, and caught/escaped end states. Visuals use raylib primitives and debug overlays. The experimental QUALITY SHIFT ranking is available for comparison; normal gameplay uses ORIGINAL selection.

Menus, production art, audio, full enemy search behavior, and broad manual gameplay validation remain unfinished. There is no packaged release or gameplay video in this repository.

## Gameplay and controls

Navigate toward the visible exit while managing sprint stamina and avoiding the enemy. A wrong turn can start a grace timer. A confirmed MISSTEP starts a 15-second cooldown and makes one SHIFT attempt. A successful SHIFT permanently changes two cells, updates routes and collision, and alerts the enemy to the player's cell at that moment. The enemy does not receive later hidden positions from that alert.

| Control | Action |
| --- | --- |
| WASD / mouse | Move / look |
| Left Shift | Sprint while stamina permits |
| Esc / left click | Release / recapture mouse |
| R / T | New seed / restart the same seed |
| F1 | Maze statistics |
| F2 / F3 / F4 | Small / Medium / Large development scale; Medium (3.0) is the default |
| F5 | Toggle the shortest-path debug guide |
| F6 | Toggle detailed MISSTEP diagnostics |
| F7 | Toggle enemy diagnostics |

The route guide and diagnostic overlays are development aids, not intended final presentation.

## Maze generation

The binary grid uses **0 = wall** and **1 = walkable**. The production generator uses seeded Growing Tree selection: 50% newest active cell, otherwise a uniformly sampled active cell. It then opens selected walls to reduce dead ends while protecting solid borders and avoiding fully open 2×2 blocks. It evaluates up to 20 attempts against junction, corridor-length, and path requirements, using a deterministic fallback. The exit is selected from reachable interior cells, preferring the bottom-right region and a sufficiently long BFS path when feasible.

The generator implementation is in [src/maze_generator.cpp](src/maze_generator.cpp); matrix representation and validation are in [src/maze.cpp](src/maze.cpp). Equal C++ seeds and dimensions reproduce the same matrix and exit. Exact cross-language seed parity with Python is not claimed.

## MISSTEP and SHIFT

[src/misstep_detector.cpp](src/misstep_detector.cpp) tracks committed wrong-route decisions against a reference route. The normal threshold is four cells of wrong-route depth; dead ends have a separate confirmation rule. Grace is five seconds. Confirming starts a 15-second cooldown.

[src/shift_system.cpp](src/shift_system.cpp) searches local closure/opening pairs in deterministic order. It validates each proposed complete grid before committing either change. Checks include border and start/exit protection, player and enemy occupancy, physical footprint clearance, connectivity, player-to-exit routing, and no fully open 2×2. ORIGINAL accepts the first safe pair. QUALITY ranks safe pairs for an opt-in experiment and is not the gameplay default. See [SHIFT port rules](docs/SHIFT_PORT_RULES.md), the [topology audit](docs/SHIFT_TOPOLOGY_AUDIT.md), [stress test](docs/SHIFT_STRESS_TEST.md), and [QUALITY A/B report](docs/SHIFT_QUALITY_AB_TEST.md).

## Enemy AI

[src/enemy_roam.cpp](src/enemy_roam.cpp) implements seeded patrols along the first half of the original start-to-exit route, BFS waypoint navigation, wall-aware forward vision, a spotting delay, close-range awareness, pursuit of observed locations, limited lost-sight investigation, and physical capture. A successful SHIFT supplies a one-time player-cell snapshot. Paths are rebuilt against the live maze after topology changes. The enemy remains a colored primitive; full SEARCH behavior, models, and animations are not implemented.

## Technology and development workflow

- C++20, CMake, MSVC x64, and raylib 5.5 (pinned through CMake FetchContent).
- Raylib primitives for the current 3D game; no external engine framework.
- OpenAI Codex is the **primary implementation agent**. The human developer handles creative direction, gameplay design, architecture decisions, testing, debugging, validation, and iterative improvements. This repository does not claim that all code was handwritten.

## Build on Windows

Requirements: Windows 10/11, Visual Studio 2022 Build Tools with the C++ x64 toolchain, CMake 3.21+, and Git. The first configure needs network access to obtain raylib 5.5 unless CMake has cached it. From the repository root in PowerShell:

```powershell
cmake -S . -B build-vs2022-x64 -G "Visual Studio 17 2022" -A x64
cmake --build build-vs2022-x64 --config Debug
```

No full Visual Studio IDE is required.

## Run the game

```powershell
.\build-vs2022-x64\Debug\misstep_smoke.exe
```

## Run the standalone Maze Lab

The console lab links the **same** maze generator, route model, MISSTEP detector, and SHIFT transaction code as the game. It reports graph metrics, candidate decisions, matrix diffs, and reproducible events without raylib.

```powershell
.\build-vs2022-x64\Debug\misstep_maze_lab.exe --seed 12622638950133811360
```

In the lab, **Enter** attempts one simulated MISSTEP and SHIFT; **R** starts a new seed, **T** repeats the seed, **M** prints the current matrix, and **Q** quits. For a raylib-free lab build, configure with `-DMISSTEP_BUILD_GAME=OFF`. See [Maze Lab documentation](docs/MAZE_LAB.md). The `za stojceta/` folder is a copied researcher handoff; `src/` is the canonical implementation.

## Automated checks

Run these from the repository root after building:

```powershell
.\build-vs2022-x64\Debug\misstep_smoke.exe --validate
.\build-vs2022-x64\Debug\misstep_smoke.exe --route-test
.\build-vs2022-x64\Debug\misstep_smoke.exe --stamina-test
.\build-vs2022-x64\Debug\misstep_smoke.exe --misstep-test
.\build-vs2022-x64\Debug\misstep_smoke.exe --shift-test
.\build-vs2022-x64\Debug\misstep_smoke.exe --enemy-test
.\build-vs2022-x64\Debug\misstep_smoke.exe --lifecycle-test
.\build-vs2022-x64\Debug\misstep_smoke.exe --matrix-test
.\build-vs2022-x64\Debug\misstep_maze_lab.exe --self-test
```

`--validate` checks 600 generated mazes. Additional `--shift-audit`, `--shift-stress-test`, and `--shift-quality-ab` modes produce analysis data under ignored `debug/`.

## Project structure

| Path | Purpose |
| --- | --- |
| `src/main.cpp` | Game entry point, raylib loop, rendering, and integration |
| `src/maze_generator.cpp`, `src/maze.cpp` | Generation, matrix, and topology validation |
| `src/misstep_detector.cpp`, `src/shift_system.cpp` | Wrong-route confirmation and SHIFT |
| `src/enemy_roam.cpp`, `src/stamina_state.hpp` | Enemy behavior and stamina |
| `src/*_tests.cpp` | Regression suites |
| `tools/maze_lab_main.cpp` | Standalone mathematical lab |
| `docs/` | Migration notes and topology studies |
| `za stojceta/` | Copied source and reports for independent mathematical review |

Generated builds and matrix logs are ignored by Git.

## Known limitations

This is a development prototype with primitive graphics and debug-heavy HUD. Enemy investigation is bounded and does not implement a full SEARCH mode. The QUALITY SHIFT experiment is not enabled in ordinary play. An observed dead-end MISSTEP confirmation at depth 1 after a prior depth 4 has not been reproduced with a complete movement trace; see [migration notes](docs/MIGRATION_PLAN.md). Automated checks do not replace extended manual first-person playtesting. No open-source license has been selected yet.
