# MISSTEP C++ / raylib smoke test

A small Windows prototype for validating the C++20/MSVC toolchain, raylib rendering, first-person controls, wall collision, and seeded procedural maze generation. It is independent of the Python/Ursina game and uses raylib primitives.

## Requirements

- Windows 10 or 11
- Visual Studio 2022 Build Tools with the x64 C++ toolchain
- CMake 3.21 or newer
- Git
- Network access for the first CMake configure unless raylib 5.5 is already cached

## Build

Open an x64 Native Tools Command Prompt for VS 2022 or PowerShell with the Visual Studio C++ tools available:

    cmake -S . -B build-vs2022-x64 -G "Visual Studio 17 2022" -A x64
    cmake --build build-vs2022-x64 --config Debug

## Run

    .\build-vs2022-x64\Debug\misstep_smoke.exe

The default maze is 31 by 25 cells. R generates a new seed; T reproduces the current seed. The terminal prints seed, size, start, exit, a row-major matrix (`0` wall, `1` walkable, `S` start, `E` exit), and topology metrics. Each playable run overwrites `debug/start_matrix.txt` with strictly binary rows and `debug/start_matrix_visual.txt` with the annotated rows, each including a final newline. `debug/end_matrix.txt` begins with the same binary topology and is overwritten after each successful SHIFT.

Run the deterministic validation sweep:

    .\build-vs2022-x64\Debug\misstep_smoke.exe --validate

Print three fixed-seed samples:

    .\build-vs2022-x64\Debug\misstep_smoke.exe --samples

Inspect a specific 31x25 seed without launching a window or overwriting the run snapshot:

    .\build-vs2022-x64\Debug\misstep_smoke.exe --inspect-seed 10839698101351714703

## Controls

- WASD: move; diagonal movement is normalized
- Left Shift while moving: sprint while stamina permits
- Mouse: look around while captured
- Esc: release the cursor
- Left-click: capture it again
- R: generate a new seed
- T: regenerate the same seed
- F1: show or hide maze statistics
- F2: Small scale (CELL_SIZE 1.5, WALL_HEIGHT 3.0)
- F3: Medium scale (CELL_SIZE 3.0, WALL_HEIGHT 3.0); default
- F4: Large scale (CELL_SIZE 4.0, WALL_HEIGHT 3.0)
- F5: toggle the floor-level shortest-route debug guide (on by default)
- F6: show or hide extra MISSTEP cell, reference revision, active junction/branch, and suppression details (on by default); state and timers remain visible
- FPS appears in the upper-right corner

The exit is shown as a bright green marker. Reaching within 1.4 world units in X/Z completes the run and freezes movement and the elapsed timer. Press R to start a new maze or T to replay the same seed after escaping. `--route-test` runs headless BFS, grid conversion, exit-distance, and lifecycle checks.

MISSTEP detection measures a wrong junction branch against the route fixed at run start. Depth four starts a five-second confirmation; an off-route dead end can start its own five-second confirmation sooner. Returning to the valid route cancels a pending event. Each confirmation starts a 15-second MISSTEP cooldown and makes one SHIFT attempt. SHIFT closes one nearby corridor cell and opens one nearby wall only when the complete pair passes topology and player-clearance checks. A successful closure is tinted red, the F5 guide and route reference rebuild, and the full current maze prints to the console with S/E markers. `debug/end_matrix.txt` records the matching binary topology. Failed attempts print a reason without a new matrix. The original `debug/start_matrix.txt` and `debug/start_matrix_visual.txt` remain the run-start snapshots. `--misstep-test` and `--shift-test` check the detector and transaction separately.

Gameplay uses the ORIGINAL SHIFT candidate strategy. QUALITY is an experimental
A/B strategy and is not enabled for ordinary runs. See
`docs/SHIFT_QUALITY_AB_TEST.md` and `docs/MIGRATION_PLAN.md` for results and
the current known issues.

Exit placement first considers reachable interior cells in the bottom quarter of interior rows and the right half of interior columns, with BFS distance at least 26. For 31x25, this means `x >= 16` and `y >= 18`, excluding the border. Within the selected candidate group, the greatest BFS distance wins; ties use greater Manhattan distance, then squared Euclidean distance, then `(y,x)`. If the preferred group is empty, fallback order is: any interior cell meeting the 26-step minimum; then any reachable cell in the preferred region; then any reachable interior cell. Each fallback is labeled in the metrics. The exit selection never changes the binary grid. `--validate` reports exit-region failures and placement fallbacks separately from generator-quality fallbacks.

The HUD reports the active scale, CELL_SIZE, and WALL_HEIGHT. Switching scale preserves the player's continuous grid-space location and does not regenerate the maze. Movement speed and collision radius scale with cell size; eye height and mouse sensitivity remain fixed. Movement checks collisions separately on the X and Z axes so the player can slide along walls.

## Stamina

The C++ player uses the approved stamina v2 rules: walking speed 5, maximum sprint speed 8, maximum stamina 100%, and normal sprint drain 25 points/second. At or below 50%, the player is FATIGUED and sprint drain becomes 31.25 points/second (125%). While sprinting, speed is `walkSpeed + (maxSprintSpeed - walkSpeed) × clamp(stamina / 100, 0.5, 1.0)`: 8 at full stamina, 7.25 at 75%, and 6.5 at or below 50%. FATIGUED walking remains speed 5.

At zero, the player becomes EXHAUSTED, moves at speed 3.5, and cannot sprint. Holding Shift freezes recovery; releasing it restores 5 points/second. The player remains EXHAUSTED at exactly 25% and transitions to FATIGUED above 25%. Sprint requires a fresh Shift press after recovery. Outside exhaustion, regeneration remains 18 points/second after a 1-second delay without sprinting. The HUD shows the state, stamina percentage, and effective world speed. It resets on R/T restart and remains visible after escape. `--stamina-test` covers state transitions and frame-time scaling.

Python's current `UNLIMITED_STAMINA = True` is a testing setting that keeps the bar full. C++ uses finite stamina for this playable milestone so sprint drain and recovery can be evaluated. The existing scale presets still multiply both walk and sprint speed by `CELL_SIZE / 3.0`.

## Generator behavior

The binary grid uses 0 for walls and 1 for walkable cells. Growing Tree uses the Python selection rule: choose the newest active cell with 50% probability; otherwise choose a uniformly sampled active cell. Neighbor order is north, south, west, east. The C++ PRNG is std::mt19937_64 with a stable bounded sampler. Equal C++ seeds and dimensions reproduce the same maze; exact Python seed parity is not expected.

After the spanning-tree phase, loop openings target removal of 15% of the initial dead ends using Python-compatible ties-to-even rounding. Candidates must be interior walls between exactly opposite walkable neighbors, touch a current dead end, reduce the dead-end count by a positive amount no greater than the remaining target, and avoid fully open 2x2 blocks. Candidates are shuffled deterministically. Openings are spaced more than two Manhattan cells apart when possible; when no spaced candidate remains, selection falls back to the full candidate list.

Generation retries up to 20 times. A candidate passes when its farthest reachable path meets the configured minimum, its junction count meets the Python size-dependent threshold, and its longest corridor stays within the Python limit. The minimum junction count is zero when either dimension is under 19; otherwise it is max(8, logical_cells / 8). The corridor limit is 14 unless both dimensions are at least 19, when it is 16. If no attempt passes, the best candidate is selected by the Python score: path requirement met, then junctions times 10 minus longest corridor, then farthest-path length. The selected exit can have a shorter route than the farthest reachable cell because of the preferred region. The interactive game uses the 26-step minimum exit path from Python config.py when feasible.

C++ accepts dimensions of at least 3, including rectangular and even sizes. Python requires odd dimensions of at least 5. For even C++ dimensions, the Growing Tree lattice still uses odd-indexed nodes; any unmatched interior strip remains wall and the outer boundary stays closed. The default C++ maze is 31 by 25, with square world-space cells.

## Validation and metrics

The validation sweep checks 600 seeds at 5x5, 7x9, 15x15, 21x17, 31x25, and 32x24. It verifies repeatability, closed boundaries, connected walkable cells, start-to-exit reachability, exit-zone priority, cycle-rank correctness, dead-end-removal limits, no open 2x2 blocks, and bounds handling. The output reports dead-end ratio, junctions, independent cycles, longest corridor, shortest path, generation attempts, exit-region failures, placement fallbacks, and generator-quality fallbacks. `--matrix-test` checks binary serialization and overwrite behavior.

A dead end has exactly one orthogonal walkable neighbor; a junction has at least three. Independent cycles in a connected maze are E - V + 1. Shortest path is the BFS edge count from start to exit. A corridor segment counts grid edges between cells whose degree is not two. Walkable percentage is measured against all grid cells; an open 2x2 is a fully walkable adjacent block.
