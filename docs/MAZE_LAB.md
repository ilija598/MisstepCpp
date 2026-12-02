# MISSTEP maze and SHIFT laboratory

This console executable links the same `misstep_maze_core` library as the raylib game. The shared library contains `Maze::generate`, maze validation, BFS routing, the MISSTEP detector, and `ShiftSystem::attempt`. The laboratory has no raylib, graphics, audio, or enemy AI dependency.

## Build and run (PowerShell, Visual Studio 2022 Build Tools)

From the repository root:

```powershell
cmake -S . -B build-vs2022-x64 -G "Visual Studio 17 2022" -A x64
cmake --build build-vs2022-x64 --config Debug
.\build-vs2022-x64\Debug\misstep_maze_lab.exe --seed 12622638950133811360 --width 31 --height 25
```

For a build that never configures or fetches raylib:

```powershell
cmake -S . -B build-maze-lab-only -G "Visual Studio 17 2022" -A x64 -DMISSTEP_BUILD_GAME=OFF
cmake --build build-maze-lab-only --config Debug
.\build-maze-lab-only\Debug\misstep_maze_lab.exe --seed 12622638950133811360
```

`--seed` accepts the full decimal `uint64` range. Omit it for a random seed. `--width` and `--height` must be odd and at least 3; the default is 31×25. Optional `--strategy ORIGINAL|QUALITY` defaults to the production `ORIGINAL` selection. Optional `--enemy-cell X,Y` supplies a **fixed**, walkable protected enemy position; without it, no enemy is modeled. `--help` lists options. `--self-test` runs a deterministic 600-maze and SHIFT replay check.

Interactive commands: **ENTER** simulates one eligible wrong-route incident and attempts one real SHIFT, **R** starts a new random seed, **T** regenerates the current seed, **M** prints the current binary matrix, and **Q** quits. R/T start a fresh run and overwrite that run's lab outputs.

## Mathematical model

The matrix is indexed as `grid[y][x]`, with `0` for a solid cell and `1` for a walkable cell. Orthogonally adjacent walkable cells are graph vertices connected by edges. The report independently counts vertices V, edges E, connected components C, and cycle rank `E - V + C`. A dead end has degree 1; a junction has degree at least 3. The longest corridor uses the production metric. BFS distances count graph edges. A fully open 2×2 contains four walkable cells. Percent walkable is `100V/(width×height)`.

The generated maze must have a closed outer border, one connected walkable region, a reachable exit, and zero fully open 2×2 blocks. A committed SHIFT changes exactly one `1→0` cell and one `0→1` cell; the laboratory checks this after each successful transaction.

## Actual generation behavior

`Maze::generate` in `src/maze_generator.cpp` is the production implementation moved unchanged from `src/maze.cpp`. It seeds `std::mt19937_64`, starts at `(1,1)`, and uses a Growing Tree active list. Each selection chooses the newest cell with probability 0.50 or samples an active cell uniformly using the existing bounded rejection sampler. Neighbors are enumerated north, south, west, east at two-cell offsets. The generator then reduces dead ends by opening eligible walls between opposite walkable neighbors. It refuses openings that create an open 2×2, shuffles eligible walls with the same RNG, and prefers openings more than Manhattan distance 2 apart. The default reduction target is 15% of initial dead ends, rounded by the existing Python-compatible rounding helper.

Exit selection considers reachable interior cells. It prefers the bottom-right region with at least the configured minimum BFS path of 26; documented fallbacks then consider any cell meeting that minimum, reachable cells in the preferred region, and finally any reachable interior cell. Within a group it maximizes BFS distance, then Manhattan distance, squared Euclidean distance, then row/column order. Up to 20 generation attempts are evaluated against the existing junction and corridor-length thresholds, with the established best-candidate fallback. No laboratory-specific generation rule exists.

## Real SHIFT transaction and simulation

`tools/maze_lab_main.cpp` searches for reachable off-route branches at junctions on the detector's current route. It replays a BFS approach and wrong-branch traversal through `MisstepDetector::update`, one orthogonally adjacent cell at a time. It accepts only a detector-issued `MisstepConfirmed` event after the real grace interval. On ENTER it explicitly advances a preceding 15-second cooldown, if active. The movement trace and event context are printed and exported. If no event is eligible, the reason and search counts are reported without mutating the maze.

The event is passed to the unchanged production `ShiftSystem::attempt` candidate search and atomic commit. The optional `ShiftTrace` observes each evaluated pair, its actual rejection reason, and each valid QUALITY score without changing ordering. ORIGINAL accepts the first safe candidate in production enumeration order. QUALITY minimizes its existing 11-component lexicographic tuple in the first tier with a safe pair. The output shows opening and closing cells, distance tier, route effects, every evaluated pair, and whether the selected pair passed physical and topology checks. The shared `Maze::shiftedCopy` optionally supplies the actual validation failures to that trace.

SHIFT protects the border, start, exit, simulated player cell, player square footprint, and an optional enemy cell/footprint. Its existing candidate selection uses local opening/closing distance limits, wrong-branch context, route-change requirements, connectivity, open-2×2 protection, and occupancy checks. A failed attempt does not increment revision or mutate the matrix. Successful attempts accumulate, and the detector reference route is rebuilt from the committed topology.

## Files and reproducibility

The lab writes only to `lab_output/`:

- `initial_matrix.txt`: original plain binary matrix, unchanged during SHIFT attempts.
- `current_matrix.txt`: current plain binary matrix, overwritten after each success.
- `events.csv`: seed, dimensions, strategy, optional protected enemy cell, event context, legal cell-movement trace, result, pair, and candidate counts.
- `analysis.txt`: console analysis, including complete original/current matrices and an annotated diff after success. `X` marks a closure, `O` an opening, `S` start, `E` exit, and `P` simulated player. Plain binary files remain authoritative for exact comparison.

The game and lab use the same compiled `Maze::generate`, `Maze::shiftedCopy`, `MisstepDetector`, `FindShortestPath`, and `ShiftSystem::attempt`. Seed, dimensions, strategy, initial enemy cell, and movement/event sequence reproduce results on the same build. Random-seed mode prints the selected 64-bit seed. The existing generator's seeded output was compared against pre-extraction game output for several fixed seeds and representative dimensions.

## Simulation limits

The laboratory uses legal **grid-cell** movement, not continuous raylib player movement or real elapsed travel time. It advances the grace and cooldown clocks explicitly. The optional enemy is a static protected position; enemy movement, perception, and capture are absent. The scenario search chooses the first detector-confirmable wrong branch in deterministic route/neighbor/BFS order. This is a controlled laboratory event, not a statistical model of how players choose routes. These limits affect the representativeness of SHIFT sequences, while the generation, detector decisions, candidate search, validation, and commit code remain shared with the game.
