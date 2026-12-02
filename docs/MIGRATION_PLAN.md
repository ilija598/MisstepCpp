# MISSTEP Python to C++ Migration Plan

This document records the initial source audit and the C++ parity roadmap. The sibling Python/Ursina project is the behavioral reference. C++ implementation work belongs in this repository.

The audit used the source modules listed below, the local asset inventory, and the current C++ sources. No Python files were modified and no debug logs were read. Findings describe inspected implementation, not guaranteed interactive parity.

## 1. Python subsystem inventory

| System | Python source and ownership | Existing behavior and invariants |
|---|---|---|
| Entry and lifecycle | `main.py`; `game.py:MisstepGame.__init__`, `_start_run`, `restart_run`, `_destroy_run`, `run` | `main.py` configures logging before Ursina startup. `MisstepGame` chooses a random odd maze size and creates one run. Restart is guarded against reentry, destroys run-owned systems/entities, then constructs a fresh run. |
| Per-frame orchestration | `game.py:GameCoordinator.update`, `process_cell`, `synchronize_recovery`, `_handle_decision_result` | Gates updates on run state and walkability; orders decisions, SHIFT, route/debug refresh, manager and enemy updates. Recovery synchronizes decision and SHIFT cell tracking. |
| Maze representation and generation | `maze/cell.py:Cell`; `maze/generator.py:Maze`, `MazeGenerator.generate`, `_generate_once`, `_add_loops`, `_topology_quality`, `_minimum_junctions`, `_maximum_corridor_segment` | `Maze.grid[y][x]` is binary (`0` wall, `1` walkable), and logical topology is independent of Ursina entities. Growing Tree starts at `(1,1)`, picks newest active cell with configurable bias or a random active cell, and carves a connecting cell. Loop postprocessing opens straight-through interior walls to reduce dead ends, prefers spaced openings and rejects fully open 2x2 blocks. It tries up to 20 candidates against farthest-exit path, junction and corridor limits, then chooses a scored fallback. Outer boundary stays closed; exit is a farthest BFS cell with deterministic geometry/row/column tie-breaking. |
| Topology queries and safety | `maze/generator.py:reachable_from`, `find_shortest_path`, `has_path`, `_changes_valid`, `path_after_changes`, `changes_are_safe`, `apply_changes` | BFS supplies reachability and shortest routes. Proposed edits are simulated and restored before commit. Changes must be interior, exclude player/start/exit, and leave player-to-exit connected. |
| Decision registry | `maze/decision_points.py:DecisionPointRegistry._build`, `branch_depth`, `has_basic_shift` | Decision entries are arrival-specific. Real junctions must satisfy branch-depth/forward constraints and have a route-consistent correct branch. Optional SHIFT-plan certification does not mutate topology. |
| Player, camera, collision, stamina | `player/controller.py:StaminaState.update`, `MisstepPlayer.update`, `_update_look_and_direction`, `_update_vertical_motion`, `_move_with_wall_sliding`, `_nearest_horizontal_wall_hit`, `_enforce_wall_clearance`, `_restore_horizontal`, `destroy_run` | Look, vertical motion and horizontal collision are separated. Horizontal motion sweeps wall contacts, applies radius/skin, removes inward motion while preserving tangential sliding, performs shallow AABB depenetration and only rolls back on invalid embedding. Stamina handles sprint drain, regeneration delay and exhaustion threshold; current config enables unlimited stamina for testing. `StaminaBar` reflects state. |
| Safe position and recovery | `systems/safety.py:world_to_cell`, `current_cell`, `_record_safe_position`, `_recovery_sample`, `_update_stuck_detection`, `_recover`, `update` | Tracks safe grounded/walkable positions and recovers from invalid cells, falls or persistent stuck states using recent history. Coordinator resynchronizes logical systems after recovery. |
| Exit and route | `maze/generator.py` BFS/farthest exit; `maze/renderer.py:world_position`, `create_exit`, `set_exit_guide`; `systems/game_manager.py:update` | Exit is fixed at generation. Renderer creates exit and optional shortest-path guide. Manager ends the run when XZ distance is below `EXIT_REACH_DISTANCE`. After successful SHIFT, the guide is rebuilt from the current player cell. |
| MISSTEP/wrong route | `systems/decision_system.py:update`, `_begin_junction`, `_resolve_active`, `_update_pending_misstep`, `_rebuild_valid_route`, `recalculate_path`, `synchronize_recovery`; `game.py` coordinator methods | A branch commits only after entering an outgoing branch cell; standing in the junction does not resolve it. Current shortest path defines correct direction. Wrong choices use configured confirmation time/distance and grace behavior, emit once, and are scheduled by coordinator. Dead ends have separate latch and enemy-aware grace/escalation behavior. Recovery and topology changes reset/rebuild route state. |
| SHIFT transaction | `systems/shift_system.py:schedule`, `update`, `_find_shift_candidates`, `_close_candidates`, `_candidate_still_safe`, `_player_clear_of_closure`, `_validate_render_and_colliders`, `try_shift`, temporary passage methods; `maze/generator.py` topology transaction helpers | Delay/cooldown gate requests. Candidate changes are validated atomically; player/start/fixed exit are protected and exit reachability is required. A closure may wait for physical clearance. Logical mutation precedes renderer refresh and visual/collider validation; invalid results roll back. Temporary openings close only after safe crossing. Preserve rules and timing exactly. |
| Renderer/world refresh | `maze/renderer.py:MazeRenderer.build`, `_render_cell`, `_build_visual_chunk`, `refresh_cells`, `validate_render_state`, `validate_region`, `create_exit`, `destroy_run` | Renderer owns presentation/colliders separately from topology. Static wall surfaces are chunked; local refresh destroys/rebuilds changed cells and neighbors. Exit guide and debug markers are collider-free. |
| Enemy AI/navigation | `enemy/controller.py:_choose_spawn`, `_can_see_player`, `_repath_to`, target selection, `_begin_chase`, `_begin_investigation`, `_begin_search`, `_refresh_after_shift`, `update`, `_move`, `player_caught`; `enemy/decision_provider.py` | ROAM chooses connected random targets without player tracking. LOS plus spotting delay starts CHASE; lost-sight grace starts INVESTIGATE to last-seen cell; arrival begins timed local SEARCH, then returns to ROAM. BFS paths refresh after SHIFT toward the existing AI target without granting new player knowledge. Catch range ends the run. Optional LLM affects search choice only and validates request generation, candidate, reachability and state; deterministic provider is fallback. |
| Game state and UI | `systems/game_manager.py:show_decision_result`, `show_shift`, `update`, `show_caught`, `_finish`, `request_restart`, `destroy`; `systems/debug_overlay.py` | RUNNING accepts transient feedback and gameplay. ESCAPED/CAUGHT stop player control, release cursor, save end matrix, show terminal message/restart button. Debug HUD covers player, maze, route, SHIFT and enemy; performance overlay reports periodic timings/counts. No main menu/settings/saves are present. |
| Difficulty/config | `config.py`; constructor wiring in `game.py` | Most tuning is centralized constants: maze quality, route/grace rules, movement, stamina, recovery, SHIFT, enemy and optional LLM values. `DIFFICULTY` is a logged label; do not infer profile switching not present in source. |
| Logging/debug exports | `app_logging.py`, `debug_output.py`, `systems/debug_overlay.py`, `game.py` | Console messages are also appended to `game.log`; matrix snapshots are written at run start/end. Log families include maze, decision, MISSTEP, SHIFT, safety, enemy and performance. Matrix files are diagnostics, not generation inputs. |

### Python asset inventory

- `Stones & Brick Textures/` has 13 PNG/JPG textures. Current `maze/renderer.py` assigns Meshy industrial concrete to normal walls and floor (`future assets/Meshy_AI_industrial_concrete_wall_texture.png`, `...floor_texture.png`), `Darkmetal_Texture.png` to SHIFT walls, and `Brick_Texture.png` to decision/divider surfaces.
- `future assets/release.zip` lists `modular_walls.fbx` and door, floor, inside/outside wall, and window PNGs. It was inspected by archive listing only; raylib mesh/material/UV compatibility is untested.
- `future assets/Characters_psx.rar` contains many named character/monster FBX files and a Blender file. Filenames are not visual inspection; no model rendering or animation playback was verified. License and C++ import compatibility are unknown.
- `future assets/` also has older source-review archives; active source is authoritative. No sound/music assets are present in the active local asset folders. No license terms were verified.
- `assets/README.txt` is a placeholder. C++ currently uses raylib primitives and has no production texture/model/audio loading.

## 2. Existing C++ implementation status

**Verified** means code plus build/automated checks support it, not full interactive parity. **Implemented, gameplay check needed** means a code path exists but needs live comparison. **Missing** means no C++ subsystem exists. **Deferred** is out of current scope.

| System | Status | C++ implementation/gap |
|---|---|---|
| Build/window | Implemented, build verified | `CMakeLists.txt`: C++20, CMake FetchContent raylib 5.5. `src/main.cpp`: 1280x720 window and loop. |
| Binary maze/generation/BFS/exit | Verified by automated validation | `src/maze.hpp/.cpp`: deterministic Growing Tree, Python-inspired dead-end/loop rules, topology retries, fixed start and preferred-zone exit, binary matrix output and validation metrics. `--validate` covers 600 seeds across six dimensions for determinism, bounds, boundaries, connectivity, reachability and no open 2x2 blocks. Preserve the topology rules. |
| Grid/world geometry | Implemented; basic automated checks | `src/main.cpp`: centered conversion and F2/F3/F4 scale presets. Medium `CELL_SIZE=3.0`, wall height 3.0 is default; Small/Large are development presets. Scale checks compare conversion and collision at equivalent logical positions. |
| Player camera/movement | Sprint and stamina v2 implemented; remaining movement parity pending | Inline mouse look, normalized WASD, walking/sprinting and scaled speed. `src/stamina_state.hpp` keeps Python's baseline drain and regeneration delay but uses the approved C++ fatigue and exhaustion rules described below. Jump and gravity remain absent. Axis-separated collision permits simple sliding, but does not match Python's swept contact/projection/depenetration pipeline. |
| Floor/walls | Implemented, gameplay check needed | Raylib floor and gray wall cubes. No textures, wall frames/chunking, dynamic collision rebuild or production renderer parity. |
| Start | Implemented, basic check | Spawn uses maze start and faces an adjacent walkable cell. |
| Exit/route | Implemented, automated tests pass; gameplay check needed | `src/route_tracker.hpp/.cpp` provides BFS shortest paths, centered world-to-cell mapping, cell-change route refresh and the Python XZ threshold. `src/main.cpp` draws a raylib primitive marker, completes the run and optionally draws the route. The live guide updates on cell changes and rebuilds after committed SHIFT. |
| Lifecycle/restart | Implemented, automated tests pass; gameplay check needed | `src/game_lifecycle.hpp` models Playing/Completed/Caught/RestartPending/Closing and freezes/resets elapsed time. R starts a new seed and T replays the current seed, including from Completed and Caught. |
| MISSTEP/wrong-route detection | Implemented, automated tests pass; gameplay check needed | `src/misstep_detector.hpp/.cpp` keeps a fixed reference route until successful SHIFT, tracks current graph depth, re-arms an unconfirmed junction after retreat, applies normal/dead-end grace, and separates consumed branches from the 15-second cooldown. `src/main.cpp` shows F6 state and one-shot confirmation/SHIFT diagnostics. Enemy chase escalation remains inactive. |
| SHIFT | Initial persistent pair port implemented, automated tests pass; gameplay check needed | `src/shift_system.hpp/.cpp` uses Python's ordered local close/open search and validates a temporary grid before atomic commit. Raylib render/collision queries read the live grid; F5 and detection routes rebuild on success. The approved 15-second MISSTEP cooldown starts on confirmation. ORIGINAL remains the gameplay strategy; QUALITY is experimental and exercised only by A/B tests. Enemy occupied cell and physical footprint are protected from closure. |
| Enemy route patrol/perception/CHASE/SHIFT alert/capture | Implemented, automated tests pass; gameplay check needed | `src/enemy_roam.hpp/.cpp` fixes the first half of the run-start route as the patrol segment, spawns at its far end, uses live BFS paths and filters former route cells that became walls. Normal range/FOV/wall checks require 0.5 s spotting; separate 2.0-unit 360-degree proximity with clear LOS enters CHASE immediately. Successful SHIFT discloses one player-cell snapshot; path rebuilds never read hidden live coordinates. After reaching memory, a bounded investigation returns to patrol. Swept physical contact enters Caught once. F7 distinguishes vision, proximity and SHIFT knowledge. Route patrol, 120-degree FOV, proximity and bounded investigation are intentional differences from Python. |
| Difficulty/debug/logs | Partial | HUD, seed/metrics, annotated console matrix, binary and visual run-start snapshots, binary `debug/end_matrix.txt` after SHIFT, transition logs and validation modes exist. Config profile mapping, persistent event log and equivalent profiler remain absent. |
| Menus/end states/assets/audio | Partial/deferred | Escape and CAUGHT messages with R/T restart exist; main menu, restart button, texture/model/audio/animation integration remain absent. |
| LLM/multiplayer | Deferred | Explicitly excluded; no C++ implementation planned here. |

## 3. Dependency-aware migration order

1. **Run lifecycle, state and restart.** Establish authoritative run transitions and cleanup before end conditions. The initial transition model is implemented in this pass; full terminal-state cleanup follows when exit/enemy systems exist.
2. **Exit and route model — implemented in this pass.** Uses existing maze data without topology edits; live gameplay verification remains.
3. **Player stamina and remaining movement.** Port sprint/jump/gravity and `StaminaState`, retaining one horizontal collision owner and fixed gameplay cell size 3.0.
4. **MISSTEP route decisions.** Depends on valid cell tracking, route model and recovery synchronization; ports arrival-aware commitment, timers/grace and dead-end latch.
5. **SHIFT transaction/world rebuilding.** Depends on MISSTEP requests, topology transaction API and renderer ownership. Preserve validation, delay, physical clearance, atomic commit, refresh and rollback.
6. **Deterministic enemy/navigation.** Depends on grid/world mapping, BFS, lifecycle, and SHIFT notification; preserve knowledge limitations and state timers.
7. **Difficulty profiles.** Map only real Python config groupings. Do not invent behavior from the `DIFFICULTY` label.
8. **Win/lose UI, debug and logs.** Depends on escape/caught events; port only existing UI/debug behavior, not absent menus/settings/saves.
9. **Asset integration/audio.** Requires format and license decisions; keep asset changes independent of topology/AI. Active local audio is absent.
10. **Final parity testing.** Port focused Python test scenarios, compare fixed-seed event traces and manually verify live timing/collision/visual behavior.

### Cross-system invariants

- Keep binary grid `0=wall`, `1=walkable`; do not modify generation rules. Start remains `(1,1)` and the exit is an interior reachable walkable cell.
- C++ gameplay world scale is fixed to `CELL_SIZE=3.0`; F2/F4 remain developer/debug controls only. Python currently uses 4.0/3.2; document the intentional scale difference in comparisons.
- Exit selection keeps the same maze grid. It prefers reachable cells in the right half of interior columns and bottom quarter of interior rows with BFS distance at least 26. Fallback groups are: any interior cell meeting 26, then any reachable cell in the preferred region, then any reachable interior cell. Each group selects maximum BFS, then larger Manhattan distance, squared Euclidean distance, and `(y,x)` order. This is an intentional deviation from Python's maximum-BFS-only exit selection. Diagnostics label each fallback.
- Maze owns topology. SHIFT alone commits SHIFT mutations. Renderer refresh follows commit and participates in rollback validation.
- Protect start and fixed exit; preserve current player's walkable cell and player-to-exit connectivity after accepted SHIFT.
- Reject invalid player cells before route/decision/SHIFT/enemy logic. Recovery synchronizes every dependent system.
- Decisions are arrival-specific and commit only upon entering a branch. The current shortest path defines the correct branch.
- Preserve configured timers and grace boundaries. Do not replace them with frame-trigger behavior.
- Enemy has no player knowledge absent LOS; after SHIFT it replans toward its current AI target only.
- A terminal state stops gameplay updates. Restart disposes the previous run before constructing the next; prevent duplicate renderers/colliders/overlays/requests.

## 4. Milestone specifications

### Milestone 1 — Run lifecycle, state and restart (transition kernel implemented in this pass)

- **Python source:** `game.py:MisstepGame._start_run`, `restart_run`, `_destroy_run`; `systems/game_manager.py:_finish`, `request_restart`.
- **C++ files:** `src/game_lifecycle.hpp`, `src/main.cpp`.
- **Observable behavior:** initial run is active; R/T use one restart-request transition while preserving new-seed/same-seed behavior; window close enters a terminal closing state. No escape/caught trigger is invented before those systems exist.
- **Automated tests:** `--lifecycle-test` covers initial state, restart request/completion, duplicate request rejection, run counter, close, and rejection after close. `--validate` checks maze behavior remains intact.
- **Manual tests:** launch; R changes seed; T preserves seed; both return player to start; close normally.
- **Completion:** lifecycle model is exercised by app controls and can be tested without opening a graphics window. Escaped/caught states await exit/enemy milestones.

### Milestone 2 — Exit and route model (implemented in this pass)

- **Python source:** `maze/generator.py:reachable_from`, `find_shortest_path`; `maze/renderer.py:world_position`, `create_exit`, `set_exit_guide`; `systems/game_manager.py:update`.
- **C++ files:** `src/route_tracker.hpp/.cpp`, `src/game_lifecycle.hpp`, `src/main.cpp`, `CMakeLists.txt`, `README.md`.
- **Observable behavior:** convert centered world position to logical cell; track/rebuild shortest path only on cell changes; show a fixed-exit primitive; complete at the Python XZ reach threshold; freeze gameplay/time; display victory and elapsed time; permit R/T replay. F5 route guide starts disabled.
- **Automated tests:** `--route-test` verifies BFS path adjacency and length, center-to-cell conversion at each scale, route update on cell transition, strict exit-radius boundary, lifecycle completion, frozen timer and restart reset. `--validate` confirms maze generation remains unchanged.
- **Manual tests:** not performed in this environment. Navigate to the marker, reach the threshold, confirm victory/time and restart with new/same seed.
- **Completion:** implemented and automated checks pass; live-window acceptance remains unverified.

### Milestone 3 — Player stamina and remaining movement

- **Python source:** `config.py` movement/stamina constants; `player/controller.py:StaminaState`, `MisstepPlayer.update`, `_update_vertical_motion`, collision sweep methods.
- **C++ files:** `src/main.cpp`, or one small player-state module if needed.
- **Observable behavior:** sprint, drain, regeneration delay/resume threshold, developer unlimited mode, jump/gravity; preserve single horizontal collision owner and CELL_SIZE 3.0.
- **Automated tests:** stamina depletion/delay/regen/exhaustion hysteresis/unlimited mode; collision bounds/tunneling/corner tests.
- **Manual tests:** sprint, jump, diagonal wall pressure, corner sliding, grounding, camera look.
- **Completion:** Python constants and timing reproduced without a second collision pass.

### Milestone 4 — MISSTEP decisions and confirmation

- **Python source:** `maze/decision_points.py`; `systems/decision_system.py`; coordinator methods in `game.py`; MISSTEP/dead-end settings in `config.py`.
- **C++ files:** focused decision module and integration/tests.
- **Observable behavior:** arrival-specific registered choices, shortest-route answer, branch-entry commitment, one-shot wrong choice, configured distance/time/grace and dead-end escalation; recovery resets transient state.
- **Automated tests:** registry arrival cases, correct/wrong branch, no trigger inside junction, one-shot entry, timer boundaries, dead-end/chase grace, recovery and route updates.
- **Manual tests:** correct choice, wrong choice and retreat within grace, continued wrong route, dead-end linger, recover and cross a junction.
- **Completion:** event ordering and trigger rules match Python; no topology mutation in this milestone.

### Milestone 5 — SHIFT and world rebuilding

- **Python source:** `systems/shift_system.py` candidate/clearance/transaction/rollback/temporary passage methods; maze transaction helpers; `maze/renderer.py:refresh_cells` and validators.
- **C++ files:** scoped SHIFT and renderer-refresh modules; `src/maze.*` only for transaction support, never generation; focused tests.
- **Observable behavior:** preserve delay/cooldown, close/open candidate restrictions, physical clearance, atomic commit, changed-cell/neighbor refresh and rollback. Never substitute random wall toggles.
- **Automated tests:** rejections, protected cells, reachability, rollback, cooldown edges, temporary passage crossing/closure and render/collider ownership.
- **Manual tests:** closure visible behind player, opened route passable, safe closure timing, enemy overlap, cooldown and failure feedback.
- **Completion:** grid, rendered wall and collider agree on success and failure.

### Milestone 6 — Enemy AI/navigation

- **Python source:** `enemy/controller.py`, `enemy/decision_provider.py`, enemy config, coordinator SHIFT integration.
- **C++ files:** focused enemy state/navigation module and tests.
- **Observable behavior:** ROAM without player target; LOS spotting delay; CHASE; lost-sight grace; investigate last seen cell; local timed search; return to roam; catch range; after SHIFT replan only to existing AI target.
- **Automated tests:** seeded target selection, connected paths, transition timer boundaries, LOS/range, no hidden player knowledge, SHIFT invalidation and catch threshold.
- **Manual tests:** break/reacquire LOS, observe investigation/search, SHIFT in states, verify catch and gameplay stop.
- **Completion:** deterministic fallback matches Python; LLM remains deferred and cannot block it.

### Milestone 7 — Difficulty profiles

- **Python source:** `config.py`, constructor wiring in `game.py`.
- **C++ files:** one scoped settings module and app construction.
- **Observable behavior:** reproduce actual Python settings only; keep C++ gameplay CELL_SIZE 3.0; do not infer multiple modes from the label.
- **Automated tests:** mapping and value bounds; verify generator parameters unchanged.
- **Manual tests:** run each established setting and compare its expected timing.
- **Completion:** every supported setting has a source mapping and no silent divergence.

### Milestone 8 — Win/lose UI, debug and logs

- **Python source:** `systems/game_manager.py`, `systems/debug_overlay.py`, `app_logging.py`, `debug_output.py`.
- **C++ files:** minimal terminal/debug/logging components and deterministic tests.
- **Observable behavior:** terminal messages/restart affordance, existing debug state, event logging and matrix export. Do not add absent menu/settings/save systems.
- **Automated tests:** state/display mapping, exactly-once finish callback, reset, matrix serialization and log/session structure.
- **Manual tests:** escaped/caught display, restart without resource duplication, debug toggle and session logs.
- **Completion:** UI reflects authoritative state and terminal runs do not continue gameplay.

### Milestone 9 — Asset integration and audio

- **Python source:** `maze/renderer.py` assignments/paths and `enemy/controller.py` placeholder actor; asset inventory above.
- **C++ files:** renderer/material loading and audio only after format/license approval.
- **Observable behavior:** concrete wall/floor, dark SHIFT wall, brick decision surface; import enemy model only after scale/origin/material checks. No active audio assets found, so audio source/rights must be resolved first.
- **Automated tests:** root-relative load paths, missing-file reporting, supported load/unload, refresh retaining material assignments.
- **Manual tests:** texture tiling/seams, visibility, silhouette, load and audio levels.
- **Completion:** clean project launch loads packaged approved assets; rights and packaging recorded.

### Milestone 10 — Full behavior parity

- **Python source:** subsystem sources in this inventory and existing regression suite.
- **C++ files:** focused fixes in completed modules and scenario fixtures.
- **Observable behavior:** deterministic event/state traces match, allowing only documented RNG and world-scale differences.
- **Automated tests:** equivalent fixed-seed route/MISSTEP/SHIFT/enemy scenarios, restart cycles and dimensions.
- **Manual tests:** full runs at representative sizes/settings; collision, atmosphere, SHIFT, enemy, terminal state and restart.
- **Completion:** each checklist item is verified or its difference explicitly accepted.

## 5. Feature parity checklist

- [x] Binary grid, deterministic generator, fixed start, preferred-zone reachable exit, BFS and generator validation in C++.
- [x] C++ default CELL_SIZE 3.0; F2/F4 retained as development scale tests.
- [x] Run lifecycle transition model and R/T restart routing (terminal escape/caught transitions remain pending their owning systems).
- [ ] Player cell mapping/safety recovery parity.
- [x] Exit proximity, terminal escape, shortest-route tracking and optional debug guide (interactive verification pending).
- [x] Sprint and stamina (finite mode enabled in C++ for visible testing; Python config currently enables unlimited stamina).
- [ ] Jump and gravity.
- [x] Arrival-specific junction choice and branch commitment for detection (registry certification and SHIFT planning remain pending).
- [x] MISSTEP confirmation/grace, retreat re-arming, cooldown and dead-end latch; chase escalation remains inactive (interactive verification pending).
- [x] Atomic persistent SHIFT pair, local safety validation, 15-second MISSTEP cooldown, route refresh and binary end snapshot (interactive verification pending).
- [x] Enemy ROAM spawn/navigation and SHIFT occupancy/footprint protection (interactive verification pending).
- [x] Enemy wall visibility, spotting, observed-cell CHASE and lost-sight grace (interactive verification pending).
- [x] Run-start route patrol, one-time committed SHIFT alert, bounded snapshot investigation and physical CAUGHT state (interactive verification pending).
- [ ] Full enemy INVESTIGATE/SEARCH and difficulty behavior; temporary-passage helpers remain inactive in Python's persistent pair path.
- [ ] Difficulty wiring and debug/log parity.
- [ ] Complete win/lose UI and cleanup, persistent logging and remaining debug parity; current escape message and matrix snapshots are implemented.
- [ ] Approved model/texture/audio integration.
- [ ] Full seeded behavior and live gameplay parity.
- [ ] LLM (deferred), multiplayer (deferred), Story Mode (deferred).

## 6. Current milestone result

Milestone 1 added the lifecycle transition kernel. Milestone 2 now adds the
playable exit/route loop on top: the fixed exit is rendered, the current BFS
route follows cell transitions, escape freezes play and time, and R/T restart
from the completed state. No generator or topology code changed. The Debug
build, `--route-test`, and existing 500-seed `--validate` pass. Live-window
navigation, visible marker placement, victory display, and restart input remain
manual checks.

The initial stamina milestone ported the Python movement values (walk 5,
sprint 8, stamina 100, drain 25/s, regeneration 18/s after 1 second). Stamina
v2 intentionally replaces the Python exhaustion rule: NORMAL above 50%,
FATIGUED at or below 50% with 125% sprint drain, and EXHAUSTED at zero until
recovery strictly exceeds 25%. Exhausted movement is 70% of walking speed;
recovery is 5 points/s only while Shift is released. A fresh Shift press is
required after recovery. Sprint speed is walk speed plus the walk-to-sprint
speed difference times the stamina fraction clamped to 0.5–1.0, giving speed
6.5 at or below 50% with walk speed 5 and maximum sprint speed 8. C++ uses
finite stamina so the HUD and exhaustion can be tested; Python currently sets
`UNLIMITED_STAMINA=True`. The horizontal
collision routine and camera sensitivity are unchanged. The Debug build,
`--stamina-test`, `--route-test`, and 600-maze `--validate` pass.

The exit-zone and binary-logging pass changes only exit selection and debug
output. `docs/MAZE_QUALITY_REVIEW.md` preserves the two supplied seed cases.
The console prints an annotated matrix with `S`/`E`; each playable run
overwrites binary `debug/start_matrix.txt` and annotated
`debug/start_matrix_visual.txt`. The exit policy and
fallback order are documented above and in `README.md`.

The detection-only MISSTEP milestone follows `systems/decision_system.py`:
the valid route and multi-source graph distances are fixed at run start;
the current route may refresh independently. A junction choice commits only on
entering an outgoing branch cell. The pending wrong branch survives sub-threshold
depth, starts normal grace at depth four, or starts dead-end grace earlier.
Returning to the valid route cancels it. Confirmation consumes the junction
and branch pair once; the excursion latch clears on returning to the valid
route. Python tracks previous/current cells, not a full movement history.
`DecisionSystem._begin_junction` evaluates live neighbors directly; the
separate decision registry's branch-depth and SHIFT-plan filters are not used
by that runtime method. The C++ port follows the runtime method. Python's
1.5-second close-chase grace and graph-distance limit five are recorded but
inactive until enemy AI exists. No SHIFT scheduling occurs in this milestone.

The subsequent SHIFT milestone is documented in `docs/SHIFT_PORT_RULES.md`.
It retains the ordered local pair search, validates a copied matrix, checks
the player's physical footprint, and publishes both cells together. The
existing raylib renderer and collision code query the live matrix each frame.
On success the route tracker and MISSTEP valid-route reference rebuild; the
15-second detector cooldown remains active. Confirmed decision keys persist until
the topology revision changes or the run restarts; `ShiftSystem` separately
retains attempted branch keys for the run. The gameplay default is ORIGINAL.
QUALITY is an opt-in experimental strategy used by the A/B harness only.

## Known issues before Enemy AI

- An observed MISSTEP confirmed at wrong-route depth 1 after the player had
  previously reached depth 4, with `dead_end` as the reason. Dead ends may
  intentionally start grace below the normal depth-4 threshold, and existing
  tests cover that rule. The exact movement and timing trace for this report
  has not been reproduced; a carried pending/dead-end grace state remains a
  possible alternative explanation. Capture the seed, cell trace, junction,
  branch, grace transition and topology revision before changing detection.
- Automated generated-cell traces cover retreat, loops, cooldown expiry and
  repeated SHIFTs, but the current visuals and controls still need manual
  first-person gameplay verification.
