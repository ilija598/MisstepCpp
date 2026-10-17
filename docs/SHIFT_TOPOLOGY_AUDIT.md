# SHIFT topology quality audit

Date: 2026-10-17. Scope: the current C++ SHIFT implementation, with the Python/Ursina source inspected read only. No selection, validation, generation, or gameplay rules were changed for this audit.

## Measures and method

- Walkable cells have value `1`. Dead ends have one orthogonally adjacent walkable cell; junctions have at least three. Independent cycles are `edges - walkable vertices + 1` for a connected maze. The BFS length is from `(1,1)` to the fixed exit. An open 2x2 has four walkable cells.
- Longest corridor is the maximum number of graph edges between non-degree-two cells, including closed degree-two cycles, as calculated by `LongestCorridor` in `src/maze.cpp`. Branch accessibility here is the number of junctions reachable from the start within 20 BFS steps. All junctions remained reachable in every audited revision.
- `--shift-audit` generates the 31x25 regression maze, replays the four supplied close/open pairs in order using `Maze::shiftedCopy`, then checks `Maze::validate`. These are a **historical transaction replay**, not a claim that the present C++ candidate search would choose all four in a live run. The supplied log lacks player positions and event contexts for that claim.
- A separate, temporary Python script read the C++ `--inspect-seed` binary matrix, applied the four pairs to its own grid, and independently counted vertices, edges, components, degree-one/degree-three cells, BFS distance, and open 2x2 blocks. It did not import or edit the Python/Ursina project. The independent results matched every row below.

## Logged regression seed: 12840075339830510552

The generated maze starts at `(1,1)` and exits at `(29,18)`. Every revision has 364 connected walkable cells and zero open 2x2 blocks.

| Revision | Closed / opened | Dead ends | Junctions | Cycles | Start–exit BFS | Longest corridor | Junctions within 20 steps |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | — | 37 | 45 | 5 | 63 | 16 | 13 |
| 1 | `(1,3)` / `(5,2)` | 39 | 45 | 4 | 63 | 16 | 9 |
| 2 | `(13,2)` / `(14,3)` | 40 | 45 | 4 | 63 | 16 | 10 |
| 3 | `(15,13)` / `(20,13)` | 42 | 47 | 4 | 63 | 16 | 10 |
| 4 | `(11,1)` / `(7,2)` | 43 | 48 | 4 | 79 | 16 | 7 |

The supplied final figures are confirmed: 364 walkable and connected cells, 4 cycles, 43 dead ends, 48 junctions, BFS 79, and no open 2x2. Relative to the initial maze, dead ends rose by 6, one independent cycle was lost, the start–exit route grew by 16 steps, and four fewer junctions were near the start. Increased total junction count therefore does not imply better access to choices early in the run.

## Repeated candidate-driven SHIFTs

`--shift-audit` also used 12 deterministic 31x25 seeds. For each revision it constructed off-route junction/branch scenarios from actual walkable paths, required wrong-route depth at least 4, supplied a previous cell and a player position at the current cell center, and called the unchanged `ShiftSystem::attempt`. The harness selected the first successful scenario at each revision. All 12 seeds reached four valid commits: 48 successful SHIFTs from 801 attempted candidate contexts. Every audited state passed boundary, connectivity, exit-reachability, cycle-rank, and open-2x2 validation. This is a **successful-candidate stress sample**: the harness searches many contexts, does not advance a continuous player or the 15-second MISSTEP cooldown, and must not be interpreted as a real gameplay success rate or event frequency.

| Measure after four commits | Result across 12 seeds |
| --- | --- |
| Dead ends | Increased in 10, unchanged in 2, decreased in 0; aggregate change +26 (mean +2.17/maze) |
| Independent cycles | Decreased in 7, unchanged in 5, increased in 0; aggregate change −9 |
| Start–exit BFS | Increased in 5, unchanged in 7, decreased in 0; aggregate change +108 steps |
| Junctions | Increased in 9, decreased in 2, unchanged in 1; aggregate change +7 |
| Longest corridor | Increased in 2, decreased in 1, unchanged in 9; aggregate change +7 |
| Junctions within 20 BFS steps of start | Decreased in 10, increased in 2; aggregate change −54 |

Examples: seed `2024` grew from BFS 58 to 102 after the first commit. Seed `314159265` moved from 33 to 38 dead ends, 5 to 3 cycles, and BFS 65 to 89. Seed `42` reached a longest corridor of 20, above the generator's initial 16-step large-maze quality target. These are valid post-generation topologies; that generator target is not rechecked on SHIFT.

## Why cycles and dead ends change

Independent inspection of the 48 accepted pairs found 37 closures at degree-two cells, 10 at degree-three junctions, and one at a degree-one dead end. Every opening had exactly two walkable neighbors **after** closure. Closing a degree-three cell while opening a degree-two wall can reduce the connected graph's cycle rank by one; the one degree-one closure can add one. This explains the observed net cycle change of −9 (`−10 + 1`) without a reachability failure. It is more precise than saying SHIFT only closes cycle-bearing corridors: removing the closed cell alone split the walkable graph in 34 cases and left it connected in 14. Of the 14, one was a dead end and 13 were cycle-bearing by the close-only test. The final opening can reconnect components while still creating new dead ends elsewhere.

## Python comparison and limits

Python `systems/shift_system.py` `_find_shift_candidates`, `_close_candidates`, `_visible_open_candidates`, and `_pair_rejection_reason` impose local distance, occupancy, two-neighbor opening, route-change, player/exit, extreme-shortcut, and open-2x2 checks. Its `_has_continuation_after` also protects the player's immediate continuation. `maze/generator.py` checks junction count and maximum corridor during **initial generation**, but those checks are not used as persistent SHIFT quality gates. Neither the Python pair rejection nor C++ `ShiftSystem::attempt` tests cumulative dead-end count, independent-cycle floor, or post-SHIFT longest corridor. C++ `Maze::shiftedCopy` additionally requires all walkable cells to remain connected; Python's explicit pair check requires a player-to-exit route and local continuation. Therefore the two versions have similar quality omissions, but their accepted transaction sets are not identical.

The logged four-pair replay verifies topology effects and the candidate-driven sample shows the same directional risk across several seeds. It does not establish the distribution in actual play. That needs session traces with real movement, confirmed MISSTEP events, failures, cooldown, and cumulative revision histories. Navigation quality also needs human playtesting; these graph measures alone cannot certify it.

## Recommendations for later review (not implemented)

1. Keep collecting before/after metrics now printed with each successful SHIFT, including the full current matrix. Record representative live play sessions and compare them with the stress sample.
2. Review a post-SHIFT quality budget for cycle loss, dead-end growth, and corridor length only after studying those sessions. Evaluate candidate availability and failure rate before adding any rejection rule.
3. Compare branch accessibility from the player's current region as well as the start; a larger global junction count may hide more backtracking near the player.

Reproduce: build `build-vs2022-x64` in Debug, then run `build-vs2022-x64/Debug/misstep_smoke.exe --shift-audit`. The existing `--shift-test` covers transaction correctness and matrix snapshots. No commits were made.
