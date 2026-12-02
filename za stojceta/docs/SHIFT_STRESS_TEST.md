# SHIFT stress test and topology degradation analysis

**Historical results below:** The 2026-12-02 MSVC Debug rerun passed all topology invariants and reported 2,922 successful SHIFTs and 78 failures across the same 3,000 confirmations. The table below records the earlier 2026-10-17 run. Subsequent MISSTEP detector fixes changed the deterministic event sequence, so the earlier aggregate values should not be presented as current results.

Date: 2026-10-17. The Python/Ursina project was read only. This test did not change maze generation, SHIFT candidate ordering or acceptance, MISSTEP thresholds, cooldown, movement, stamina, or collision rules.

## Reproduce and data

Build the MSVC x64 Debug target in `build-vs2022-x64`, then run `build-vs2022-x64/Debug/misstep_smoke.exe --shift-stress-test` from the C++ project root. The command overwrites only `debug/shift_stress_test.csv`; it does not call the gameplay matrix writers. The CSV has one baseline row per run and one row per confirmed MISSTEP, labeled `success` or `failure`. Successful rows contain the committed pair; failure rows contain the reason and unchanged topology. Every row records the requested maze metrics, player-to-exit BFS, component count, candidate-pair rejection counts, and validation status. `player_exit_bfs_before` enables a same-cell before/after comparison.

The 200 fixed seeds are `12840075339830510552`, `5129419251716789091`, and integers `100000` through `100197`. Every run generated a 31x25 maze and attempted up to 15 confirmed events. The harness walked reachable, orthogonally adjacent grid-cell paths to a junction, entered a wrong branch at depth at least four, and used the real `MisstepDetector` to confirm after five virtual seconds. It advanced the real 15-second detector cooldown before the next event. After each successful transaction it called `MisstepDetector::recalculatePath` and rebuilt `RouteTracker`. It called the unchanged `ShiftSystem::attempt` with the detector's event/current and previous cells, player centered in the 3.0-unit cell, radius 0.64, and no enemy. SHIFT itself enforced local open/close limits, footprint clearance, and all current topology checks. The harness never wrote maze cells directly.

**Simulation limits:** movement crosses one valid grid edge at a time with zero virtual movement duration; grace and cooldown time are advanced explicitly. It does not simulate mouse control, speed, continuous collision, enemy occupancy, or player choice probability. At each stage it searches deterministic, reachable, confirmable wrong branches, so the observed success rate is conditional on this scenario-selection policy and is not an estimate of live-play SHIFT frequency. A failed SHIFT still consumes a MISSTEP event and its cooldown. Candidate-pair counters were added as diagnostics only; they do not affect selection or validation.

## Aggregate results

| Measure | Result |
| --- | ---: |
| Generated runs / confirmed MISSTEPs | 200 / 3,000 (15 per run) |
| Committed / failed SHIFT attempts | 2,924 / 76 |
| Success rate per confirmed event | 97.47% |
| Mean committed SHIFTs per run | 14.62 |
| Final dead-end change per run, mean / median | +5.97 / +6 |
| Runs with more dead ends | 191/200 (95.5%) |
| Final independent-cycle change, mean / median | −1.51 / −2 |
| Runs with fewer cycles | 162/200 (81%) |
| Final start-to-exit BFS change, mean / median | +9.17 / +4 cells |
| Runs with longer / shorter / unchanged start-to-exit BFS | 123 / 32 / 45 |
| Mean player-to-exit BFS change per committed SHIFT, same player cell | +1.71 cells (median 0) |
| Disconnected or unsolvable committed mazes / open 2x2 blocks | 0 / 0 |

Mean start-to-exit distance rose from 69.20 to 78.37 cells (about 13.3%). No final maze lost all cycles. The player-to-exit comparison is paired immediately before and after each SHIFT at the same player cell; comparing the start of a run with the player's final location would confound topology with movement.

### Trend across all 200 runs

Each row is the mean cumulative change from that run's baseline **after the numbered confirmed event**, including failed SHIFTs as unchanged topology. All rows therefore use the same 200-run denominator.

| Confirmed event | Mean successful SHIFTs so far | Mean dead-end change | Mean cycle change | Mean start–exit BFS change |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 1.00 | +0.74 | −0.25 | +1.94 |
| 3 | 2.98 | +1.84 | −0.63 | +4.52 |
| 5 | 4.94 | +2.66 | −0.83 | +5.38 |
| 8 | 7.87 | +3.97 | −1.14 | +7.34 |
| 10 | 9.82 | +4.58 | −1.27 | +8.39 |
| 12 | 11.74 | +5.15 | −1.35 | +8.71 |
| 15 | 14.62 | +5.97 | −1.51 | +9.17 |

Grouping only committed SHIFTs, the mean **per-commit** changes were: first five, dead ends +0.541 / cycles −0.168 / start–exit BFS +1.124; commits 6–10, +0.386 / −0.089 / +0.546; commits 11–15, +0.289 / −0.049 / +0.177. The later group contains 924 rather than 1,000 commits because of prior failures. These results show cumulative degradation but no observed acceleration per accepted SHIFT under this scenario policy. Individual runs can still have sharp jumps: the earlier audit's seed `2024` grew from BFS 58 to 102 after one accepted SHIFT.

## Rejections, validity, and close/open contributions

The 76 failures comprised 71 `no safe visible local pair` and 5 `player footprint blocks local closure`. The instrumented SHIFT search rejected 43,098 candidate pairs before acceptance or failure. Of these, 35,077 were rejected by `Maze::shiftedCopy` (which includes its preconditions and temporary-grid topology validation); this is a candidate rejection count, **not** 35,077 invalid committed mazes. All 3,200 CSV rows passed connectivity, start/exit reachability, player reachability, boundaries, and open-2x2 validation. There were zero failed validations of a committed topology.

An independent read-only Python calculation reconstructed every successful grid from each seed's exported initial matrix and the CSV's ordered pairs. It found zero dead-end-count mismatches. Counting degree-one cells between the two substeps of each pair, closing contributed **+2,961** dead ends and opening contributed **−1,767**, net **+1,194** across the 2,924 commits. These are sequential contributions, so they describe the actual close-then-open pair, not a claim that an opening has the same effect in isolation.

Closed cells had degree 1/2/3/4 in 11/2,593/302/18 commits; opened walls had two/three walkable neighbors after closure in 2,899/25. For a connected final graph with one cell closed and one opened, the cycle change equals opening degree after closure minus closing degree before closure. These degree counts reproduce the aggregate cycle change of **−302** (−1.51 per run). Closing junction cells while opening mostly two-neighbor walls is the immediate cause of cycle loss. Pair selection determines how much the opening offsets closure; the opening also removes many, but not all, new dead ends.

## Regression seeds

- `12840075339830510552` reproduces its baseline (37 dead ends, 5 cycles, 45 junctions, BFS 63). `--shift-audit` independently replays its previously supplied four logged cell pairs and verifies every intermediate stage and its final 43/4/48/79 metrics. The stress simulation's first accepted pair is also `(1,3)` closed and `(5,2)` opened, but later event choices differ. Seed equality does not imply SHIFT-event equality.
- `5129419251716789091` reproduces its supplied baseline (37 dead ends, 6 cycles, 41 junctions, BFS 62). Its supplied post-SHIFT stages **cannot be independently verified as that recorded play sequence** from the seed and metrics alone: no logged player positions or close/open pairs were present in the request or project audit inputs. The stress simulation generates different events (its first pair closes `(3,4)` and opens `(2,7)`) and therefore must not be used to validate the supplied 39/39/41/42 dead-end sequence. The exact four logged player positions and pairs are needed for that replay.

## Conclusions and recommendations for review

1. **Dead ends increase systematically in this simulation:** 95.5% of runs ended with more, mean +5.97. Closures added more dead ends than openings removed.
2. **Alternative routes decline:** 81% of runs lost independent cycles, mean −1.51. All mazes stayed connected, so reachability checks alone do not preserve route choice.
3. **No acceleration was measured:** average per-commit changes were larger in the first five than the last five accepted SHIFTs. The CSV permits further analysis by event or success index.
4. **Escape routes often lengthen:** start-to-exit BFS increased in 123 runs, with a mean +9.17; same-cell player-to-exit BFS increased by +1.71 per commit on average. These graph distances suggest additional travel, but do not establish perceived difficulty without playtesting.
5. **Current quality acceptance is permissive for these metrics:** `src/shift_system.cpp` and `src/maze.cpp` protect local safety, reachability, and open-2x2 but impose no persistent cycle floor or dead-end budget. Python `systems/shift_system.py` similarly lacks these aggregate quality gates; initial generator quality thresholds do not run after SHIFT.
6. **Potential guards need feasibility testing before implementation:** 1,614 of 2,924 accepted first-choice outcomes already caused neither dead-end growth nor cycle loss. That does not show whether the other 1,310 events had acceptable alternative pairs. A later, audit-only candidate-availability comparison should measure failure-rate changes before any rule is adopted. No new guard is proposed as proven safe from this dataset.

Relevant code: `src/shift_system.cpp:ShiftSystem::attempt`, `src/maze.cpp:Maze::shiftedCopy` and `Maze::validate`, `src/misstep_detector.cpp:MisstepDetector::update`, `src/shift_system_tests.cpp:RunShiftStressTest`; Python `systems/shift_system.py:_pair_rejection_reason` and `maze/generator.py:MazeGenerator._topology_quality`. See `docs/SHIFT_TOPOLOGY_AUDIT.md` for the four-transaction regression analysis. No gameplay change or commit was made.
