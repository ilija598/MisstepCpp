# SHIFT QUALITY v2: A/B experiment

**Historical results below:** The 2026-12-02 MSVC Debug rerun passed the strategy comparison and topology invariants. Its paired check found 83 differing selected pairs across 200 contexts. The detailed tables below describe the dated 2026-10-17 experiment; rerun the command for current measurements after later detector changes.

Date: 2026-10-17. Build: MSVC x64 Debug, raylib 5.5. Data: `debug/shift_quality_ab.csv` (7,200 rows: 3,200 independent rows per strategy and 800 paired-context rows). Reproduce with `build-vs2022-x64/Debug/misstep_smoke.exe --shift-quality-ab` from the C++ project root. Gameplay still constructs `ShiftSystem(maze)` and therefore uses **ORIGINAL**.

## Strategies and shared safety

`src/shift_system.cpp:ShiftSystem::attempt` retains one local candidate generator, all existing logical/physical checks, and one atomic commit path. ORIGINAL commits the first safe pair in its former ordered search. QUALITY evaluates the safe pairs at the **nearest opening distance that has any safe pair**; it never widens that distance to chase a better score. Both keep opening distance <=3, closing distance <=4, the 64-pair-per-distance search limit, start/exit/player protection, physical footprint clearance, route-change and extreme-shortcut rules, full connectivity, and no open 2x2. Failed events leave the grid unchanged. The existing MISSTEP detector still starts its 15-second cooldown on confirmation.

QUALITY compares candidates lexicographically, lowest first:

1. Closure outside the shortest confirmed-decision-to-player path (0 on path, 1 off path). This preserves the wrong-turn relationship before topology preferences.
2. Positive dead-end change `max(0, after - before)`.
3. Cycle loss `max(0, before - after)`.
4. Signed dead-end change, then negative signed cycle change (prefer reductions/gains when the first two tie).
5. Junction loss `max(0, before - after)`.
6. Absolute start-to-exit BFS change.
7. Closing-cell distance to the confirmed wrong branch.
8. Existing opening-behind flag, opening Manhattan distance, then closing Manhattan distance.

Exact ties retain the first candidate in the existing deterministic enumeration order. The current C++ SHIFT search has no seed-dependent random tie-breaker. These are ranking preferences, **not new rejection rules**.

## Experimental design and limits

- **Paired first event:** 200 identical seeded initial 31x25 mazes. The real `MisstepDetector` confirms the same reachable wrong-route walk at depth >=4; its event, player/previous cell, physical center, and radius are passed unchanged to both strategies on separate maze copies. This isolates first-candidate selection. A changed topology is never forced to process an obsolete event.
- **Independent evolving runs:** each strategy starts from the same 200 seeds (`12840075339830510552`, `5129419251716789091`, and `100000`–`100197`), then independently walks reachable cell paths and confirms up to 15 wrong-route events using the existing detector and virtual 5-second grace/15-second cooldown. Routes rebuild after each successful SHIFT. Later events diverge when the mazes diverge.
- This is a deterministic **synthetic movement** test: grid edges are traversed with zero virtual travel time, while grace and cooldown time advance explicitly. It does not simulate frame-by-frame controls, movement speed, enemy occupancy, or human route choice. Its success percentages describe this event policy, not live-play probability.
- `selection_ms` measures `ShiftSystem::attempt` on this Windows Debug build, including search, temporary-grid validation and ranking. It is wall-clock diagnostic timing, not a Release-build performance guarantee.

## Results across 200 independent runs per strategy

| Metric | ORIGINAL | QUALITY |
| --- | ---: | ---: |
| Confirmed events | 3,000 | 3,000 |
| Successful / failed SHIFTs | 2,924 / 76 | 2,941 / 59 |
| Success rate | 97.47% | 98.03% |
| Mean successes per run | 14.62 | 14.71 |
| Final dead-end change, mean / median / 10th–90th percentile | +5.97 / +6 / +2 to +10 | +1.77 / +2 / −2 to +5 |
| Runs with increased dead ends | 191 | 141 |
| Final cycle change, mean / median / 10th–90th percentile | −1.51 / −2 / −3 to 0 | −0.19 / 0 / −1 to 0 |
| Runs with fewer cycles | 162 | 49 |
| Final junction change, mean / median | +2.86 / +3 | +1.66 / +2 |
| Final start-to-exit BFS change, mean / median / 10th–90th percentile | +9.17 / +4 / −4 to +32 | +5.54 / +2 / −4 to +18 |
| Same-cell player-to-exit BFS change per successful SHIFT, mean / median | +1.71 / 0 | +1.58 / 0 |
| Longest-corridor change, mean / median / 10th–90th percentile | +0.44 / 0 / −2 to +2 | +1.39 / 0 / 0 to +6 |
| Invalid committed topology / unreachable player / open 2x2 | 0 / 0 / 0 | 0 / 0 / 0 |

QUALITY reduced mean dead-end growth by **70.4%** relative to ORIGINAL (+5.97 to +1.765), exceeding the 50% target. Mean cycle loss fell by **87.4%** (−1.51 to −0.19). Success frequency rose by 17/3,000 events (+0.57 percentage points). The longest-corridor measure worsened, and QUALITY gained fewer junctions. These are tradeoffs, not proof of better play feel.

### Progression

The following table uses all 200 runs at each **confirmed event index**, including failed SHIFTs as unchanged topology. Values are mean cumulative changes from each run's baseline; the success count column is the mean number committed so far.

| Events | Strategy | Mean commits | Dead ends | Cycles | Start–exit BFS |
| ---: | --- | ---: | ---: | ---: | ---: |
| 5 | ORIGINAL | 4.94 | +2.66 | −0.83 | +5.38 |
| 5 | QUALITY | 4.96 | +0.46 | −0.06 | +1.75 |
| 10 | ORIGINAL | 9.82 | +4.58 | −1.27 | +8.39 |
| 10 | QUALITY | 9.87 | +1.09 | −0.15 | +3.62 |
| 15 | ORIGINAL | 14.62 | +5.97 | −1.51 | +9.17 |
| 15 | QUALITY | 14.71 | +1.77 | −0.19 | +5.54 |

At the **15th successful SHIFT**, 134 ORIGINAL and 151 QUALITY runs had reached that point; their mean dead-end changes were +6.16 and +1.68, cycle changes −1.56 and −0.18, and BFS changes +9.00 and +5.62. That comparison has survivor selection, so the all-run event-index table above is the primary trend evidence.

## Paired first-event check

Both strategies succeeded on the same 199 of 200 fixed contexts and failed on the same one. Of the 199 successes, 83 pairs differed and 116 were identical; **all 199 selected the same opening-distance tier**. QUALITY had fewer dead ends in 64 paired cases and more cycles in 46. Mean first-event dead-end change was +0.74 for ORIGINAL versus +0.05 for QUALITY; mean cycle change was −0.25 versus 0. This isolates a selection effect without later-event divergence.

On seed `12840075339830510552`, both evaluated player `(5,3)` at the same confirmed wrong branch. ORIGINAL closed `(1,3)` and opened `(5,2)`: dead ends 37→39, cycles 5→4, start–exit BFS 63→63. QUALITY closed `(2,3)` and opened `(6,3)`: dead ends 37→36, cycles 5→5, BFS 63→63. The full row-major 31x25 matrices below use `0` wall, `1` walkable, and fixed `S`/`E` markers. They were reconstructed from the generated baseline and each recorded, validated pair.

**Before:**

```text
0000000000000000000000000000000
0S11111111110111110111111111010
0100000001010101000000010100010
0111110111010101110111010111010
0100000001010101000100010001010
0111111111011101110101111101110
0100010001010001000100000101010
0111011101011101110101111101010
0101000001010001000101000100010
0101111101010101111111110111010
0101000100010101010000010001010
0101011111011101010111011101010
0100010001010100000100010000000
0111011101010111111101110101110
0001000101010000010001000101000
0111110111011101010101111101110
0100010000010001000101000000010
0101011101110111011101011111110
01010000010001000101010100000E0
0101111111110101110101011111010
0100000000010101000100010100010
0111111111011101110111110101110
0100010100000101010000000101000
0111010111111111011111111111110
0000000000000000000000000000000
```

**After ORIGINAL:**

```text
0000000000000000000000000000000
0S11111111110111110111111111010
0100010001010101000000010100010
0011110111010101110111010111010
0100000001010101000100010001010
0111111111011101110101111101110
0100010001010001000100000101010
0111011101011101110101111101010
0101000001010001000101000100010
0101111101010101111111110111010
0101000100010101010000010001010
0101011111011101010111011101010
0100010001010100000100010000000
0111011101010111111101110101110
0001000101010000010001000101000
0111110111011101010101111101110
0100010000010001000101000000010
0101011101110111011101011111110
01010000010001000101010100000E0
0101111111110101110101011111010
0100000000010101000100010100010
0111111111011101110111110101110
0100010100000101010000000101000
0111010111111111011111111111110
0000000000000000000000000000000
```

**After QUALITY:**

```text
0000000000000000000000000000000
0S11111111110111110111111111010
0100000001010101000000010100010
0101111111010101110111010111010
0100000001010101000100010001010
0111111111011101110101111101110
0100010001010001000100000101010
0111011101011101110101111101010
0101000001010001000101000100010
0101111101010101111111110111010
0101000100010101010000010001010
0101011111011101010111011101010
0100010001010100000100010000000
0111011101010111111101110101110
0001000101010000010001000101000
0111110111011101010101111101110
0100010000010001000101000000010
0101011101110111011101011111110
01010000010001000101010100000E0
0101111111110101110101011111010
0100000000010101000100010100010
0111111111011101110111110101110
0100010100000101010000000101000
0111010111111111011111111111110
0000000000000000000000000000000
```

## Candidate cost, locality, and failures

| Diagnostic per confirmed event | ORIGINAL | QUALITY |
| --- | ---: | ---: |
| Candidate pairs tried, mean / median / 95th percentile | 15.34 / 2 / 78 | 39.92 / 38 / 100 |
| Selection time ms, mean / median / 95th percentile | 12.88 / 2.21 / 64.63 | 39.00 / 35.76 / 86.39 |
| Rejected candidate pairs | 43,098 | 116,830 |
| Temporary-grid `shiftedCopy` rejections | 35,077 | 69,011 |
| Failed searches: no safe local pair / player footprint | 71 / 5 | 58 / 1 |
| Successful openings at Manhattan distance 1 / 2 / 3 | 2,091 / 535 / 298 | 2,164 / 517 / 260 |
| Successful closures at distance 4 | 267 | 7 |
| Closures on decision-to-player path | 2,788/2,924 | 2,815/2,941 |
| Mean close-to-wrong-branch Manhattan distance | 0.65 | 0.61 |

No successful pair exceeded the original distance limits. The higher rejection counts largely reflect QUALITY evaluating more pairs at the nearest usable distance; they do **not** represent invalid committed mazes. Candidate selection latency is materially higher in this Debug test: mean about 3.0x and median about 16.2x. Thus the **no major latency increase** target failed. The p95 increase is smaller (64.63→86.39 ms), but these synchronous Debug selection times deserve profiling and gameplay observation before any default change. QUALITY did not weaken safety or local wrong-branch relationship in these tests.

## Decision after this experiment

QUALITY met the dead-end reduction target, reduced cycle loss, preserved the tested safety invariants, and kept success frequency close to ORIGINAL. It also lengthened maximum corridors more often and increased selection cost substantially. These results support further optimization and playtesting, **not enabling QUALITY by default**. No hard cycle/dead-end gate, movement change, Python edit, commit, or push was made.

Sources: `src/shift_system.cpp` candidate ranking/commit, `src/maze.cpp:Maze::shiftedCopy` and `Maze::validate`, `src/misstep_detector.cpp:MisstepDetector::update`, `src/shift_system_tests.cpp` paired and independent harnesses, `docs/SHIFT_STRESS_TEST.md`, and `docs/MIGRATION_PLAN.md`.
