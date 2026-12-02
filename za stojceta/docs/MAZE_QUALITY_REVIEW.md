# Maze quality reference cases

Both examples use the current C++ Growing Tree generator at 31x25. They are
visual preferences supplied by the player, not pass/fail labels for the
generator. The binary grid for each seed was compared before and after the
exit-zone change and remained identical.

| Measure | Preferred seed `10839698101351714703` | Disliked seed `110524283019084735` |
|---|---:|---:|
| Walkable cells | 364 | 363 |
| Dead ends | 34 (9.34%) | 37 (10.19%) |
| Junctions (degree >= 3) | 37 | 39 |
| Independent cycles | 5 | 4 |
| Longest corridor segment | 14 | 16 |
| Loop openings / target | 5 / 6 | 4 / 6 |
| Generation attempts | 7 | 3 |
| Previous exit and BFS distance | (29,19), 82 | (27,9), 98 |
| New exit and BFS distance | (29,19), 82 | (27,19), 88 |

To inspect loop distribution, an edge was called *cycle-bearing* when removing
it would not disconnect the walkable graph. For quadrant counts, each edge was
assigned to its left or top endpoint. The split is `x < 15` versus `x >= 15`
and `y < 12` versus `y >= 12`.

| Cycle-bearing edges | NW | NE | SW | SE |
|---|---:|---:|---:|---:|
| Preferred seed | 36 | 14 | 44 | 14 |
| Disliked seed | 38 | 8 | 8 | 0 |

The preferred layout has fewer dead ends, a slightly shorter longest corridor,
and cycle-bearing passages in all four quadrants. The disliked layout has
more dead ends and no cycle-bearing edge assigned to the southeast quadrant,
so that area offers fewer alternate routes and may require more backtracking.
Its previous exit was also in row 9, outside the requested bottom quarter.
The new exit moves to row 19 without changing any wall or corridor.

These measurements do not establish overall gameplay quality. They do not
capture what a player sees at eye height, landmark visibility, or how route
choices feel while moving. The Growing Tree and loop-opening rules were not
changed in this task.
