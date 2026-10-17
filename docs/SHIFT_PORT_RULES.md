# SHIFT port rules

Source of truth: Python `systems/shift_system.py`, `maze/generator.py:Maze`,
`systems/decision_system.py:recalculate_path`, `game.py:GameCoordinator`, and
`maze/renderer.py:refresh_cells`. The Python project is read only.

- `ShiftSystem.schedule` records a confirmed wrong junction/branch. At update,
  candidate search uses the current player cell and the previous cell's move
  direction. The configured opening and closing Manhattan limits are 3 and 4.
- Closing options first follow the shortest decision-to-player route, excluding
  the player. Remaining walkable interior cells within the closing limit are
  ordered by `(distance, y, x)`. Start, exit, player and occupied enemy cells
  cannot close. Each option carries its next route cell toward the player for
  physical clearance.
- Opening options are interior walls with at least two walkable neighbors,
  excluding walls permanently closed by earlier SHIFTs. They are ordered by
  `(distance, behind_player_movement, y, x)`. The search tries openings at
  distance 1, then 2, then 3, with at most 64 close/open attempts per distance.
- A pair must leave two neighbors at the opening, avoid a fully open 2×2,
  preserve a player-to-exit path and a walkable continuation, change the
  player's shortest route, and avoid shortening that route below 70% of its
  former length. Python also protects enemy reachability when an enemy exists.
- Python checks physical clearance before commit, applies the pair, refreshes
  changed cells and neighbors, validates renderer/colliders, and rolls back on
  failure. On success it retains the closed cell as a distinct SHIFT wall and
  calls `DecisionSystem.recalculate_path`, which rebuilds the valid route and
  clears pending excursion state without clearing consumed decisions.
- Python can wait for the player to clear its selected closing cell. The C++
  milestone tries the next ordered safe pair immediately and reports failure
  if none clears the player. It does not queue a post-confirmation retry.
- Python's separate SHIFT cooldown is 30 seconds after a successful SHIFT.
  This C++ milestone intentionally retains the approved 15-second MISSTEP
  cooldown that starts on confirmation, whether SHIFT succeeds or fails.
  No second cooldown timer is introduced.
- Python contains temporary-passage helper methods, but the active persistent
  candidate path does not call them. `SHIFT_DELAY` is passed to the constructor
  but not used by its active update path. Enemy occupancy/navigation and
  temporary-passage behavior await the relevant systems.

C++ also requires every walkable cell to remain connected. This is stronger
than Python's explicit player-to-exit pair test and is required by this
milestone. Raylib draws directly from the binary grid each frame and collision
queries that same grid, so there is no cached geometry to refresh.
