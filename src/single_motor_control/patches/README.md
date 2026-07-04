# Local patches for third-party packages

`src/m-explore-ros2/` is gitignored (tracked in its own upstream repo), so the
local modifications that make autonomous exploration work live only in that
working tree. This directory keeps a tracked copy so they survive a re-clone.

## m-explore-ros2-local.patch

Six functional changes to `explore_lite` (plus log-level bumps):

1. **`explore.cpp` — blacklist radius 5 → 20 cells (1.0 m).** One failed goal
   abandons a whole unreachable frontier cluster instead of retrying
   slightly-shifted centroids every `progress_timeout`.
2. **`explore.cpp` — `min_goal_distance` param (default 0.25 m) + patience
   counter.** Frontiers inside this radius (the lidar's blind ring under the
   robot) are skipped; after 15 consecutive ticks (~45 s) with only
   close/blacklisted frontiers left, exploration is declared complete and the
   robot returns to its start pose. Keep this at ~0.25: raising it above
   Nav2's xy_goal_tolerance hides real shadows near the robot and seals the
   map prematurely (observed 2026-07-04).
3. **`explore.cpp` — near-frontier approach overshoot.** A goal closer than
   0.50 m is projected 0.50 m out along the robot→frontier ray before being
   sent. Prevents Nav2 from "reaching" a near frontier with zero displacement
   (which livelocked as a ~12 Hz resend burst) and forces the robot to
   physically sweep the area so the frontier actually clears.
4. **`explore.cpp` — `same_point` tolerance 0.01 → 0.15 m.** Frontier
   centroids jitter 1–3 cm per map update; with a 1 cm tolerance every replan
   tick looked like a "new goal", resetting `last_progress_` (so
   `progress_timeout` could never fire while hovering) and preempting Nav2
   every 3 s. 0.15 m absorbs jitter; real frontier movement still exceeds it.
5. **`explore.cpp` — reach-but-never-clears blacklist.** If goals clustered
   within 0.35 m are "reached" 3 times and the frontier still exists, its
   unknown cells are occluded from anywhere Nav2 will park — blacklist and
   move on instead of re-picking it forever as the nearest frontier.
6. **`frontier_search.cpp` — threshold traversal instead of exact
   `FREE_SPACE == 0`.** BFS seeds from the robot cell and traverses any cell
   `< INSCRIBED_INFLATED_OBSTACLE`. REQUIRED for the `slam:=carto` option:
   Cartographer publishes probabilistic occupancy values, so free cells are
   never exactly 0 and unpatched explore_lite finds zero frontiers. Harmless
   with slam_toolbox's trinary maps.

(Also swaps two `tf2_ros` includes from `.hpp` to `.h` for the installed
Humble headers.)

## Re-applying after a fresh clone of m-explore-ros2

```bash
cd ~/ros2/test2_ws/src/m-explore-ros2
git apply ../single_motor_control/patches/m-explore-ros2-local.patch
cd ~/ros2/test2_ws
colcon build --packages-select explore_lite
```

## Refreshing the patch after editing m-explore sources

```bash
git -C ~/ros2/test2_ws/src/m-explore-ros2 diff HEAD \
  > ~/ros2/test2_ws/src/single_motor_control/patches/m-explore-ros2-local.patch
```
