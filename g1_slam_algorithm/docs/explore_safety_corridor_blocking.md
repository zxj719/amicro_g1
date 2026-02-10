# Explore Safety: Narrow-Passage Blocking + Voronoi-Like Planning

This document records the engineering changes made to improve *humanoid* autonomous exploration safety in the "G1 SLAM + Nav2 + Explore Lite" pipeline.

Key goals:

- **Hard-block narrow passages** at the *global planning* level (e.g., concave "U-shape" traps with ~1m width).
- **Prefer safer centerline paths** (Voronoi-like behavior) using the global cost field.
- **When Explore Lite picks an unreasonable frontier goal**, avoid driving into it:
  - pre-check reachability via Nav2 planner (`compute_path_to_pose`)
  - if unreachable, **snap** the goal backwards (towards the robot) to a reachable safe point
  - **ban** (blacklist) the original frontier goal after the snapped goal succeeds

This is a safety-oriented strategy. It reduces risk but does **not** guarantee safety. Keep an E-stop ready and monitor the robot continuously.

---

## What Changed

### 1) Nav2 Global Costmap: Block <~1m Passages

File: `g1_nav/config/nav2_params_2d.yaml`

- `global_costmap.global_costmap.footprint_padding`:
  - `0.04` -> `0.40`
  - Effect: increases the virtual footprint used *only* by the **global costmap** and thus the **global planner**.
  - With current footprint width ~`0.30m`, padding `0.40m` makes the virtual width ~`1.10m`, which **hard-blocks** corridors/traps around `<= 1.0m`.

### 2) Nav2 Global Inflation: Voronoi-Like "Centerline Preference"

File: `g1_nav/config/nav2_params_2d.yaml`

- `global_costmap.global_costmap.inflation_layer.inflation_radius`:
  - `0.30` -> `0.60`
- `global_costmap.global_costmap.inflation_layer.cost_scaling_factor`:
  - `3.0` -> `1.5`

Effect:

- Larger inflation radius + lower cost scaling spreads obstacle costs further.
- The global planner tends to prefer paths **farther from obstacles** (similar to following a Voronoi field "ridge").

Notes:

- This is **global** behavior; local obstacle avoidance behavior is intentionally kept unchanged.
- If the global plan becomes too conservative, reduce `footprint_padding` first, then tune inflation.

### 3) Explore Lite: Goal Safety Filter (Pre-check + Snap + Ban)

Files:

- `m-explore-ros2/explore/include/explore/explore.h`
- `m-explore-ros2/explore/src/explore.cpp`

Behavior changes:

- Before sending `NavigateToPose`, Explore can:
  1. call Nav2 planner action `compute_path_to_pose` for the frontier goal
  2. if no path, generate a sequence of "snapped" candidate goals *backwards towards the robot*
  3. project each candidate to the nearest `FREE_SPACE` cell in the `/map`-based costmap
  4. pick the first candidate that returns a valid global path
  5. if a snapped goal was used, **blacklist the original frontier goal on success**

Additional improvement:

- On `ABORTED`, Explore now **replans immediately** (instead of waiting for the low-frequency timer).

---

## Configuration

### Explore Lite Parameters

File: `g1_slam_algorithm/config/explore_lite_params.yaml`

Added parameters:

- `safety_enable` (bool)
  - Enables the safety pipeline.
- `safety_planner_action` (string)
  - Default: `compute_path_to_pose`
  - Change this if your Nav2 stack runs under a namespace.
- `safety_planner_action_fallback` (string)
  - Default: `ComputePathToPose`
  - Compatibility fallback for different Nav2 naming conventions.
- `safety_snap_enable` (bool)
  - Enables the "snap backwards" fallback search when the original goal has no path.
- `safety_snap_step_m` (double)
  - Step size for snapping backward candidates (smaller = finer but more planner calls).
- `safety_snap_max_range_m` (double)
  - Maximum backward distance to search for a reachable alternative.
- `safety_blacklist_on_no_path` (bool)
  - If no candidate yields a path, blacklist the frontier goal and move on.

### Nav2 Global Costmap Parameters

File: `g1_nav/config/nav2_params_2d.yaml`

Key values:

- `global_costmap.global_costmap.footprint_padding: 0.40`
- `global_costmap.global_costmap.inflation_layer.inflation_radius: 0.60`
- `global_costmap.global_costmap.inflation_layer.cost_scaling_factor: 1.5`

---

## Runtime Expectations / Dependencies

For `safety_enable=true`, Nav2 must provide:

- `navigate_to_pose` action server (already required by Explore Lite)
- `compute_path_to_pose` action server (planner server)

If the planner action server is not ready, Explore will log a throttled warning and fall back to the original behavior for that cycle.

---

## How To Run

Use the runtime launch (no recording/scoring):

- `g1_slam_algorithm/launch/g1_autonomous_explore.launch.py`

Key launch args you may override:

- `nav2_params_file:=...` (to point to your tuned Nav2 yaml)
- `explore_params_file:=...` (to point to your explore_lite params)

---

## Tuning Guidance (Practical)

- If the robot still enters narrow structures:
  - Increase `global_costmap.global_costmap.footprint_padding` (global-only).
- If the global planner becomes too conservative:
  - Decrease `footprint_padding` first, then reduce `inflation_radius`.
- If Explore keeps blacklisting too aggressively:
  - Increase `safety_snap_max_range_m` so it can find an alternative goal near the trap entrance.
  - Increase `safety_snap_step_m` to reduce planner calls and reduce sensitivity.

---

## Known Limitations

- The safety filter is a **reachability + snapping heuristic**, not a full semantic "trap detector".
- Dynamic obstacles and controller-level failures can still cause aborts; keep recoveries and E-stop ready.
