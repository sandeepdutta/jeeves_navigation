# Footprint repair planner

A Nav2 global planner plugin that wraps another planner (SmacPlanner2D on Jeeves) and repairs its plan
where the robot's real footprint, turned along the path, would overlap lethal cells.

## Why

SmacPlanner2D plans for the robot's centre with a circular radius. To a point robot, turning early is
just a shorter path, so it often bends right at the end of a narrow passage. Jeeves' base_link sits
near the front: 0.11 m of robot ahead of it, 0.37 m behind. While the rear is still in the passage,
the planned bend swings it into the side.

MPPI does check the footprint, so it refuses to follow such a plan. On 2026-11-24, at the dog bowl
gap, it rocked in place for 15 s, turning towards the bend until the rear corner touched the oven
side, then back until the left side touched the chair. It only got out when the BT's 30 s replan
produced a plan that bent later.

Checked offline against the map at the time, the plan's footprint overlapped by up to 4 cm at the
bend. In the closed-loop sim (nav2_debug/turn_sim, S5) of that drive:

| Plan | Reached the goal on the first plan | Time through the gap (median) |
|---|---|---|
| Planned | 0 of 4 runs | 20 s |
| Repaired | 4 of 4 runs | 7.4 s |

## What it does

1. **Run the inner planner.** Its result is unchanged unless a repair is needed.
2. **Check the footprint along the plan.** At every pose, the footprint polygon is turned to the path
   tangent. When the robot reverses (start heading more than 90° off the path), it is turned by a
   further π. Its clearance to the nearest lethal cell is measured with an exact distance field.
   Poses within `skip_start` of the start and `skip_goal` of the goal are not judged: the robot turns
   in place there.
3. **Find bad stretches.** These are runs of poses below `min_clearance`.
4. **Search for a replacement.** For each stretch, try cubic Hermite curves between two plan points
   around it, using the plan's tangents there. The search covers:
   - starting up to 0.6 m before the stretch;
   - ending up to 1.3 m after it;
   - tangent lengths 0.5–2.5× the chord. A long start tangent keeps the path straight for longer,
     which delays the bend.

   It takes the smallest span whose curve keeps the footprint at or above `target_clearance`.
   Otherwise it takes the curve with the best clearance, if that is at least `min_clearance`.
   Curves with loops or kinks are rejected.
5. **Respect obstacles.** A bend an obstacle requires is kept: a curve that would hit something fails
   its own check.
6. **Fall back to the planned path.** If no curve clears, the stretch is left as planned. This happens
   when the passage itself is narrower than the footprint, or the plan runs through an obstacle. The
   result is never worse than the inner planner's.
7. **Respect the time budget.** If `max_time_ms` runs out, the remaining stretches are left as planned.

The repaired plan is what planner_server returns and publishes on `/plan`, so MPPI, the NarrowPassage
critic (which reads `/plan`) and the BT all see the same path.

## Parameters

All parameters are under `<planner name>.repair.`. The inner planner keeps its own parameters under
`<planner name>.`.

| Parameter | Default | Meaning |
|---|---|---|
| `inner_plugin` | `nav2_smac_planner::SmacPlanner2D` | The planner that makes the plan. |
| `enabled` | true | Off: the inner planner's plan unchanged. |
| `footprint` | "" | The polygon the controller checks, e.g. the local costmap's footprint. Empty means the planning costmap's footprint, which is a circle on Jeeves and useless here. |
| `footprint_padding` | 0.01 | As the costmap's `footprint_padding`. |
| `min_clearance` | 0.0 | Below this a pose is bad (m). 0 means overlaps only. |
| `target_clearance` | 0.03 | A curve reaching this everywhere is taken at once (smallest first). |
| `skip_start`, `skip_goal` | 0.15 | Not judged this close to the start / goal (m). |
| `heading_window` | 0.05 | Path tangent from points this far either side (m). |
| `direction` | auto | `auto`, `forward` or `reverse`. |
| `accept_partial` | false | Also take a curve that only reduces an overlap. |
| `max_time_ms` | 150 | Search budget per plan. |
| `window_margin` | 2.0 | Map window around the plan copied for the check (m). |

## Tools and tests

- `footprint_repair_tool MAP.txt PATH.txt [key=value ...]` (installed in `lib/jeeves_navigation`)
  repairs one plan offline. `nav2_debug/turn_sim/repair_route.py` uses it to repair a sim route's
  recorded plans.
- `test/test_footprint_repair.cpp` covers:
  - the distance and clearance geometry, including an obstacle inside the footprint;
  - the dog bowl gap exit;
  - a required bend left alone;
  - a blocked path left alone;
  - the time budget;
  - reverse detection.
