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
   Otherwise it takes the curve with the best clearance if that is at least `min_clearance`, or if it
   removes every overlap (clearance >= 0) and is better than the plan. A passage too narrow for
   `min_clearance` still gets its best overlap-free curve; the log marks it "still below
   min_clearance". Curves with loops or kinks are rejected.
5. **Respect obstacles.** A bend an obstacle requires is kept: a curve that would hit something fails
   its own check.
6. **Fall back to the planned path.** If no curve clears, the stretch is left as planned. This happens
   when the passage itself is narrower than the footprint, or the plan runs through an obstacle. The
   result is never worse than the inner planner's.
7. **Respect the time budget.** If `max_time_ms` runs out, the remaining stretches are left as planned.
8. **Stop short of a blocked goal** (`stop_before_overlap`). The goal end is not judged by the repair
   (`skip_goal`), and an obstacle standing on the goal cannot be repaired around. So, in the last
   `stop_window` of the plan, the footprint is checked along the direction of travel. If it reaches
   `stop_overlap` or more into a lethal cell, the plan ends at the last pose before that with at least
   `stop_clearance`, its yaw along the path. The controller judges arrival against the end of the plan,
   so the robot stops there and the goal counts as reached.
   - On a plan longer than `stop_direction_length` the robot may turn round on the way, so the
     direction guessed from its start heading is not trusted there: the overlap has to be there with
     the footprint either way round.
   - The start area counts as clear, so a plan can shrink to almost nothing but never past the start.

The repair log (planner_server, INFO) has one line per plan that needed anything, then one line per
stretch:

```
GridBased: footprint repair (reversing): 1 stretch(es) below 0.060 m, 1 repaired, 0 kept as planned,
  stopped short of a blocked goal; worst clearance -0.054 m -> none judged; 5.9 ms
stretch (6.96,-8.27)-(6.81,-8.29) clearance -0.054 -> 0.013 m, replaced (6.96,-8.27)-(6.66,-8.30) 0.30 m (still below min_clearance)
goal approach blocked at (6.75,-8.32) (overlap 0.065 m), 0.10 m before the end: plan ends at (6.82,-8.32), 0.17 m short
```

"Worst clearance" is over the judged poses only (without `skip_start` / `skip_goal`). "none judged"
means the plan was too short to have any, which is usual after a stop. "(out of time)" means
`max_time_ms` ran out.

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
| `stop_before_overlap` | true | Stop short of a blocked goal (step 8). |
| `stop_window` | 0.6 | Length at the end of the plan that is checked (m). |
| `stop_overlap` | 0.05 | Depth into a lethal cell that counts as blocked (m). Shallower overlaps are left to the controller. |
| `stop_direction_length` | 1.5 | Plans longer than this need the overlap with the footprint either way round (m). |
| `stop_clearance` | 0.0 | Clearance the new end pose must have (m). |

### Jeeves values (jeeves_bringup/config/nav2.yaml)

| Parameter | Value | Why |
|---|---|---|
| `footprint`, `footprint_padding` | the local costmap's, 0.01 | What MPPI checks. |
| `min_clearance` / `target_clearance` | 0.06 / 0.08 | The local costmap's STVL layer (5 cm voxels) puts walls about 6 cm closer than nimblox's map, which the plan is checked against. At 0.0 / 0.03 a repaired plan ran 1–2 cm from a wall east of the chair gap and MPPI failed 4 times there; sim of that drive 2/4 → 4/4 reached, optimizer fails 7 → 0. |
| `accept_partial` | false | Partial repairs changed the path a lot for little gain (sim V1/W2). |
| stop parameters | defaults | Desk-left rebuild: 5–8 cm into the object → stops 11.5 cm clear. 40 full plans to the named goals unchanged; 2 of 80 late replans shortened, both reversing into the dog bowl. |

## Results on the robot

- **2026-11-30 09:27–10:07, first drives** (home → dog bowl): the dog bowl gap took 11.6 s with 2
  yaw reversals. Before the planner it rocked for 15 s and needed the 30 s replan. With 0.06 / 0.08
  there were no optimizer fails in the whole run, against 4 east of the gap at 0.0 / 0.03.
- **2026-11-30 10:08, desk left:** something stood at the goal. The last replan, reversing in,
  overlapped it by 9.9 cm, and the rear touched it. This led to the stop (step 8).
- **2026-11-30 12:46–12:53, seven goals, all reached:**
  - **Stop at the dog bowl.** Reversing in, the footprint would have gone 6.5 cm into an obstacle in
    the map, so the stop triggered and the robot stopped 0.20 m short. Driving in forwards it parked
    0.06 m from the goal. Reversing, base_link (near the front) cannot reach that point without the
    rear overlapping, so the stop is right there.
  - **Chair gap:** 10.7 s / 4 yaw reversals going out, 9.6 s / 0 coming back.
  - **Hallway passage at (1.6–2.4, −0.37):** repaired on every plan but only to 1–4 cm ("still below
    min_clearance"); 8–12 s and 4–10 reversals per pass.
  - **Desk left (11.35, −5.34):** the robot ended 0.36 m short. Smac itself cannot reach that goal
    point and plans to the nearest point it can (`tolerance` 0.5); no repair line. The goal is
    probably too close to the desk for the planner's 0.17 m radius.

Not covered: a long plan driven in reverse up to a goal that becomes blocked, with no replan near the
goal. The stop then sees the plan only when it is made, far from the goal, where the blocked approach
needs the overlap both ways round. A BT replan near the goal would cover it.

## Tools and tests

- `footprint_repair_tool MAP.txt PATH.txt [key=value ...]` (installed in `lib/jeeves_navigation`)
  repairs one plan offline. `nav2_debug/turn_sim/repair_route.py` uses it to repair a sim route's
  recorded plans.
- `test/test_footprint_repair.cpp` (15 tests) covers:
  - the distance and clearance geometry, including an obstacle inside the footprint;
  - the dog bowl gap exit;
  - an overlap removed even where `min_clearance` cannot be reached;
  - a required bend left alone;
  - a blocked path left alone;
  - a clear plan left untouched;
  - the time budget;
  - reverse detection;
  - the stop: a blocked approach, an obstacle on the goal itself, a clear goal not shortened, the
    switch, a shallow overlap ignored, and a long plan needing the overlap either way round.
- `nav2_debug/planner_test/` runs the real planner_server offline on a saved map (ROS domain 77,
  stack down). `run_ab.sh ROUTE TAG "B overrides" [CASES.json]` compares the installed settings (A)
  with overrides (B, for example `"min_clearance=0.02"`) on start/goal cases such as
  `cases_deskleft.json` and `cases_late.json`. `NAV=<install dir>` tests another build.
- `nav2_debug/turn_sim/run_repair_regress.sh` runs the closed-loop sim with original against
  repaired plans; `regress_metrics.py` tabulates them.
- `nav2_debug/tools_1123/repair_log.py` logs the repair lines while driving; `start_watch.sh`
  starts it.
