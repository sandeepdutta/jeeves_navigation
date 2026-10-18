# Modified Navfn Planner

The NavfnPlanner is a global planner plugin for the Nav2 Planner server. It implements the Navigation Function planner with either A\* or Dij. expansions. It is largely equivalent to its counterpart in ROS 1 Navigation. The Navfn planner assumes a circular robot (or a robot that can be approximated as circular for the purposes of global path planning) and operates on a weighted costmap.

The `global_planner` package from ROS (1) is a refactor on NavFn to make it more easily understandable, but it lacks in run-time performance and introduces suboptimal behaviors. As NavFn has been extremely stable for about 10 years at the time of porting, the maintainers felt no compelling reason to port over another, largely equivalent (but poorer functioning) planner. 

See its [Configuration Guide Page](https://navigation.ros.org/configuration/packages/configuring-navfn.html) for additional parameter descriptions.

## Path Caching with Hybrid Recomputation

This implementation extends NavfnPlanner with an intelligent path caching mechanism that balances efficiency with safety:

### How It Works

**Path Cache Reuse**: When replanning to the same goal, the planner checks if the previously computed path is still collision-free. If valid, it reuses it instead of recomputing from scratch.

**Hybrid Two-Layer Approach**:
- **Near robot (≤ `recompute_radius`)**: Always freshly computed to ensure safety and responsiveness
- **Far from robot (> `recompute_radius`)**: Reused from cache for computational efficiency

### Algorithm

When a cached path is valid:
1. **Truncate**: Search backwards from goal to find the first waypoint beyond `recompute_radius`
2. **Recompute**: If found, compute a fresh plan from robot position to that waypoint
3. **Join**: Combine the fresh local plan with the remaining cached path
4. **Return**: The combined path (fresh near-field + cached far-field)

### Configuration

Enable path caching in your nav2 config:

```yaml
controller_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "jeeves_navfn_planner::NavfnPlanner"
      tolerance: 0.5
      use_astar: false
      allow_unknown: true
      use_final_approach_orientation: false
      robot_radius: 0.25
      robot_radius_factor: 1.25

      # Path caching parameters
      use_path_cache: true              # Enable/disable path caching (default: true)
      recompute_radius: 0.5             # Distance from robot where path is recomputed (meters, default: 0.5)
```

### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `use_path_cache` | bool | true | Enable path caching for repeated goals |
| `recompute_radius` | double | 0.5 | Distance from robot (meters) within which the path is freshly recomputed. Beyond this radius, the cached path is reused if valid |

### Benefits

- **Efficiency**: Avoids expensive full path recomputation when robot moves along a cached path
- **Safety**: Always computes fresh paths in near-field (recompute_radius) to ensure collision avoidance
- **Responsiveness**: Fresh near-field computation handles dynamic obstacles and robot progress
- **Robustness**: Validates entire cached path before reuse; reverts to full recomputation if path is blocked

### Example

Given:
- Robot at (0, 0), Goal at (10, 10)
- Cached path with 50 waypoints from previous planning
- `recompute_radius = 0.5m`

Execution:
1. Validate cached path → Valid
2. Find waypoint at (9.8, 9.8) beyond 0.5m from robot
3. Compute fresh plan: (0,0) → (9.8, 9.8) → 8 waypoints
4. Return: 8 fresh waypoints + 42 cached waypoints = 50 total

### Dynamic Parameter Updates

Both `use_path_cache` and `recompute_radius` can be updated at runtime via ROS 2 parameter services:

```bash
ros2 param set /controller_server GridBased.recompute_radius 1.0
ros2 param set /controller_server GridBased.use_path_cache false
```
