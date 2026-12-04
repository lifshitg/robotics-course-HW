
By Dor Katz, Gal Sasson

Our package has one node, `Planner`, that reads the map, start and goal, builds configuration space, builds
a PRM, runs A* on it and then drives the route one waypoint at a time.

- `hw02_solution/planning.py`: the actual planning logic (inflation, sampling, edge check,
  PRM, A*).
- `hw02_solution/planner_node.py`: the ROS part (topics, statuses, parameters,
  waypoint sequencing).

# Build and run

To build our package:

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
cd assignments/hw02/my_solution
colcon build --symlink-install
cd ../../..
```

Every terminal needs sourcing first:

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
source assignments/hw02/my_solution/install/setup.bash
```

Terminal 1, the simulation:

```bash
ros2 launch hw02_sim simulation.launch.py layout:=mixed
```

Terminal 2, the checker:

```bash
ros2 run hw02_sim check_navigation --layout mixed --timeout 300
```

Terminal 3, our planner:

```bash
ros2 run hw02_solution planner --ros-args -p layout:=mixed -p seed:=0
```

Readiness results:
- `readiness_demo` passed
- `read_map.py` 320 × 240, 0.025 m, origin (0, 0) 
- `move_demo.py` passed




********* Explaination of the logic: *********

# Configuration space
The robot is a 0.25m circle and we add a 0.05m margin, so we plan for a
point robot with 0.30m radius.

- Any cell that isn't 0 counts as an obstacle.
- we inflate the map to work with the robot as a point instead of circle

# Sampling and the PRM
- `sample_free` draws uniform random x, y points over the map and keeps the
  ones in free cells. It gives up after a configurable amount of tries, so it always ends.
- `build_prm` connects each node to its k (= 15) nearest nodes.

# Edge checking
`edge_free` checks points along the whole segment, every `resolution / 4`.
If any point is outside the map or in a blocked cell, the edge is
rejected.

# A*
run A* on the roadmap graph: the cost is the Euclidean edge length, the
heuristic is the straight-line distance to the goal. A `heapq` gives us the node
with the smallest `g + h` each time. We remember each node's best `g` and its
parent, and when the goal comes out of the heap we follow the parents back to the
start. If the heap runs out, there's no route and we return None.

# Retry policy
1. Sample 500 points, build the PRM, run A*.
2. No path? Add another 500 samples (same random generator) and try again.
3. At most 3 retries, so at most 2,000 samples.

If start or goal is blocked in configuration space we don't plan at all and publish
"failed".


# Executing the route and handling failures
- The timer checks every 0.1 s. Once map, start, goal and the action server are
  there, it plans once.
- Statuses: `planning` → `path_found` → `executing` → `completed`, or
  `no_path_found` if A* found nothing, or `failed` if planning or a movement failed.
- Waypoints go out one at a time with `go_to(x, y)`. We only send the next one
  after the previous one comes back with `success`. On any failure we drop the rest
  of the route and publish `failed`.
- No blocks inside a callback: we just check `future.done()` on the timer.

We publish `/hw02/cspace`, `/hw02/roadmap`, `/hw02/planned_path` ( when there is a path) and
`/hw02/planner_status`.

# Figures
Each figure shows the physical obstacles in black, the extra area blocked by
inflation in orange, samples as blue dots, accepted edges in grey, start (green
circle), goal (pink star) and the chosen path in red.

![wide, seed 0](figures/wide_seed0.png)

![mixed, seed 0](figures/mixed_seed0.png)

![blocked, seed 0 (no path)](figures/blocked_seed0.png)

# Physical map vs configuration space
The robot's center needs 0.30 m of clearance on each side, so any gap narrower
than 0.60 m closes in configuration space.
So in wide: the gaps are 0.90m so they all stay open
in mixed: the gaps are 0.35m, 0.45m and 0.75, so the first two close and the last stays open.
in blocked: the gaps are 0.22m so they all close.

# Results

Settings for all runs: `batch_size = 500`, `k_neighbors = 15`, `max_retries = 3`.

| Layout | Seed | Retries | Planning time | Nodes | Edges | Path length | Outcome |
| --- | --- | --- | --- | --- | --- | --- | --- |
| wide | 0 | 0 | 0.98 s | 502 | 4331 | 6.12 m | PASS |
| wide | 1 | 0 | 0.83 s | 502 | 4264 | 6.09 m | PASS |
| wide | 2 | 0 | 0.88 s | 502 | 4293 | 6.08 m | PASS |
| mixed | 0 | 1 | 2.77 s | 1002 | 8610 | 6.73 m | PASS |
| mixed | 1 | 0 | 1.09 s | 502 | 4329 | 6.79 m | PASS |
| mixed | 2 | 2 | 4.89 s | 1502 | 12781 | 6.76 m | PASS |
| blocked | 0 | 3 | 7.58 s | 2002 | 17039 | none | `no_path_found`, robot didn't move |

Sampling limitations:
For `blocked`, our planner stops after 3 retries (2,000+2 nodes), publishes
`no_path_found` and doesn't move. The PRM
that found no path only tells you the samples it tried didn't connect, not that there isn't any valid path.
