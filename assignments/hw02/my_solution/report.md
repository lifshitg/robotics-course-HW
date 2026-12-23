# HW02: Configuration space, PRM and A*

The solution is the ROS 2 Python package [`hw02_planner`](hw02_planner/). It
receives the map, start and goal, builds configuration space, builds a
probabilistic roadmap (PRM), searches it with A*, and drives the route one
waypoint at a time with the supplied `go_to` helper. Planning code
(`grid`, `cspace`, `prm`, `astar`, `planner`) has no ROS dependency, so it is
unit-tested offline; only `planner_node.py` talks to ROS.

## 1. Configuration space

The robot is a disc of radius 0.25 m; with the 0.05 m safety margin we plan with
**r = 0.30 m**. Turning does not change the footprint, so a configuration is the
centre `(x, y)` and configuration space is a 2-D grid with the same size,
resolution (0.025 m) and origin as `/map`.

* **Input cells.** Every value other than 0 is an obstacle, so occupied (100)
  *and* unknown (−1) cells block the robot. The map border is a ring of occupied
  cells, so the walls are inflated by the same rule as the pillars.
* **Inflation.** For each offset between grid cells, calculate the minimum distance
  between the two cell squares. A dilation kernel blocks a candidate cell when
  that distance to any obstacle square is at most 0.30 m. Every point in a free
  cell therefore has the required clearance from every raw occupied cell. Whole
  cells are marked blocked, so the resulting map is conservatively discretized.
* **Grid ↔ world.** `column = floor((x − origin_x)/res)`, `row = floor((y − origin_y)/res)`;
  data is row-major (`data[row*width + column]`), rows grow with Y. Figures use
  `origin='lower'` so they match Gazebo and RViz.

The result is published on `/hw02/cspace` (same metadata as `/map`, reliable,
transient-local).

### Which gaps close

A gap between two pillars (radius 0.40 m) is passable only if the free space
between them is at least `2r = 0.60 m`, i.e. the centres are at least 1.40 m apart.
The same 0.60 m is needed between a pillar and a wall. The outer pillars (centres
0.45 m from the wall) leave less than 0.05 m, so **all pillar–wall gaps close**.

| Layout | Pillar spacing along each column | Physical gap | After inflation |
| --- | --- | --- | --- |
| `wide` (x = 3, 5) | 1.70 m everywhere | 0.90 m | all three middle gaps open (0.30 m-wide corridors) |
| `mixed`, x = 3 | 1.25, 1.15, **1.55**, 1.15 m | 0.45, 0.35, **0.75**, 0.35 m | only y ≈ 2.85–4.40 open |
| `mixed`, x = 5 | 1.15, **1.55**, 1.15, 1.25 m | 0.35, **0.75**, 0.35, 0.45 m | only y ≈ 1.60–3.15 open |
| `blocked` (x = 4) | 1.02 m everywhere | 0.22 m | all closed |

The two open `mixed` gaps are on opposite sides of y = 3, so the route must go up
through the first column and down through the second. They are narrow after
inflation; the right-hand panels of the `*_cspace.png` figures show the free cells.

![wide_seed0_cspace.png](figures/wide_seed0_cspace.png)
![Physical map vs configuration space, mixed](figures/mixed_seed0_cspace.png)
![blocked_seed0_cspace.png](figures/blocked_seed0_cspace.png)

## 2. PRM

* **Sampling.** Points are drawn uniformly over the map extent with
  `numpy.random.default_rng([seed, attempt])`; points in occupied
  configuration-space cells are discarded. Start and goal are added as nodes 0 and 1
  and are connected with the same rules as the samples.
* **Neighbours.** A `cKDTree` gives each node its **k = 16** nearest neighbours
  within **1.5 m**. Each pair is checked once and the graph is undirected.
* **Edge check.** Grid-line intersections divide each segment into pieces within
  cells. The checker examines each piece and all cells touched at grid lines and
  corners; a touched occupied cell or an out-of-map segment rejects the edge.
* **Why these values.** Uniform samples rarely land inside the narrow `mixed`
  corridor, but an edge between nodes on either side of a gap can pass through it.
  Fairly long edges (1.5 m) and k = 16 give such edges a good chance; longer or more
  edges mainly cost time.

### Retry policy and finite budget

Attempts use **1000, 2000, then 5000** samples. Each attempt builds a fresh roadmap
(seed `[seed, attempt]`) and runs A*; the first path found is used. If all three
fail, the node publishes `no_path_found` and sends no movement request.

## 3. A*

A* runs on the roadmap graph with a binary heap. Cost `g` is the sum of Euclidean
edge lengths; the heuristic `h` is the straight-line distance to the goal. `h`
never overestimates, so the first time the goal leaves the queue its path is the
shortest path **in the roadmap**. It is not the shortest path in the continuous
room: it can only use the sampled nodes, which is why the routes zig-zag slightly
and their lengths differ between seeds.

### Shortcutting the A* path before driving

Roadmap nodes are only about 0.3 m apart, so the raw A* path has 16–24 points. The
helper stops and turns in place at every point, so driving the raw path means many
short stop-and-go legs. After A* finds the path, `shortcut_path` (`planner.py`)
removes points the robot can drive straight past. From the current point it jumps
to the **farthest** later path point whose straight segment passes the **same
full-length edge check** as the roadmap edges, then repeats from there.

* Every leg of the driven route is therefore collision-free in configuration
  space, exactly like a roadmap edge. Adjacent path points are roadmap edges, so
  the procedure always reaches the goal.
* This is post-processing only. The PRM and A* are unchanged, and the route uses
  only points A* chose. The route can only be shorter than the A* path (triangle
  inequality).
* It is on by default; `-p shortcut:=false` drives every A* point instead.
* The figures show both: the A* path (thin dashed orange) and the driven route
  (thick red). `/hw02/planned_path` carries the driven route.

## 4. Execution and failure handling

* The node waits for `/map`, `/hw02/start` and `/hw02/goal` (reliable,
  transient-local), then plans once. `use_sim_time` is enabled inside the node.
* Waypoints are the points of the shortened route after the start. A 10 Hz timer runs a small state
  machine: send waypoint *i* with `go_to`, keep spinning until its future is done,
  then continue on success or stop the whole sequence on failure (status `failed`).
  Waypoint execution does not block a callback waiting for a movement result.
  Planning and figure generation run synchronously when the inputs arrive.
* Statuses on `/hw02/planner_status`: `planning` → `path_found` → `executing` →
  `completed`, or `no_path_found` / `failed`.
* Outputs: `/hw02/cspace`, `/hw02/roadmap` (sphere list of nodes + line list of
  accepted edges), `/hw02/planned_path` (only when a path exists).
* If there is no path the robot is never commanded; the node keeps spinning so the
  observer can confirm the robot stays still.
* On interruption the node attempts to cancel any pending goal. ROS shutdown can
  race with that cleanup; a shutdown traceback was observed once after completion.

## 5. Build, run and dependencies

Platform: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, set up as in the HW2
[installation guide](../environment/README.md).

Declared run dependencies (`package.xml`): `rclpy`, `nav_msgs`, `geometry_msgs`,
`std_msgs`, `visualization_msgs`, `hw02_sim`, `python3-numpy`, `python3-scipy`,
`python3-matplotlib`. All of them are installed by the guide's `apt install` step.

**Build** (from the repository root; build the HW2 environment first, as in the guide):

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
cd assignments/hw02/my_solution
colcon build --symlink-install --base-paths hw02_planner
cd ../../..
```

**Source in every new terminal** (from the repository root):

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
source assignments/hw02/my_solution/install/setup.bash
```

On a machine where other simulations may be running, also give every terminal the
same private domain, e.g. `export ROS_DOMAIN_ID=57 GZ_PARTITION=hw02_$USER`.

**Run** one layout/seed on a fresh world, with the observer started before the
planner, each command in its own terminal:

```bash
# Terminal A: simulation (add rviz:=true to see the cspace, roadmap and path)
ros2 launch hw02_sim simulation.launch.py layout:=mixed

# Terminal B: independent observer
ros2 run hw02_sim check_navigation --layout mixed --timeout 300

# Terminal C: planner
ros2 run hw02_planner planner_node --ros-args -p seed:=0 -p run_name:=mixed \
    -p figure_dir:=assignments/hw02/my_solution/figures
```

Replace `mixed` with `wide` or `blocked` and `seed:=0` with 1 or 2 for the other
runs. Stop all three and restart the simulation between runs. Add
`-p shortcut:=false` to the planner to drive every A* point instead of the
shortened route.

**Readiness:** the earlier setup record reports passing the seven readiness checks
and the `read_map.py` and `move_demo.py` examples. After the clearance and edge
checker changes, the public geometry and motion tests were rerun; the independent
navigation observer was started before every new demonstration below.

## 6. Results

All runs used k = 16, maximum edge 1.5 m, the 1000 → 2000 → 5000 schedule and
shortcutting (the default). Every run was on a fresh world in a private ROS domain.

| Layout | Seed | Attempts (samples) | Retries | Nodes | Edges | Planning time | A* path | Driven route | Execution | Observer |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `wide` | 0 | 1000 | 0 | 575 | 5240 | 0.33 s | 17 pts, 7.41 m | 2 pts, 6.00 m | completed, 31.9 s | PASS (1.80 cm) |
| `wide` | 1 | 1000 | 0 | 579 | 5279 | 0.33 s | 14 pts, 6.07 m | 2 pts, 6.00 m | completed, 32.3 s | PASS (1.85 cm) |
| `wide` | 2 | 1000 | 0 | 616 | 5607 | 0.34 s | 15 pts, 6.05 m | 2 pts, 6.00 m | completed, 32.2 s | PASS (1.81 cm) |
| `mixed` | 0 | 1000 → 2000 | 1 | 1101 | 10004 | 0.87 s | 20 pts, 6.74 m | 7 pts, 6.67 m | completed, 51.2 s | PASS (1.63 cm) |
| `mixed` | 1 | 1000 | 0 | 530 | 4876 | 0.30 s | 15 pts, 6.78 m | 6 pts, 6.75 m | completed, 50.1 s | PASS (1.57 cm) |
| `mixed` | 2 | 1000 → 2000 | 1 | 1113 | 10152 | 0.86 s | 21 pts, 6.78 m | 7 pts, 6.68 m | completed, 51.4 s | PASS (1.90 cm) |
| `blocked` | 0 | 1000 → 2000 → 5000 | 2 | 3397 | 30411 | 2.74 s | — | — | not started | PASS (no path, no movement) |

* **Nodes / edges** are for the final attempt; nodes include start and goal.
* **Planning time** is the wall-clock time for all roadmap attempts and A* searches,
  excluding figure generation and execution. It varies with machine load.
* **A* path / driven route** are planned lengths; points include start. The robot
  receives one `go_to` request per route point after the start. Execution time is
  wall time from the first waypoint command to the completed status.
* **Observer** is the independent `check_navigation` verdict: arrival within
  0.10 m (the final error is shown), stopped for two simulated seconds, and no
  wall/pillar contact. For `blocked` it checks `no_path_found` and no movement.

The stricter configuration-space grid and full-cell edge checks change the sampled
roadmaps and paths compared with earlier runs. Sixteen neighbors improve the chance
of connecting through the narrow mixed-layout passages while keeping retries bounded.
Shortcutting uses the same edge check and reduces the number of waypoint stops.

### Figures

Each figure shows physical obstacles (black), the extra area closed by the robot
radius (grey), roadmap nodes and accepted edges (blue), start (green), goal (gold),
the A* path (thin dashed orange) and the driven route (thick red). Figures for
seeds 1 and 2 are in [`figures/`](figures/).

![wide, seed 0](figures/wide_seed0_plan.png)

![mixed, seed 0](figures/mixed_seed0_plan.png)

![blocked, seed 0](figures/blocked_seed0_plan.png)

## 7. Sampling limitations and the blocked room

For `blocked`, all three attempts (1000, 2000 and 5000 samples) ended with start
and goal in different roadmap components, so the node reported `no_path_found`
and never moved.

A PRM failure alone does **not** prove that no path exists: a finite set of random
samples can miss a narrow passage. `mixed` shows this: some seeds need a later
attempt before the roadmap connects through the narrow passage.

What makes `blocked` different is its geometry: the 0.22 m gaps between adjacent
pillars are too narrow for the 0.60 m planning diameter, and the outer gaps at the
walls are narrower still. The free cells around start and goal also form separate
components of the conservative configuration-space grid. Thus no roadmap based on
this grid can connect them; the independent physical-gap argument explains why the
barrier is impassable even without grid discretization.

## 8. Tests

`hw02_planner/test/test_planning.py` (26 parametrized test cases, all pass) covers:

* world ↔ cell conversion (row = Y, column = X) and points outside the map;
* inflation of entire cells to the planning radius, unknown cells as obstacles,
  wall inflation, and independently calculated square-to-square clearance;
* edge checks at obstacle corners and boundaries, outside the map and in open
  space, including comparison against independent segment–rectangle intersections;
* invalid start and goal handling without publishing a nonexistent roadmap;
* A* picks the shorter of two routes and returns `None` for a disconnected goal;
* shortcutting: a straight free path collapses to start and goal, and a path
  around a wall keeps its corner point instead of cutting through the wall;
* on the supplied rooms: `wide` and `mixed` get A* paths and shortened routes whose
  every leg passes the check (the route has fewer points), `blocked` reports no
  path, and the same seed gives the same path.

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
PYTHONPATH=assignments/hw02/my_solution/hw02_planner:$PYTHONPATH python3 -m pytest -q assignments/hw02/my_solution/hw02_planner/test
```
