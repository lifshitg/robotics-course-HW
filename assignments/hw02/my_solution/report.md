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
* **Inflation.** `scipy.ndimage.distance_transform_edt` gives, for each cell, the
  distance from its centre to the centre of the nearest obstacle cell. An obstacle
  cell is a square, and its nearest corner can be up to half a diagonal closer than
  its centre, so a cell is blocked when

  ```text
  distance_between_centres <= r + resolution / sqrt(2)   = 0.30 + 0.0177 m
  ```

  The added term accounts for the area of the occupied cell, as required.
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
through the first column and down through the second. They are also very narrow
in configuration space: the largest clearance on the line x = 5 is 0.350 m
against a blocking distance of 0.318 m, leaving a corridor only about 6 cm wide
for the robot's centre (about 11 cm at x = 3). The right-hand panels of the
`*_cspace.png` figures show this.

![wide_seed0_cspace.png](figures/wide_seed0_cspace.png)
![Physical map vs configuration space, mixed](figures/mixed_seed0_cspace.png)
![blocked_seed0_cspace.png](figures/blocked_seed0_cspace.png)

## 2. PRM

* **Sampling.** Points are drawn uniformly over the map extent with
  `numpy.random.default_rng([seed, attempt])`; points in occupied
  configuration-space cells are discarded. Start and goal are added as nodes 0 and 1
  and are connected with the same rules as the samples.
* **Neighbours.** A `cKDTree` gives each node its **k = 12** nearest neighbours
  within **1.5 m**. Each pair is checked once and the graph is undirected.
* **Edge check.** Each candidate edge is walked from end to end in steps of half a
  cell (0.0125 m), endpoints included, so no crossed cell can be skipped. The edge
  is rejected if any point lies in an occupied configuration-space cell or outside
  the map.
* **Why these values.** Uniform samples rarely land inside the 6 cm `mixed`
  corridor, but an edge between nodes on either side of a gap can pass through it.
  Fairly long edges (1.5 m) and k = 12 give such edges a good chance; longer or more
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
  Nothing ever blocks inside a callback.
* Statuses on `/hw02/planner_status`: `planning` → `path_found` → `executing` →
  `completed`, or `no_path_found` / `failed`.
* Outputs: `/hw02/cspace`, `/hw02/roadmap` (sphere list of nodes + line list of
  accepted edges), `/hw02/planned_path` (only when a path exists).
* If there is no path the robot is never commanded; the node keeps spinning so the
  observer can confirm the robot stays still.
* On Ctrl+C the node cancels the pending goal and spins briefly so the cancel is sent.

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
ros2 launch hw02_sim simulation.launch.py layout:=mixed gui:=false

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

**Readiness:** all seven checks passed before every run (advancing clock, raw map,
start/goal, fresh robot pose, live contact monitoring, map/base TF, go-to helper).
The setup examples `read_map.py` and `move_demo.py` both passed, and the public
tests passed (9 geometry, 12 motion helper).

## 6. Results

All runs used k = 12, maximum edge 1.5 m, the 1000 → 2000 → 5000 schedule and
shortcutting (the default). Every run was on a fresh world in a private ROS domain.

| Layout | Seed | Attempts (samples) | Retries | Nodes | Edges | Planning time | A* path | Driven route | Execution | Observer |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `wide` | 0 | 1000 | 0 | 579 | 4024 | 0.08 s | 20 pts, 7.48 m | **2 pts**, 6.00 m | completed, 32 s | PASS (1.9 cm) |
| `wide` | 1 | 1000 | 0 | 585 | 4029 | 0.08 s | 18 pts, 6.16 m | **2 pts**, 6.00 m | completed, 32 s | PASS (1.8 cm) |
| `wide` | 2 | 1000 | 0 | 621 | 4254 | 0.08 s | 16 pts, 6.07 m | **2 pts**, 6.00 m | completed, 32 s | PASS (1.8 cm) |
| `mixed` | 0 | 1000 → 2000 | 1 | 1115 | 7656 | 0.23 s | 24 pts, 6.81 m | **6 pts**, 6.69 m | completed, 49 s | PASS (1.8 cm) |
| `mixed` | 1 | 1000 | 0 | 535 | 3749 | 0.12 s | 17 pts, 6.89 m | **6 pts**, 6.82 m | completed, 122 s* | PASS (1.7 cm) |
| `mixed` | 2 | 1000 → 2000 | 1 | 1124 | 7771 | 0.50 s | 23 pts, 6.83 m | **7 pts**, 6.67 m | completed, 55 s | PASS (1.8 cm) |
| `blocked` | 0 | 1000 → 2000 → 5000 | 2 | 3409 | 23171 | 0.98 s | — | — | not started | PASS (no path, no movement) |

* **Nodes / edges** are for the last attempt; nodes include start and goal (a
  draw of 1000 samples keeps the 53–66 % that are free).
* **Planning time** is wall-clock time for all attempts (sampling, edge checks
  and A*), not counting figure saving. It varied with machine load between runs.
* **A\* path / driven route**: points include the start, so the robot receives
  (points − 1) `go_to` requests. The route length is the length actually driven.
* **Execution** is wall time from the first `go_to` to `completed`
  (Gazebo real-time factor 1).
* **Observer** is the independent `check_navigation` verdict: arrival within
  0.10 m (the measured final error is shown), stopped for two simulated seconds, no
  wall/pillar contact. For `blocked` it means `no_path_found` was published and
  the robot stayed within 0.03 m of the start.

**Effect of shortcutting.** In `wide` the straight line from start to goal passes
through the middle gaps, so the robot drives one 6 m leg instead of 15–19 short
ones. In `mixed` the route keeps 5–6 legs, because it must bend to go up through
the x = 3 gap and down through the x = 5 gap; the long legs thread the narrow
corridors without contact. Execution time dropped from 71–90 s to 32 s in `wide`,
and from 80–100 s to 49–55 s in `mixed` (seeds 0 and 2; earlier runs that drove
every A* point).

\* In `mixed` seed 1, the first leg (1.75 m) took 83 s against about 11 s
expected; the other legs took normal times (6–13 s). Replaying the helper's
steering law on that leg gives 11 s, and the similar first legs of seeds 0 and 2
were normal. The slowdown therefore came from the simulation, not the route; its
cause was not identified. The run still passed the observer.

`wide` always succeeds with 1000 samples. `mixed` needed a retry for seeds 0 and 2
because 1000 samples did not produce an edge through one of the narrow gaps.
`wide` seed 0's A* path went through the bottom gaps (y ≈ 1.2, 7.48 m) because its
roadmap had no connected route through the middle gaps near y = 3. A* is optimal
only within the roadmap it is given. Shortcutting still found the direct line,
because the start and goal points are on its path and the straight segment between
them is free.

**A note on interference.** In an earlier batch, one `mixed` seed 2 run failed at a
waypoint with an empty helper message, and a repeat failed with "Goal rejected".
Gazebo's log showed *"Found additional publishers on /clock"*: another simulation
was running on the same machine in the default ROS domain, so two `go_to` action
servers were answering. The node handled this as required. It stopped the
sequence, published `failed`, and sent no more goals. Since then every run uses
its own `ROS_DOMAIN_ID` and `GZ_PARTITION`, as the setup guide recommends on
shared machines.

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
samples can miss a narrow passage. `mixed` shows this. Some seeds need the second
or third attempt because 1000 samples happen not to produce an edge through the
6 cm corridor. Testing ten seeds offline, `mixed` needed 1000 samples for seven,
2000 for two and 5000 for one.

What makes `blocked` different is the geometry. Its largest clearance on the
pillar line x = 4 is 0.10 m, far below the 0.318 m blocking distance, so the
inflated pillars and walls form one solid barrier. The free configuration-space
cells around the start and around the goal are separate connected components of
the grid. A connected-component check confirms this, and the `blocked_seed0_cspace.png`
figure shows it. No number of samples could connect them. The PRM result is consistent
with that, but the proof comes from configuration space, not from the PRM.

## 8. Tests

`hw02_planner/test/test_planning.py` (16 tests, all pass) covers:

* world ↔ cell conversion (row = Y, column = X) and points outside the map;
* inflation of a single cell to the planning radius, unknown cells as obstacles,
  wall inflation;
* full-edge checking: an edge with free endpoints but an obstacle in the middle is
  rejected, edges leaving the map are rejected, open-space edges are accepted;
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
