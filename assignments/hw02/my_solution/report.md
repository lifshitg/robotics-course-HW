# HW02: configuration space, PRM and A* - Adi Megidish

## What we implemented

We created the ROS 2 Python package [hw02_planner](hw02_planner/) to take a raw
occupancy map, find a collision-free route and move the robot through its
waypoints. We used the supplied simulator, localization and single-destination
movement helper.

The solution follows this sequence:

```text
Receive map, start and goal
  -> Inflate obstacles into configuration space
  -> Sample free positions
  -> Build collision-free roadmap connections
  -> Find a route with A*
  -> Execute one waypoint at a time
```

The main code is divided into three files:

| File | Responsibility |
| --- | --- |
| [planning.py](hw02_planner/hw02_planner/planning.py) | Grid conversion, obstacle inflation, edge checking, PRM and A* |
| [node.py](hw02_planner/hw02_planner/node.py) | Receiving ROS messages, coordinating planning, publishing outputs and executing waypoints |
| [visualization.py](hw02_planner/hw02_planner/visualization.py) | Saving physical-map, configuration-space, roadmap and path figures |

We implemented PRM and A* ourselves. SciPy supplies binary dilation and
nearest-neighbor queries, not a complete planner. The planner receives no layout
name and does not use hardcoded pillar coordinates or routes.

## How the code works

### Stage 1: receive the map and targets

The ROS node subscribes to `/map`, `/hw02/start` and `/hw02/goal` using reliable,
transient-local QoS, so it can receive these static messages even when it starts
after the simulation. It also receives the robot pose and collision state.

Before planning, we wait for the required messages, nonzero simulation time,
fresh pose/contact monitoring and an available movement helper. We check that
the robot is near the supplied start and that the map and targets use the `map`
frame. The node uses `use_sim_time=True`.

The map is converted to a two-dimensional array: columns represent X and rows
represent Y. Coordinate conversion uses the map's resolution, origin translation
and planar origin rotation. Every nonzero cell, including unknown `-1`, is
treated as occupied.

### Stage 2: build configuration space

Planning directly on the raw map would treat the robot as a point and could send
it through a gap smaller than its body. We therefore expand obstacles by the
robot radius of 0.25 m plus a 0.05 m safety margin: **0.30 m** in total. After
inflation, we can plan the robot center as a point in the remaining free space.
The map exterior is occupied too, so inflation also keeps the robot away from
room boundaries.

In `Grid.inflate()`, we account for the full square area of occupied cells,
not only their centers. For a candidate cell offset by `(dc, dr)` from an
occupied cell, the minimum distance between the two closed squares is:

```text
dx = max(abs(dc) - 1, 0) * resolution
dy = max(abs(dr) - 1, 0) * resolution
```

We mark the candidate occupied when `dx^2 + dy^2 <= 0.30^2`, allowing a small
floating-point tolerance. Binary dilation applies this rule across the grid.
This keeps every point in a retained free cell clear of the expanded obstacles,
but can close small extra slivers because it marks whole cells.

### Stage 3: sample free positions

In `plan()`, we first reject a start or goal that touches occupied configuration
space or leaves the map. We then choose distinct free-cell centers uniformly
without replacement and convert them to world coordinates. Start and goal are
added as explicit roadmap vertices.

We use one `numpy.random.default_rng(seed)` throughout the run for reproducible
sampling. If the first roadmap has no route, we build a fresh roadmap with a
larger sample budget, up to three attempts:

| Parameter | Value |
| --- | --- |
| Sample budgets | 600, 1200, 1800 |
| Maximum attempts / retries | 3 / 2 |
| Maximum total sampled configurations across attempts | 3600 |
| Neighbor count | 20 |
| Maximum connection length | 1.5 m |
| Roadmap | Undirected union of the bounded k-nearest-neighbor connections |
| Start/goal | Explicit vertices, included in the same neighbor search |
| Edge cost / A* heuristic | Euclidean length / Euclidean distance to goal |

### Stage 4: connect the roadmap safely

We use `cKDTree` to find up to 20 nearest neighbors for each vertex, keeping only
candidate connections at most 1.5 m long. Duplicate candidate pairs are removed
and the pairs are sorted before checking them.

For each candidate, `Grid.segment_free()` checks the **entire segment**, not just
its endpoints. It finds every vertical and horizontal grid-boundary crossing,
then examines those crossings and the intervals between them. On a grid line it
checks cells on both sides; at a corner it checks all four adjacent cells.

We reject a segment if it touches an occupied configuration-space cell or leaves
the map. Accepted segments become undirected graph edges, with their Euclidean
lengths stored as costs. This prevents two individually free samples from being
connected through a pillar or across a blocked gap.

### Stage 5: search the roadmap with A*

Our `astar()` function searches from the start vertex to the goal vertex using:

```text
priority = distance traveled so far + Euclidean distance to the goal
```

A priority queue selects the next vertex. We store the best known cost and
parent for each reached vertex, updating them whenever a cheaper route is found.
When the goal is reached, we follow its parents backward and reverse the result
to obtain the ordered start-to-goal path.

If A* cannot reach the goal, the planner tries the next sampling budget. Once
all attempts are exhausted, it reports `no_path_found` and sends no movement
requests. It never executes a partial route toward a disconnected goal.

### Stage 6: publish and save the plan

Once planning finishes, `publish_plan()` publishes the following outputs in the
`map` frame where applicable, all using reliable, transient-local QoS:

| Topic | Message | Contents |
| --- | --- | --- |
| `/hw02/cspace` | `nav_msgs/OccupancyGrid` | Inflated cells, original map metadata |
| `/hw02/roadmap` | `visualization_msgs/MarkerArray` | Samples and accepted edges |
| `/hw02/planned_path` | `nav_msgs/Path` | Ordered start-to-goal poses, or empty for no path |
| `/hw02/planner_status` | `std_msgs/String` | `planning`, `path_found`, `executing`, `completed`, `no_path_found`, `failed` |

The figure function places the physical map beside the inflated map, samples,
accepted edges and selected path. Axes use world coordinates with Y increasing
upward. A no-path figure shows the disconnected roadmap without a fabricated
route. The node also saves planning parameters, graph size, timing, waypoints
and the final status to `metrics.json`.

### Stage 7: execute the waypoints and handle failures

After publishing `path_found`, the node checks movement readiness again and
publishes `executing`. It skips the path's initial start position and calls
`RobotClient.go_to(x, y)` for each remaining waypoint.

We keep spinning the ROS executor while waiting for each asynchronous result,
outside subscription callbacks. Only a successful result allows the next
waypoint to be requested. The provided helper handles turning and driving;
our planner does not publish velocity commands.

When all waypoints succeed, the node publishes `completed`. An action failure,
collision or timeout stops the sequence, logs the reason and publishes `failed`.
On interruption, pending movement is cancelled before the node is destroyed.
After completion or bounded no-path reporting, the node keeps spinning for at
least three simulated seconds, with a wall-time deadline if simulation time
stops.

## Environment, dependencies and readiness

We used ROS 2 Jazzy and Gazebo Harmonic. Dependencies are declared in
[package.xml](hw02_planner/package.xml) and [setup.py](hw02_planner/setup.py).
The environment and planner built successfully, all seven readiness checks
passed, and both supplied examples completed without collisions. We restarted
the world before each planner run.

## Exact build and run commands

Run these commands from the repository root using the system Python/ROS
installation, not a virtual environment:

```bash
source /opt/ros/jazzy/setup.bash
cd assignments/hw02/environment
colcon build --symlink-install --base-paths src --executor sequential
source install/setup.bash
cd ../my_solution
colcon build --symlink-install --base-paths hw02_planner --executor sequential
source install/setup.bash
cd ../../..
```

In every new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
source assignments/hw02/my_solution/install/setup.bash
export ROS_DOMAIN_ID=73
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=adime_hw02
```

Choose unused isolation settings on a shared machine and match them in all three
terminals. Terminal A:

```bash
ros2 launch hw02_sim simulation.launch.py layout:=mixed gui:=false
```

Terminal B:

```bash
ros2 run hw02_sim readiness_demo
ros2 run hw02_sim check_navigation --layout mixed --timeout 240
```

Terminal C, after the observer starts:

```bash
ros2 run hw02_planner plan --seed 0 --output-dir build/hw02/manual_mixed_seed0
```

Restart for each layout/seed. Add `rviz:=true` to the simulation launch for the
preconfigured map/roadmap/path displays. GUI/RViz interaction was not validated;
headless physics and saved figures were validated.

For the original setup examples, in a fresh `wide` world:

```bash
python3 assignments/hw02/my_solution/read_map.py
python3 assignments/hw02/my_solution/move_demo.py
```

### Automated reproduction

After sourcing both overlays, run:

```bash
python3 assignments/hw02/my_solution/run_evaluation.py
```

The runner launches a new headless world for every required layout/seed, waits
for readiness, starts the supplied independent observer, then runs the planner.
It uses unique Gazebo partitions and isolated ROS domains 160 through 166.
Use `--domain-base` if those domains are occupied. Each run has a bounded wall-time
deadline. Any failed planner, readiness check or observer returns a nonzero exit.

Figures and metrics are persisted under [results/](results/), with process logs
under ignored `build/hw02/evaluation/`. Some Gazebo launch wrappers require
SIGTERM escalation on shutdown, as documented by the supplied environment. The
runner additionally identifies and terminates only its own surviving descendants
and checks that they stopped before launching the next world.

## Physical map versus configuration space

For two pillars of radius 0.40 m, the physical gap is their center spacing minus
0.80 m. The 0.60 m robot-planning diameter must fit into that gap, with additional
conservatism from occupied-cell areas and whole-cell inflation.

- **Wide:** vertical pillar spacing is 1.70 m, giving 0.90 m physical gaps.
  These remain traversable after inflation. The roadmap can cross both columns
  near the start/goal height.
- **Mixed:** physical vertical gaps include 0.35 m and 0.45 m openings, which
  close in configuration space. The 1.55 m pillar spacings give 0.75 m physical
  openings that remain passable. The usable opening in the left column is above
  the usable opening in the right column, so the route must change direction.
- **Blocked:** 1.02 m pillar spacing gives 0.22 m physical gaps, smaller than the
  0.60 m planning diameter. Inflation joins the pillar chain to itself and the
  boundary obstacles, separating start from goal.

No runtime planner decision uses these layout-specific observations. They explain
the supplied demonstration geometry only. In general, failure of a finite PRM
does **not** prove physical impossibility: a narrow free passage may simply have
too few samples or missing connections. The no-path output therefore states
that the finite roadmap budget was exhausted, not that every possible route
has been ruled out.

## Measured planning and execution results

These are actual headless Gazebo runs of this implementation, not reference
planner results or action-success-only checks. Every run used a fresh world and
the default parameters above. Planning time is wall time for inflation plus all
PRM attempts and A*, excluding plotting and robot execution. Sample, node and edge
counts describe the final attempt; nodes include start and goal. Edges are
undirected and counted once. Full-precision measurements, waypoints, parameters
and observer messages are in [results/summary.json](results/summary.json).

| Layout | Seed | Samples | Neighbors | Retries | Planning (s) | Nodes | Edges | Path (m) | Execution / observer |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wide | 0 | 600 | 20 | 0 | 1.642 | 602 | 6820 | 6.021 | completed / PASS |
| wide | 1 | 600 | 20 | 0 | 2.084 | 602 | 6847 | 6.067 | completed / PASS |
| wide | 2 | 600 | 20 | 0 | 2.220 | 602 | 6785 | 6.029 | completed / PASS |
| mixed | 0 | 600 | 20 | 0 | 2.031 | 602 | 6748 | 6.769 | completed / PASS |
| mixed | 1 | 600 | 20 | 0 | 1.753 | 602 | 6885 | 6.668 | completed / PASS |
| mixed | 2 | 1200 | 20 | 1 | 5.314 | 1202 | 13656 | 6.698 | completed / PASS |
| blocked | 0 | 1800 | 20 | 2 | 9.462 | 1802 | 20052 | none | no movement / PASS |

The independent observer measured these final goal errors:

| Layout | Seed 0 | Seed 1 | Seed 2 |
| --- | --- | --- | --- |
| wide | 0.0189 m | 0.0191 m | 0.0195 m |
| mixed | 0.0196 m | 0.0186 m | 0.0188 m |

All six solvable runs arrived within the required 0.10 m, stayed stopped for two
simulated seconds and had a fresh, clear wall/pillar contact stream. The blocked
run exhausted all three attempts, published `no_path_found` and passed the
independent no-movement check (within 0.03 m of its start). It did not issue any
movement goal. The node remained alive for three simulated seconds afterward.

The mixed-room run with seed 2 required an additional attempt; this illustrates why
a disconnected first roadmap is not treated as an impossibility proof. Larger
budgets increase graph size and planning time, and may yield different path
lengths. The algorithm minimizes distance on its sampled graph, not over all
continuous collision-free paths. Physical execution stops near each waypoint,
so graph path length is not a measurement of the exact robot trajectory.

### Figures

Each figure compares the received physical map with configuration space and
shows samples, accepted roadmap edges, start/goal and the selected A* path.

#### Wide, seed 0

![Wide: physical map and configuration-space roadmap/path.](results/wide_seed0/plan.png)

Additional runs: [seed 1](results/wide_seed1/plan.png),
[seed 2](results/wide_seed2/plan.png).

#### Mixed, seed 0

![Mixed: closed narrow gaps and the direction-changing route.](results/mixed_seed0/plan.png)

Additional runs: [seed 1](results/mixed_seed1/plan.png),
[seed 2](results/mixed_seed2/plan.png).

#### Blocked, seed 0

![Blocked: separating inflated obstacles and disconnected roadmap; no fabricated path.](results/blocked_seed0/plan.png)

## Summary

We implemented the complete pipeline from a received occupancy map to sequential
robot movement: conservative configuration-space inflation, seeded free-space
sampling, whole-segment collision checking, PRM construction and A* search.
The same planner completed all six seeded runs in the solvable rooms and
reported a bounded no-path result without moving in the blocked room.

The results describe headless execution on the existing installation, not
interactive Gazebo/RViz graphics or performance on other hardware. The main
algorithmic limitation remains finite sampling: a missing roadmap path does not
generally prove that no physical path exists.
