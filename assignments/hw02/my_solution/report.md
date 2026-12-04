# HW2 — Configuration space, PRM and A*

Yuval Bublil

## Overview

The planner subscribes to the supplied raw map, start and goal, builds a configuration-space
grid, samples a probabilistic roadmap with full-length edge checking, runs A* on that roadmap,
and drives the resulting waypoints through the single-destination helper. Nothing branches on
the layout name; the same code handles `wide`, `mixed` and `blocked`.

Package: `hw02_plan` (`assignments/hw02/my_solution/hw02_plan`). Node: `hw02_planner`.
Modules: `cspace.py`, `prm.py`, `astar.py`, `plan.py`.

## Configuration space

The raw map is physical and uninflated. A cell is treated as occupied when its value is not 0,
so both occupied (100) and unknown (<0) cells, and the already-occupied boundary ring, are
obstacles. The planning radius is 0.30 m (0.25 m footprint + 0.05 m margin).

Inflation uses a Euclidean distance transform over the free cells: the clearance of a free cell
is its distance to the nearest occupied cell times the 0.025 m resolution, and the cell is
configuration-space free only when that clearance is at least 0.30 m. All metadata (resolution,
width, height, origin) is read from the received message. The result is published on
`/hw02/cspace` with the same metadata.

Because every pillar grows by 0.30 m and the walls grow inward by 0.30 m, gaps narrower than
about 0.60 m close. In `wide` the pillar columns keep passages wide enough that even the corridor
along y = 3 stays open. In `mixed` most inter-pillar gaps close and only two offset gaps remain
passable, which forces a route that changes direction. In `blocked` the pillar column at x = 4
merges into a single barrier spanning the room, so no free corridor crosses it.

## Roadmap (PRM)

Samples are drawn uniformly over the map extent and kept only when they fall in free
configuration space, so samples automatically respect the inflated walls and pillars. Neighbors
come from a k-d tree (k nearest). An edge is accepted only when every step along its full length,
sampled at the map resolution, stays in free configuration space and inside the map — endpoint
checks alone are not used. Start and goal are inserted as extra nodes and connected to their
nearest neighbors with the same edge test.

Parameters are node parameters with documented defaults: `num_samples=3000`, `k_neighbors=15`,
`seed=0`, `max_retries=2`. Sampling uses `numpy.random.default_rng(seed)` for reproducibility.
When A* finds no route, the sample count is doubled and the roadmap is rebuilt, up to the retry
limit, after which no path is reported. This keeps the budget finite.

## A*

A* runs on the roadmap graph. Edge cost is Euclidean length; the heuristic is the straight-line
distance from a node to the goal, which is admissible because no roadmap edge is shorter than the
straight line between its endpoints. The returned node sequence is then shortened with a
string-pulling pass that keeps a later waypoint whenever the straight segment to it is collision
free under the same edge test, which removes redundant intermediate turns.

## Execution and failure handling

The route is published on `/hw02/planned_path` (visualization only) and the roadmap on
`/hw02/roadmap`. Waypoints after the start are sent to `RobotClient.go_to` one at a time; the next
request is issued only after the current result reports success. Any failure stops the sequence
and publishes `failed`. The executor keeps spinning so action results are delivered without
blocking a callback. On shutdown the pending movement is cancelled.

Status is published on `/hw02/planner_status`: `planning`, then `path_found` and `executing` and
`completed` for a solvable layout, or `no_path_found` for the blocked layout. After reporting no
path the node stays alive and sends no commands, so the robot remains stopped.

## Results

Planning statistics (offline, same parameters as the node), seeds 0, 1 and 2:

| Layout | Seed | Nodes | Edges | Plan time | Waypoints | Path length | Outcome |
| --- | --- | --- | --- | --- | --- | --- | --- |
| wide | 0 | 3002 | 25506 | 0.54 s | 2 | 6.00 m | path |
| wide | 1 | 3002 | 25366 | 0.52 s | 2 | 6.00 m | path |
| wide | 2 | 3002 | 25468 | 0.54 s | 2 | 6.00 m | path |
| mixed | 0 | 3002 | 25518 | 0.54 s | 6 | 6.67 m | path |
| mixed | 1 | 3002 | 25473 | 0.53 s | 8 | 6.59 m | path |
| mixed | 2 | 3002 | 25467 | 0.55 s | 5 | 6.64 m | path |
| blocked | 0 | 12002 | 100650 | 3.76 s | — | — | no path |
| blocked | 1 | 12002 | 101150 | 3.93 s | — | — | no path |
| blocked | 2 | 12002 | 100688 | 3.75 s | — | — | no path |

Node counts include the start and goal. For `blocked` the retry budget escalates 3000 → 6000 →
12000 samples and still finds no route, as expected.

Public independent check (`ros2 run hw02_sim check_navigation --layout L`):

| Layout | Result |
| --- | --- |
| wide | PASS — goal error 0.0185 m, stopped 2 simulated seconds, contact stream clear |
| mixed | PASS — goal error 0.0194 m, stopped 2 simulated seconds, contact stream clear |
| blocked | PASS — no path reported, no movement, stopped 2 simulated seconds, contact stream clear |

Readiness (`ros2 run hw02_sim readiness_demo`) and both examples (`read_map.py`, `move_demo.py`)
report PASS against a running simulation.

Figures for all three layouts (physical map, configuration space, samples, roadmap edges,
start/goal and selected path; no route is drawn for `blocked`) are under
[`figures/`](figures). Recorded demonstrations are linked in the pull request.

## Sampling limitation versus a blocked room

A finite roadmap that finds no route does not by itself prove the room is impossible: a narrow
passage might need more samples. The retry escalation is there to distinguish the two cases. In
`blocked` the inflated pillars merge into a continuous barrier across x = 4, so the free space is
genuinely split into two components and no sample count can connect them — the no-path result is
a property of the configuration space, not of the sampling budget. The `mixed` passages are only
about 0.15 m wide in configuration space and need a dense roadmap, which is why the default sample
count is high.

## Build and run

From the repository root, in each terminal source ROS and the two overlays:

```bash
source /opt/ros/jazzy/setup.bash
cd assignments/hw02/environment
colcon build --symlink-install --base-paths src --executor sequential
source install/setup.bash
cd ../../..
colcon --log-base assignments/hw02/my_solution/log build \
  --symlink-install --base-paths assignments/hw02/my_solution \
  --build-base assignments/hw02/my_solution/build \
  --install-base assignments/hw02/my_solution/install
source assignments/hw02/my_solution/install/setup.bash
```

Terminal A (simulation), terminal B (observer), terminal C (planner):

```bash
ros2 launch hw02_sim simulation.launch.py layout:=wide gui:=false
ros2 run hw02_sim check_navigation --layout wide
ros2 run hw02_plan plan
```

Figures are regenerated without a running simulation:

```bash
python3 assignments/hw02/my_solution/make_figures.py
```

Dependencies: `rclpy`, `hw02_sim`, `nav_msgs`, `geometry_msgs`, `std_msgs`, `visualization_msgs`,
`numpy`, `scipy`.
