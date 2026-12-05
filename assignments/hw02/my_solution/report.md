# HW2 report: configuration space, PRM and A*

The solution is a single ROS 2 Python node, `solution`, in the package
`my_solution/hw02_planner`. It inflates the received map into configuration space,
builds a probabilistic roadmap (PRM) on it, finds a route with A* and drives it one
waypoint at a time with the provided `RobotClient.go_to`. All three layouts pass the
public observer for seeds 0, 1 and 2: `wide` and `mixed` reach the goal, `blocked`
reports `no_path_found` and does not move.

## Build and run

From the repository root, in every terminal:

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
```

Build once (and after changing `package.xml` or `setup.py`):

```bash
cd assignments/hw02/my_solution
colcon build --symlink-install
cd ../../..
source assignments/hw02/my_solution/install/setup.bash
```

Run layout `L` (`wide`, `mixed` or `blocked`) with seed `N` (0, 1 or 2), restarting the
simulation between runs:

```bash
# terminal A
ros2 launch hw02_sim simulation.launch.py layout:=L rviz:=true
# terminal B (start before the node)
ros2 run hw02_sim check_navigation --layout L --timeout 300
# terminal C (also source my_solution/install/setup.bash)
ros2 run hw02_planner solution --ros-args -p seed:=N
```

The node keeps running after it finishes, so its latched outputs stay available.
Stop it with Ctrl+C, which also cancels a movement in progress.

Tests and figures (no simulation needed):

```bash
python3 -m pytest -q assignments/hw02/my_solution/hw02_planner/test
python3 assignments/hw02/my_solution/make_figures.py
```

### Dependencies

Declared in `package.xml`: `rclpy`, `std_msgs`, `geometry_msgs`, `nav_msgs`,
`visualization_msgs`, `hw02_sim` (for `RobotClient` and `MAP_QOS`), `python3-numpy`,
`python3-scipy` (only `cdist` for the pairwise distance matrix), and `python3-pytest`
for the tests. `make_figures.py` also uses Matplotlib, which the environment setup
installs.

### Readiness

On Ubuntu 24.04 (distrobox), ROS 2 Jazzy and Gazebo Harmonic:

- `ros2 run hw02_sim readiness_demo`: all seven checks PASS (advancing clock, raw map,
  start/goal, fresh robot pose, live contact monitoring, map/base TF, go-to helper), before
  every run below.
- `read_map.py`: PASS, 320 × 240 map, 0.025 m, origin (0, 0), 8,000 occupied, 0 unknown.
- `move_demo.py`: PASS (fresh localization and helper, outward movement, return to start).
- `pytest assignments/hw02/tests/test_environment.py`: 9 passed.
- `ROS_DOMAIN_ID=84 pytest assignments/hw02/tests/test_motion.py`: 12 passed.

## Message flow

```
/map, /hw02/start, /hw02/goal (reliable, transient local)
      │ wait until all three arrived (20 s limit, else status "failed")
      ▼
build_cspace ──► /hw02/cspace                      /hw02/planner_status:
      │                                              planning
      ▼                                              path_found / no_path_found
prm_preprocess (start = node 0, goal = node 1)       executing
      │ ──► /hw02/roadmap                            completed / failed
      ▼
a_star ──► /hw02/planned_path
      │
      ▼
execute_path: go_to(waypoint), wait for success, next waypoint
```

All published outputs are in `map` and use the map's own QoS profile (`MAP_QOS`:
reliable, transient local), so RViz or the observer receive them even when they
subscribe later.

## Grid and coordinates

The map is row-major: cell `(x, y)` is `data[y * width + x]`, column = X, row = Y,
row 0 at the bottom (Y = 0). A cell covers `[origin + x·res, origin + (x+1)·res)`.

- `to_cell` (metres → cell) uses `floor((p − origin) / res)`: the cell containing
  the point.
- `to_pose` (cell → metres) returns the cell's **center**,
  `origin + (cell + 0.5) · res`. Waypoints are sent to cell centers, because edges
  are checked between cell centers.

The resolution arrives as a float32 (0.02500000037). Both functions round it to 6
digits first. Without that, x = 1.0 m gives `floor(39.9999994)` = 39 instead of 40.
Every one of the 76,800 cells survives `to_cell(to_pose(cell))` unchanged.

## Configuration space

The robot is a disk of radius 0.30 m (0.25 m + 0.05 m margin) = 12 cells. A cell of
configuration space is blocked if the robot, with its center **anywhere in that
cell**, could touch an occupied or unknown cell, or leave the map.

Both cells are squares, so the closest two points of the robot's cell and an
obstacle cell at offset `(dx, dy)` are `max(|dx| − 1, 0)` and `max(|dy| − 1, 0)` cells
apart along each axis. The footprint is every offset with

```
max(|dx| − 1, 0)² + max(|dy| − 1, 0)² ≤ 12²
```

545 offsets, reaching 13 cells along each axis. "Anywhere in the cell" is what lets the
edge check below work cell by cell. The cost is up to one cell of extra clearance on
each side.

`build_cspace` builds outward from obstacles: it starts with every cell free and, for
each occupied or unknown cell (`data != 0`), marks the footprint around it. The
footprint is symmetric, so "the robot at A touches cell B" is the same as "the robot
at B touches cell A". A band 13 cells wide along the map edge is also blocked,
because there the footprint would leave the map. On these maps the border walls
already cover it. Building outward takes 0.2 s, against 11.5 s for checking the
footprint around each of the 76,800 cells.

### Which gaps close

The figures put the raw map (left) next to configuration space (right; black = raw
obstacle, light blue = blocked by inflation). Pillars have radius 0.40 m, so a gap
between two pillars is `Δy − 0.80` m wide. The robot needs more than 0.60 m.

| Layout | Gaps between neighbouring pillars | Free width left in configuration space |
| --- | --- | --- |
| `wide` | 3 per column, 0.90 m each | 0.200–0.225 m: all open |
| `mixed`, x = 3 | 0.45, 0.35, **0.75**, 0.35 m | only the 0.75 m gap (y ≈ 3.6) stays open, 0.075 m wide |
| `mixed`, x = 5 | 0.35, **0.75**, 0.35, 0.45 m | only the 0.75 m gap (y ≈ 2.4) stays open, 0.050 m wide |
| `blocked` | 5 gaps of 0.22 m | all closed |

The gaps next to the walls are 0.05 m and close in every layout. In `mixed`, the
four gaps under 0.60 m close, and the two 0.75 m gaps stay open. They are offset (y ≈
3.6 at x = 3, y ≈ 2.4 at x = 5), so every route changes direction between the
columns. Geometrically 0.75 − 0.60 = 0.15 m remains. The raw map marks every cell a
pillar touches, and the "anywhere in the cell" test adds up to one more cell on each
side, so 2–3 cells (0.050–0.075 m) are left.

![wide](figures/wide.png)
![mixed](figures/mixed.png)
![blocked](figures/blocked.png)

## PRM

`prm_preprocess` follows the lecture's preprocessing algorithm:

1. **Sampling:** 500 attempts (`PRM_SAMPLE_ATTEMPTS`), each a uniformly random cell.
   It is kept if free in configuration space. The start and goal cells are nodes 0 and
   1, so they are connected by the same rule as every other node. The random generator
   is `random.Random(seed)` with the `seed` ROS parameter.
2. **Neighbours:** every pair of nodes closer than 3 m (`NEIGHBOR_RADIUS`, 120 cells),
   using a pairwise distance matrix.
3. **Local planner:** the straight segment between the two cell centers, accepted
   only if `collision_free`. The edge cost is its Euclidean length, stored in an
   `n × n` matrix (0 = no edge).

**Full-edge checking.** `collision_free` visits **every** cell the segment passes
through, in order, with a grid traversal (Amanatides & Woo): from the current cell, step
into the neighbour whose boundary the segment crosses first, comparing the two
crossing points exactly in integers. It rejects the edge at the first blocked cell or
the first cell outside the map. Since configuration space is valid for the center
anywhere in a free cell, every point of an accepted edge is safe. There is no step
size and nothing to miss between samples. A segment through an exact grid corner
steps diagonally: the corner belongs to the cell already checked.

The 3 m radius is large for this room. It gives 10,000–21,000 edges and planning takes
0.11–0.24 s, which is affordable here. It also lets one edge cross a narrow gap with
no sample inside it, which matters for `mixed` (see sampling limitations).

## A*

`a_star` is the standard algorithm on the roadmap: an open set as a heap of
`(f, node)` with `f = g + h`, `g` as the best known cost, `came_from` for the path.
`h` is the Euclidean distance to the goal, which never overestimates the remaining
cost, so the first time the goal is popped its path is optimal on the roadmap. A node
whose `g` improves is pushed again instead of updated in place, and its outdated
entries are harmless with this heuristic. If the open set empties, there is no path.

## Execution and statuses

`execute_path` waits up to 30 s for the helper, then for each waypoint after the
start calls `go_to(x, y)` and spins until the result arrives (the helper fails it
after 130 s at the latest). It stops at the first failure. The node publishes the
statuses `planning`, `path_found`, `executing`, then `completed` or `failed`, or
`no_path_found`. With no path it never calls `go_to` and keeps running.

There is no retry policy: one roadmap per run, with a fixed budget of 500 sample
attempts.

## Results

Each run: fresh simulation, observer started first, then the node. Planning time is
wall-clock time for sampling, edges and A*.

| Layout | Seed | Nodes | Edges | Planning | Path | Waypoints | Observer |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| `wide` | 0 | 305 | 13,349 | 0.14 s | 6.00 m | 3 | PASS, goal error 0.013 m |
| `wide` | 1 | 285 | 11,749 | 0.14 s | 6.00 m | 3 | PASS, 0.013 m |
| `wide` | 2 | 295 | 12,660 | 0.14 s | 6.00 m | 3 | PASS, 0.014 m |
| `mixed` | 0 | 285 | 11,915 | 0.12 s | 6.92 m | 5 | PASS, 0.005 m |
| `mixed` | 1 | 258 | 9,923 | 0.11 s | 7.02 m | 6 | PASS, 0.008 m |
| `mixed` | 2 | 266 | 10,814 | 0.11 s | 7.39 m | 5 | PASS, 0.005 m |
| `blocked` | 0 | 340 | 21,474 | 0.23 s | no path | 0 | PASS, `no_path_found`, no movement |
| `blocked` | 1 | 324 | 20,196 | 0.22 s | no path | 0 | PASS, `no_path_found`, no movement |
| `blocked` | 2 | 335 | 21,223 | 0.24 s | no path | 0 | PASS, `no_path_found`, no movement |

Settings in every run: 500 sample attempts, neighbour radius 3 m, no retries. Every
solvable run stopped for two simulated seconds with no wall or pillar contact.

In `wide` the straight line from start to goal is free. Every seed's waypoints lie
within 4 cm of it (path 6.00 m), at whichever samples are closest to it. In `mixed` every route goes
through the open gap at x = 3 near y = 3.6, drops to the gap at x = 5 near y = 2.4,
and returns to y = 3. The seeds differ only by where the samples next to the gaps
fall.

The same nine runs were repeated at 8× simulation speed (Gazebo's physics service
`set_physics` with `real_time_factor: 8`) and passed with the same roadmaps and paths.
The goal errors were 0.013–0.037 m: the helper's control loop runs on wall time, so it
corrects less often per simulated second.

## No path in `blocked`, and sampling limits

In `blocked`, every seed's roadmap has two separate components, one on each side of
the pillar row. A* exhausts the start's component and returns no path, the node
publishes `no_path_found` and never moves. The search is bounded: 500 sample attempts
and one search.

A finite roadmap without a route does not prove that no route exists in general: a
narrow passage can be missed because no sample, or no edge, lands in it. Here the
proof comes from configuration space, not from the roadmap. All five 0.22 m gaps are
far below the 0.60 m the robot needs, and the whole pillar column is blocked in
configuration space, so its free space has two disconnected parts.

`mixed` shows the sampling limit in the other direction. Its open gaps are only 2–3
cells wide: the middle 0.4 m of each gap holds about 60 of the 40,796 free cells
(0.15%), so a sample rarely lands inside one.
The roadmap crosses them only with long edges between samples on either side that
happen to line up with the gap. With 500 attempts and a 3 m radius that happened in
all three seeds. With a much smaller radius or fewer samples, `mixed` would report no
path although the gap is open, which is why the radius is large.

## Tests

`hw02_planner/test/test_planner.py`, 16 tests (also run by `colcon test`):

| Area | What is checked |
| --- | --- |
| Grid conversion | start/goal (1, 3), (7, 3) m → cells (40, 120), (280, 120) despite the float32 resolution; `to_pose` returns cell centers; cell → pose → cell on all 76,800 cells; a non-zero origin |
| Inflation | a single obstacle blocks exactly the 545-cell footprint (reach 13 along the axes, the diagonal limit at (9, 9)); unknown cells inflate like occupied ones; the edge band; a random 70 × 50 map with occupied and unknown cells against a brute-force check of every cell |
| Full-edge checking | an edge through an obstacle between free endpoints is rejected; a segment through a grid corner does not touch the side cells; leaving the map is a collision; 4,000 random edges in both directions against dense sampling of the segment |
| Roadmap | same seed → same roadmap, different seed → different samples; start and goal are nodes 0 and 1; every sample free; edges symmetric, shorter than the radius, collision-free, weighted by Euclidean length |
| A* | path cost equals Dijkstra (SciPy) on random roadmaps, including disconnected ones (where A* must return no path); every step is an edge; the cheaper of two detours; start = goal |

`make_figures.py` rebuilds each layout's map with the simulation's own `raw_map()` and
runs the same functions with the node's settings. Its node counts, edge counts and
path lengths match the live runs above exactly.

## Known limitations

- Configuration space allows the robot center anywhere in a free cell, plus the raw
  map's own rounding up of obstacle cells. That leaves up to two cells (5 cm) less
  room than the physical geometry. It is what closes the narrow gaps to 2–3 cells
  in `mixed`.
- The edge matrix uses 0 for "no edge", so two samples in the same cell are never
  connected to each other. They are still connected through their other neighbours.
- If the simulation is restarted while the node runs, the node does not replan.
  Restart the node with the simulation.
