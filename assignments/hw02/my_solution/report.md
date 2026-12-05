# HW2 — Configuration Space, PRM and A*

**Students:** Roi Prives, Tal Leonov

All results come from Gazebo runs on our machine (WSL2, Ubuntu 24.04, ROS 2 Jazzy, Gazebo
Harmonic 8.x). The world was restarted for every run and the public observer (`check_navigation`)
was started before the planner.

## 1. Build, run, dependencies, readiness

Package: `hw02_solution` (ament_python). `planner_core.py` holds C-space, edge checking, PRM and
A* (no ROS imports); `planner_node.py` holds ROS I/O and execution; `figures.py` makes the plots.

**Declared dependencies:** `rclpy`, `std_msgs`, `geometry_msgs`, `nav_msgs`, `visualization_msgs`,
`hw02_sim`, `hw02_interfaces`, `python3-numpy`, `python3-scipy`, `python3-matplotlib`
(test: `python3-pytest`). SciPy is used only for `binary_dilation`, `label` and `cKDTree`
nearest-neighbour queries; sampling, edge checking, the roadmap and A* are our own code.

```bash
# build (repository root, HW1 not sourced)
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
cd assignments/hw02/my_solution && colcon build --symlink-install --base-paths hw02_solution && cd ../../..
python3 -m pytest -q assignments/hw02/my_solution/hw02_solution/test      # 16 passed

# run, one terminal each (C also sources assignments/hw02/my_solution/install/setup.bash)
ros2 launch hw02_sim simulation.launch.py layout:=mixed rviz:=true                  # A
ros2 run hw02_sim check_navigation --layout mixed --timeout 300                      # B
ros2 run hw02_solution planner --ros-args -p seed:=0 -p run_label:=mixed \
    -p figure_dir:=assignments/hw02/my_solution/figures/runs                         # C
```

`run_label` only names the output files; the planner never reads the layout name.

**Readiness:** `readiness_demo` PASS on all 7 checks (clock, raw map, start/goal, fresh pose,
contact monitoring, map/base TF, go-to helper). `read_map.py`: `map`, 320×240, 0.025 m,
origin (0, 0), 0 unknown cells. `move_demo.py`: PASS outward movement and return.

## 2. Configuration space

Planning radius 0.25 m + 0.05 m margin = **0.30 m**; the footprint is a disc, so C = (x, y).

* Every raw cell that is not exactly 0 is an obstacle (unknown cells and the boundary included).
* A C-space cell is occupied if **any point of it** is within 0.30 m of **any point of** an occupied
  raw cell (square-to-square distance, so cell area is accounted for). Implemented as a
  `binary_dilation` with that kernel; cells beyond the map edge count as occupied.
* A continuous configuration is free iff its cell is free. This can only close gaps, never open one.

A gap between two pillars (r = 0.40 m) stays open only if the centre distance is > 2·(0.40 + 0.30)
= 1.40 m.

| Room | Gap (centre distance) | Physical gap | C-space |
|---|---|---|---|
| all | pillar ↔ wall | 0.05 m | closed |
| wide | three gaps per column (1.70 m) | 0.90 m | open, 0.25–0.28 m |
| mixed, x = 3 | 1.15 m and 1.25 m gaps | 0.35–0.45 m | closed (narrower than the robot itself) |
| mixed, x = 3 | **2.85 ↔ 4.40 (1.55 m)** | 0.75 m | **open, 0.125 m at y ≈ 3.6** |
| mixed, x = 5 | 1.15 m and 1.25 m gaps | 0.35–0.45 m | closed |
| mixed, x = 5 | **1.60 ↔ 3.15 (1.55 m)** | 0.75 m | **open, 0.10 m at y ≈ 2.4** |
| blocked | all gaps (1.02 m) | 0.22 m | closed |

The open mixed gaps would be 0.15 m wide in exact geometry; the conservative discretisation
narrows them to 0.10–0.125 m. Since the two open gaps are at different heights, every mixed route
must change direction.

![physical vs configuration space](figures/offline/cspace_comparison.png)

*Top: physical maps. Bottom: C-space for r = 0.30 m.*

## 3. Edge checking

An edge is accepted only if **every grid cell the segment passes through** is inside the map and
free in C-space. The cells come from an exact grid traversal (Amanatides & Woo). When a segment
crosses exactly through a cell corner, both neighbouring cells are also checked. So the check is
exact for the grid and has no step size that could skip a thin obstacle.

## 4. PRM and A*

| Parameter | Value |
|---|---|
| seeds | 0, 1, 2 (`numpy.random.default_rng(seed)`) |
| samples | 600 initially, +600 per retry, ≤ 4 retries → **≤ 3000** (roadmap kept between rounds) |
| sampler | 70 % uniform + 30 % bridge test (σ = 0.25 m) |
| neighbours | k = 15 nearest, edges ≤ 1.5 m |
| start/goal | connected to their 15 nearest nodes with the same edge check |
| rejection sampling | ≤ 50 attempts per requested sample |

**Bridge test:** two points in collision whose midpoint is free; the midpoint usually lies in a
narrow passage. On mixed with uniform sampling only (same budget), an offline sweep of 50 seeds
solved 36 % in the first round and failed once; with 30 % bridge samples all 50 solved in the first
round.

**A\*:** cost = Euclidean edge length, heuristic = Euclidean distance to goal (admissible and
consistent, so the result is the shortest path on the roadmap). A greedy shortcut step then removes
waypoints wherever a direct edge passes the same full-length check. The helper turns in place and
drives straight, so the robot follows exactly the checked segments.

## 5. Execution, edge cases and failure handling

Timer-driven state machine (no blocking callback):
`WAIT_INPUTS → PLAN → NO_PATH`, or `PLAN → WAIT_HELPER → EXECUTING → COMPLETED / FAILED`.
Statuses: `planning`, `path_found`, `executing`, `completed`, `no_path_found`, `failed`. All
student outputs and input subscriptions use reliable/transient-local QoS; `use_sim_time` is on.

| Situation | Behaviour |
|---|---|
| Map republished every second | plan once, from the first map |
| No roadmap path within budget | `no_path_found`, no `go_to` ever sent, node keeps spinning |
| Start or goal inside C-space obstacle | `failed` with reason, no motion |
| Robot > 0.15 m from the supplied start (world not restarted) | `failed`, no motion |
| go-to server unavailable for 30 s | `failed` |
| A `go_to` fails (contact, timeout, rejected) | cancel, `failed`, no further waypoints |
| Unexpected exception | cancel, `failed` |
| Ctrl+C | `robot.cancel()`, short spin so the cancel is sent |
| Unknown map cells / segment leaves map | treated as occupied / edge rejected |

Waypoints are sent one at a time; the next is requested only after `success == True`.

## 6. Results

Settings as in Section 4. Planning time = sampling + roadmap + connection + A*. Waypoints include
start and goal.

| Room | Seed | Rounds | Nodes | Edges | Planning (ms) | A* length (m) | Executed (m) | Waypoints | Outcome (observer) |
|---|---|---|---|---|---|---|---|---|---|
| wide | 0 | 1 | 600 | 5068 | 952 | 6.029 | 6.000 | 2 | PASS, error 0.0186 m |
| wide | 1 | 1 | 600 | 5094 | 1590 | 6.147 | 6.000 | 2 | PASS, error 0.0190 m |
| wide | 2 | 1 | 600 | 5093 | 1210 | 6.145 | 6.000 | 2 | PASS, error 0.0185 m |
| mixed | 0 | 1 | 600 | 5126 | 886 | 6.892 | 6.637 | 8 | PASS, error 0.0195 m |
| mixed | 1 | 1 | 600 | 4988 | 937 | 6.728 | 6.671 | 7 | PASS, error 0.0189 m |
| mixed | 2 | 1 | 600 | 5085 | 831 | 6.733 | 6.616 | 6 | PASS, error 0.0189 m |
| blocked | 0 | 5 | 3000 | 35903 | 5836 | — | — | — | PASS: `no_path_found`, no movement |

Every pass also reports "stopped 2 simulated seconds; contact stream clear". No retry was needed
in the solvable rooms. In wide, the shortcut reduces the A* path to the straight line along y = 3
(one `go_to`). In mixed, the route goes up through (3, ~3.6) and down through (5, ~2.4).

| | seed 0 | seed 1 | seed 2 |
|---|---|---|---|
| wide | ![](figures/runs/wide_seed0.png) | ![](figures/runs/wide_seed1.png) | ![](figures/runs/wide_seed2.png) |
| mixed | ![](figures/runs/mixed_seed0.png) | ![](figures/runs/mixed_seed1.png) | ![](figures/runs/mixed_seed2.png) |
| blocked | ![](figures/runs/blocked_seed0.png) | | |

Figures: physical obstacles (dark), C-space obstacles (light), samples and accepted edges,
start/goal, A* path (dashed) and executed waypoints (red). Blocked shows the roadmap with no route.

## 7. Blocked room and sampling limitations

In blocked the planner used its whole budget (5 rounds, 3000 nodes, 5.8 s), reported
`no_path_found`, and the robot never moved. The roadmap forms two clusters, one on each side of the
pillar wall.

A finite roadmap with no route does **not** prove that no path exists: a narrow passage can be
missed. Mixed shows this risk: its open gaps are only 0.10–0.125 m wide, and uniform sampling alone
once failed within the budget (Section 4), even though a route exists. We separate the two cases
outside the PRM:

* **Geometry:** the blocked gaps are 0.22 m, narrower than even the bare 0.50 m robot.
* **Grid diagnostic:** after planning, the node checks whether start and goal lie in the same
  connected free region of the C-space grid. In blocked they do not, and the log says "C-space grid
  is disconnected". If the PRM failed while the grid *was* connected, the log would say "sampling
  budget may be too small", meaning more (or more bridge) samples should be tried. This check is
  only reported; it never decides whether the robot drives.
