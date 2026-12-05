# HW2 report: configuration space, Halton PRM and A*

**Group:** Yoav Levin, Ziv Zaltsman  
**Package:** `hw02_planner` (`assignments/hw02/my_solution/hw02_planner/`)

**Result:** the public observer passed in all 9 runs: `wide` and `mixed` with seeds 0, 1 and 2 reach the goal (error about 0.019 m, below the 0.10 m limit) without contact, and `blocked` (seeds 0, 1, 2) reports `no_path_found` and never moves.

## 1. Build and run


**Declared dependencies** (`package.xml`): `rclpy`, `hw02_sim`, `geometry_msgs`, `nav_msgs`, `std_msgs`, `visualization_msgs`, `python3-numpy`, `python3-scipy`. SciPy is used only for two numerical tools, `distance_transform_edt` (inflation) and `cKDTree` (nearest-neighbour lookup). The PRM construction, edge checking and A* are our own code.

**Build** (from the repository root, in every terminal source the same three lines):

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
colcon --log-base assignments/hw02/my_solution/log build --symlink-install \
  --base-paths assignments/hw02/my_solution \
  --build-base assignments/hw02/my_solution/build \
  --install-base assignments/hw02/my_solution/install
source assignments/hw02/my_solution/install/setup.bash
```

**Run one demonstration** (restart the simulation every time; start the observer before the planner):

```bash
# terminal A: simulation (layout:=wide | mixed | blocked)
ros2 launch hw02_sim simulation.launch.py layout:=mixed gui:=false
# terminal B: public observer
ros2 run hw02_sim check_navigation --layout mixed --timeout 300
# terminal C: planner (seed 0, 1 or 2)
ros2 run hw02_planner planner_node --ros-args -p seed:=0
```

Planner parameters (all have the defaults used below): `seed` 0, `samples` 1000, `k` 10, `max_edge_length` 2.0, `max_tries` 3, `shorten` true, `inflation_radius` 0.30.

**Readiness results.** Command, run with the simulation running:

```bash
ros2 run hw02_sim readiness_demo
```

Output (all seven checks pass):

```text
PASS: advancing clock
PASS: raw map
PASS: start/goal
PASS: fresh robot pose
PASS: live contact monitoring
PASS: map/base TF
PASS: go-to helper
```

## 2. Method

The planning configuration is `(x, y)`. The robot footprint is a circle, so its heading never changes collision and the helper handles turning. The planner uses only the received `/map`, `/hw02/start` and `/hw02/goal`.

| Stage | What is done |
|---|---|
| Configuration space | Cells that are not 0 (occupied or unknown) are obstacles. A distance transform gives every cell its distance to the nearest obstacle cell cente, and a cell is blocked if that distance is at most 0.30 m + half a cell diagonal (0.0177 m) = 0.3177 m. The map border cells are occupied, so walls are inflated too, and any point outside the map counts as a collision. |
| Sampling | **Randomised Halton sequence** (bases 2 and 3). The seed picks a random shift that is added modulo 1, so seeds 0, 1 and 2 give three different, reproducible point sets. Points are drawn only inside the room, 0.30 m from the walls. |
| Rejection | A sample is kept only if its cell is free in the inflated grid. |
| Roadmap edges | Every node tries its `k = 10` nearest neighbours (the `k` ROS parameter) using a KD-tree, up to `max_edge_length = 2.0` m (also a parameter). An edge is kept only if the whole segment is free: it is sampled every half cell (1.25 cm), both ends included, and any sample in an inflated or outside cell rejects the edge. |
| Start and goal | Each is added as a node and linked to the nearest nodes (up to 4k candidates tried, the first k collision-free ones kept). If the start or goal itself is inside inflated space, the planner reports `failed`. |
| Search | A* on the roadmap. Edge cost is the Euclidean length, the heuristic is the Euclidean distance to the goal. |
| Retry policy | Try 1 uses 1000 Halton samples; each retry doubles them (2000, then 4000), at most 3 tries. Halton points keep their values, so a retry only adds points. If no try finds a path, the result is `no_path_found` and no route is produced. |
| Executed route | The A* route is shortened by a greedy line-of-sight pass. **From each waypoint, jump to the farthest later waypoint whose straight segment passes the same whole-edge check.** This only removes waypoints, so fewer `RobotClient.go_to()` calls are needed. |
| Waypoints | `go_to(x, y)` is called for one waypoint at a time (the start is skipped). The node waits for success before the next call and stops after any failure. |

### Decisions along the way

#### Half a cell diagonal
Distances are measured between cell centers, but an occupied cell only says that the obstacle touches the cell, *possibly in a corner*, up to half a diagonal closer than the center. The extra 0.0177 m covers that. Figure 1 shows how one occupied cell grows into the blocked region, and figure 2 compares three candidate slack values.


![One occupied cell grows into the blocked region: the distance transform and the 0.3177 m rule.](figures/figure_1.png)

![Why the slack is half a diagonal: the geometry, the three candidate rules, and what each does to the open gap of `mixed`.](figures/figure_2.png)

#### Node behaviour
Map, start and goal are received with reliable, transient-local QoS, and `use_sim_time` is on. The node publishes `/hw02/cspace`, `/hw02/roadmap` (kept samples, rejected samples and accepted edges), `/hw02/planned_path` (empty when there is no route) and `/hw02/planner_status` (`planning`, `path_found`, `executing`, `completed`, `no_path_found`, `failed`). After `no_path_found` the node keeps spinning, so the robot stays stopped and the observer can verify it. On a failed waypoint the sequence stops and `failed` is published. If the helper is unavailable for 60 s the node reports `failed`, and Ctrl+C cancels a movement in progress.

## 3. Physical map versus configuration space

A gap between two pillars is free for the robot center only if it is wider than twice the blocking distance, 2 x 0.3177 = 0.635 m. The planning radius alone would need 0.60 m.

| Layout | Gaps between neighbouring pillars (free width) | In configuration space |
|---|---|---|
| `wide` | 0.90 m (three per pillar column) | all open |
| `mixed`, column x = 3 | 0.45, 0.35, **0.75**, 0.35 m | only the 0.75 m gap (y about 3.6) stays open |
| `mixed`, column x = 5 | 0.35, **0.75**, 0.35, 0.45 m | only the 0.75 m gap (y about 2.4) stays open |
| `blocked` | 0.22 m (five gaps) | all closed |


Figure 3 compares the physical map with configuration space and shows which gaps close.

![Physical map (free widths between pillars) next to configuration space (open and closed gaps) for the three layouts.](figures/figure_3.png)

## 4. Results with seeds 0, 1 and 2

Settings for all runs: first try 1000 Halton samples, doubled on each retry (at most 3 tries), k = 10, maximum edge length 2.0 m, inflation 0.30 m (+ half a cell diagonal). Planning time, nodes, edges, waypoints and the executed length are from the planner log of each run. The node counts, edge counts and waypoint counts agree exactly with the live runs. Nodes include the start and the goal. Execution time is wall-clock, from `executing` to `completed`.

| Layout | Seed | Tries | Samples (last try) | Planning time | Nodes | Edges | Edges rejected / tried | A* waypoints | A* length | Executed waypoints | Executed length | Execution time | Observer |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `wide` | 0 | 1 | 1000 | 0.09 s | 716 | 4030 | 15 / 4045 | 20 | 6.13 m | 2 | 6.00 m | 32.1 s | PASS, goal error 0.0195 m |
| `wide` | 1 | 1 | 1000 | 0.08 s | 717 | 3991 | 25 / 4016 | 20 | 6.11 m | 2 | 6.00 m | 32.3 s | PASS, goal error 0.0189 m |
| `wide` | 2 | 1 | 1000 | 0.08 s | 717 | 4010 | 22 / 4032 | 20 | 6.12 m | 2 | 6.00 m | 32.2 s | PASS, goal error 0.0186 m |
| `mixed` | 0 | 1 | 1000 | 0.09 s | 662 | 3710 | 24 / 3734 | 22 | 6.77 m | 6 | 6.69 m | 48.6 s | PASS, goal error 0.0191 m |
| `mixed` | 1 | 1 | 1000 | 0.08 s | 659 | 3669 | 40 / 3709 | 22 | 6.80 m | 7 | 6.74 m | 51.7 s | PASS, goal error 0.0194 m |
| `mixed` | 2 | 1 | 1000 | 0.08 s | 668 | 3719 | 31 / 3750 | 23 | 6.75 m | 8 | 6.64 m | 53.3 s | PASS, goal error 0.0192 m |


Figure 4 shows the samples, the roadmap and the A* route for the three layouts.

![Samples, roadmap and A* route for the three layouts (seed 0, first try with 1000 samples). Orange crosses are rejected samples; the blocked room has no route.](figures/figure_4.png)

Figures 5 to 10 show the configuration space, roadmap, A* route and executed route (dashed) for each run:

![wide, seed 0](figures/figure_5.png)
![wide, seed 1](figures/figure_6.png)
![wide, seed 2](figures/figure_7.png)
![mixed, seed 0](figures/figure_8.png)
![mixed, seed 1](figures/figure_9.png)
![mixed, seed 2](figures/figure_10.png)

## 5. The blocked room and sampling limitations

`blocked` ends with `no_path_found` within the finite budget, for all three seeds. The planner built three roadmaps with 1000, 2000 and 4000 samples, found no start-to-goal path in any of them, published `no_path_found`, and never called `go_to`. The observer passed on all three seeds!

| Seed | Try 1 (1000 samples) nodes / edges | Try 2 (2000) | Try 3 (4000) | Total planning time |
|---|---|---|---|---|
| 0 | 805 / 4466 | 1610 / 8837 | 3223 / 17674 | 0.58 s |
| 1 | 807 / 4475 | 1617 / 8859 | 3227 / 17717 | 0.58 s |
| 2 | 808 / 4468 | 1614 / 8859 | 3228 / 17682 | 0.59 s |

The roadmap is large and well connected on each side of the pillar column, but the two halves never join, because no edge can pass the closed gaps.

Figures 11 to 13 show the roadmap of each of the three tries and figure 14 the final result, with no route.

![blocked, seed 0, try 1 (1000 samples)](figures/figure_11.png)
![blocked, seed 0, try 2](figures/figure_12.png)
![blocked, seed 0, try 3](figures/figure_13.png)
![blocked, seed 0, final](figures/figure_14.png)

**Sampling limitation versus a closed room.** A finite roadmap without a route does not prove that the room is impossible. `blocked` is known to be closed (its gaps are 0.22 m, while the robot needs at least 0.60 m), so there `no_path_found` is the correct answer. The opposite case showed up during development on `mixed`, which is passable. With a stricter inflation rule, the narrowest free opening of the open 0.75 m gap shrank from 12.5 cm to 7.5 cm. Seed 0 then needed 2000 samples, and seed 1 found no path even with 4000 samples, although a route exists.

## 6. Demonstrations

> - [**Wide Run**](https://drive.google.com/file/d/1BnYXdTuIV3ik8JFL4JGh9vWVIdB3RU4v/view?usp=sharing)
> - [**Mixed Run**](https://drive.google.com/file/d/1sluIb3UXKrZ70NE-1uI4nECIItF2kD1O/view?usp=sharing)
> - [**Blocked Run**](https://drive.google.com/file/d/127iRjaRmsU5SFr9V5ufRq_-AxkGV0h7G/view?usp=sharing)

Each demonstration was run with a fresh simulation and the public observer started first. The observer results are in the table in section 4 and the `blocked` paragraph in section 5.
