# HW02 Navigation with Configuration Space, PRM and A*

The ROS 2 package `hw02_planner` plans and executes routes for the circular robot in the supplied Gazebo rooms. The navigation observer passed all six runs in `wide` and `mixed` for seeds 0, 1, and 2. In `blocked`, the planner exhausted its sampling budget and the robot remained stationary.

## Build and run

The tests ran on Ubuntu 24.04 LTS with ROS 2 Jazzy and Gazebo Harmonic, first on ARM64 in a VM and, for the final runs in the results table, on x86-64. The package manifest declares `rclpy`, `nav_msgs`, `geometry_msgs`, `visualization_msgs`, `std_msgs`, `hw02_sim` and `hw02_interfaces`, plus the runtime dependencies `python3-numpy` and `python3-scipy`. Matplotlib was used for the report figures. The shared simulator dependencies are listed in the [course environment guide](https://github.com/lifshitg/robotics-course-HW/blob/main/assignments/hw02/environment/README.md).

Build from the repository root.

```bash
source /opt/ros/jazzy/setup.bash
(cd assignments/hw02/environment && colcon build --symlink-install --base-paths src --executor sequential)
source assignments/hw02/environment/install/setup.bash
(cd assignments/hw02/my_solution && colcon build --symlink-install --base-paths hw02_planner --executor sequential)
source assignments/hw02/my_solution/install/setup.bash
```

In each new terminal, work from the repository root and source the same overlays.

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
source assignments/hw02/my_solution/install/setup.bash
```

We used separate ROS domains and Gazebo partitions for concurrent test runs. For a demo in a shared environment, give all three terminals for that run the same `ROS_DOMAIN_ID` and `GZ_PARTITION`.

In terminal A, start a fresh simulation for each layout and seed.

```bash
ros2 launch hw02_sim simulation.launch.py layout:=wide gui:=false
```

Use `layout:=mixed` or `layout:=blocked` for the other layouts. Add `rviz:=true` to inspect the topics in RViz. The supplied RViz config has a display for `/hw02/cspace` that can be enabled in the Displays panel.

In terminal B, start the independent observer before the planner. Set `--layout` to match terminal A.

```bash
ros2 run hw02_sim check_navigation --layout wide --timeout 300
```

In terminal C, run the planner with the desired seed. The `execute` parameter defaults to `true`. Set `-p execute:=false` for a planning preview without movement. Shortcutting is on by default; `-p shortcut:=false` drives the raw A* waypoints instead.

```bash
ros2 run hw02_planner planner_node --ros-args -p seed:=0
```

## Readiness and verification

`demo_nodes_cpp talker` and `demo_nodes_py listener` exchanged messages, and the three shared packages and `hw02_planner` built successfully. In a fresh `wide` simulation, these supplied checks passed.

```bash
ros2 run hw02_sim readiness_demo
python3 assignments/hw02/my_solution/read_map.py
python3 assignments/hw02/my_solution/move_demo.py
```

| Check | Observed result |
|---|---|
| `readiness_demo` | Advancing clock, raw map, start and goal, fresh robot pose, live contact monitoring, map-to-base TF, and go-to helper all passed. |
| `read_map.py` | `map` frame, 320 × 240 cells, 0.025 m per cell, origin (0, 0), 8,000 occupied cells and 0 unknown cells. The script saved the raw grid and image. |
| `move_demo.py` | Fresh localization and helper discovery, the outward move, and return to start all passed. |
| `test_environment.py` | 9 public checks passed. |
| `test_motion.py` | 12 public helper and action-client checks passed in a separate ROS domain. |

We also checked cell-square distance, handling of unknown cells and boundaries, and row-major indexing against a direct calculation. The edge check agreed with an independent segment–cell intersection test in 12 targeted cases and 2,400 seeded segments in both directions. A* agreed with Dijkstra on 80 seeded test graphs and all nine course roadmaps, and the shortcut kept every leg free without lengthening a route. These checks are pytest tests in `hw02_planner/test/`; with the overlays sourced, `(cd assignments/hw02/my_solution/hw02_planner && python3 -m pytest -q test)` runs them with the ament linters. A separate Gazebo interruption check confirmed that SIGINT canceled an active go-to, stopped the robot and did not dispatch another waypoint.

## Planner design

**Configuration space.** The circular footprint makes the planning state `(x, y)`. We use 0.25 m for the physical radius plus a 0.05 m margin, giving a planning radius of 0.30 m. `OccupancyGrid.data` is reshaped as `(height, width)`, with column corresponding to x and row to y. Any nonzero raw cell, including an unknown cell, is occupied. The inflation kernel uses the minimum Euclidean distance between the full squares of two cells. It marks a candidate cell blocked when its square is within the radius of an occupied square. This conservative choice makes each free cell safe throughout its area. Exterior cells are occupied.

**Edge validation.** We convert world points to grid coordinates with the received origin and resolution. We test the endpoints and every crossing of a vertical or horizontal grid line. At a boundary or corner we test every incident cell. This catches edges that touch an obstacle between otherwise free endpoints.

**PRM and A*.** The first attempt samples up to 1,500 distinct free-cell centres with a seeded NumPy generator, and each retry doubles that budget. The received start and goal are inserted as vertices. A SciPy `cKDTree` supplies up to 30 nearest candidates per vertex. Each undirected edge must have length at most 1.0 m and pass the full edge check. It costs its Euclidean length. While tuning, we first tried 500 samples with 12 neighbour candidates per vertex. In `mixed` this left start and goal in separate roadmap components for seed 0. A re-check over seeds 0–19 connected 5 of 20 roadmaps with that setting, 7 with 500 samples and 30 candidates, 18 with 1,500 samples and 12 candidates, and all 20 with the chosen 1,500 samples and 30 candidates. The number of samples matters more than the number of candidates. A* uses accumulated edge cost plus Euclidean distance to the goal. The straight-line term is admissible, so A* finds a shortest route within the sampled graph.

**Shortcutting.** After A*, one pass from start to goal drops every waypoint whose last kept waypoint and next waypoint are joined by a free straight segment under the same full edge check. Every leg of the driven route is therefore collision-free, and the route is never longer than the A* route. The robot drives this route and `/hw02/planned_path` shows it. The pass costs one edge check per waypoint, under 1 ms here.

**Retries and execution.** A run builds at most three roadmaps with the initial seed and its next two consecutive seeds, using 1,500, 3,000 and 6,000 samples, so each retry draws a new and larger sample set. The planner stops searching on the first complete route. If the start or goal is not a free configuration, it publishes `no_path_found` without building a roadmap. It plans only on an unrotated map in the `map` frame. It publishes the configuration space, roadmap, path and status with reliable, transient-local QoS. The motion executor waits for fresh pose and contact data, simulation time and action-server discovery. It calls `RobotClient.go_to()` for each waypoint after the start, one at a time. The next request depends on success of the current request. A failure stops sequencing, and an interruption requests action cancellation. After `no_path_found` the node remains available and issues no motion requests.

## Navigation results

Every row succeeded on its first attempt, so the sample budget, neighbour count and edge limit were 1,500, 30 and 1.0 m. Planning time is wall-clock time for PRM, A* and shortcutting, accumulated over attempts. A* is the length of the A* route, Driven the length of the shortened route, and Legs the number of `go_to` calls. All rows are x86-64 runs of the final code. Nodes and edges describe the final roadmap, with each undirected edge counted once. The observer measured the robot pose and contact streams independently in Gazebo. All six successful runs stopped for at least two simulated seconds with no wall or pillar contact.

| Layout | Seed | Attempts | Retries | Planning (s) | Nodes | Edges | A* (m) | Driven (m) | Legs | Goal error (m) | Execution |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| wide | 0 | 1 | 0 | 0.904 | 1,502 | 25,209 | 6.021 | 6.000 | 1 | 0.0188 | Pass |
| wide | 1 | 1 | 0 | 0.868 | 1,502 | 25,160 | 6.023 | 6.000 | 1 | 0.0185 | Pass |
| wide | 2 | 1 | 0 | 0.862 | 1,502 | 25,255 | 6.020 | 6.000 | 1 | 0.0185 | Pass |
| mixed | 0 | 1 | 0 | 1.015 | 1,502 | 25,126 | 6.723 | 6.680 | 5 | 0.0186 | Pass |
| mixed | 1 | 1 | 0 | 0.889 | 1,502 | 25,060 | 6.657 | 6.635 | 7 | 0.0184 | Pass |
| mixed | 2 | 1 | 0 | 1.019 | 1,502 | 25,210 | 6.643 | 6.632 | 9 | 0.0189 | Pass |

The same six runs with `-p shortcut:=false` drive every A* waypoint on the same roadmaps. Driving time is wall-clock time from the first `go_to` to the completed route. All twelve runs passed the observer, with goal errors of 0.0184–0.0192 m.

| Layout | Seed | Legs, `shortcut:=false` | Driving (s), `false` | Legs, `shortcut:=true` | Driving (s), `true` |
|---|---:|---:|---:|---:|---:|
| wide | 0 | 16 | 68.0 | 1 | 32.2 |
| wide | 1 | 15 | 64.4 | 1 | 32.1 |
| wide | 2 | 15 | 64.3 | 1 | 32.1 |
| mixed | 0 | 18 | 80.3 | 5 | 48.5 |
| mixed | 1 | 18 | 78.9 | 7 | 52.7 |
| mixed | 2 | 18 | 79.0 | 9 | 57.1 |

Shortcutting halves the driving time in `wide` and cuts it by 28–40% in `mixed`, because the robot stops at the end of every leg. Planning time is the same within a millisecond.

In `blocked`, initial seed 0 produced three disconnected roadmaps for seeds 0, 1 and 2 with 1,500, 3,000 and 6,000 samples. The planner published `no_path_found` after 5.620 s. The final graph had 6,002 nodes and 98,725 edges. The public observer passed with no movement and no contact.

## Figures and passage analysis

The left panel shows the physical occupancy grid. The right panel shows physical obstacles, inflated clearance, samples, accepted edges, start and goal, and, where a route exists, the A* route (dashed) and the shortened route that the robot drives (solid). Both panels use the same `map` axes in metres. The figures use seed 0 for the solvable rooms and the final roadmap of the blocked run (seed 2, 6,000 samples).

![Wide layout with its physical map, configuration space, roadmap, A* route and driven route](figures/wide.png)

In `wide`, the interior raw gaps at the obstacle columns are about 0.85–0.88 m on the grid. The cross-sections retain roughly 0.20–0.23 m of free space after inflation. The A* route uses the central openings and stays close to the straight line between start and goal; after shortcutting the robot drives that straight line in one leg.

![Mixed layout with its physical map, configuration space, roadmap, A* route and driven route](figures/mixed.png)

In `mixed`, several raw gaps are about 0.33–0.43 m wide and close after inflation. The widest opening in the first column leaves about 0.075 m free at its centreline. The corresponding opening in the second column leaves about 0.050 m. They are at different heights, so the route changes direction between the columns.

![Blocked layout with its physical map and separated roadmap components](figures/blocked.png)

In `blocked`, the raw interior gaps around the central column are about 0.18–0.20 m. Inflation closes all of them and joins the column to the room boundaries. The final roadmap shows separate regions. More samples can help in a narrow free passage, as the `mixed` tuning check demonstrated. In the blocked layout, the continuous band of occupied configuration cells explains the disconnection seen in the bounded search.

## Reproduction notes

The reported navigation outcomes came from headless Gazebo runs. RViz was confirmed to subscribe to the roadmap and path in the VM. Its map layer logged a shader error, so the report figures were rendered directly from the grids and reproduced roadmaps. With the overlays sourced, `python3 assignments/hw02/my_solution/make_figures.py` rebuilds them from the course map generator, with the float32 map resolution that the node receives and the node's retry rule and shortcut. Our earlier ARM64 runs, before shortcutting, found the same A* routes, with edge counts that differed from the table by up to two. Restart the simulator and planner before each independent demo to reset the pose, time and latched contact state.
