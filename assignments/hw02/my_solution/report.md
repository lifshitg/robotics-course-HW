# HW02 – Configuration Space, PRM and A*

## 1. Objective

The objective is to plan and execute a collision-free route for a circular mobile robot in a room containing obstacles. Our solution constructs a configuration space from the received occupancy grid, builds a Probabilistic Roadmap (PRM), searches the roadmap using A*, and executes the resulting waypoints using the provided ROS 2 movement helper.

## 2. Configuration Space

### Representation and motivation

The full planar pose of the robot is $(x,y,\theta)$. However, its footprint is contained in a circle of radius 0.25 m, and it can turn in place. Since the circular collision footprint is invariant to heading, we use the two-dimensional planning configuration $q=(x,y)$ and leave heading changes to the movement helper. This reduces the dimensionality of the planning problem without requiring a separate collision map for every orientation.

The planning radius is $r=0.25+0.05=0.30$ m, including the required safety margin. Instead of checking the entire robot footprint at every configuration, we inflate the obstacles and plan for the robot's center as a point. In the continuous geometric model, the forbidden configurations are the Minkowski sum of the obstacle set and a disk of radius $r$. The free configuration space is the complement of this inflated obstacle set within the room.

### Construction

The input occupancy grid has dimensions 320 × 240 and resolution $\Delta=0.025$ m/cell, representing an 8 × 6 m room. We preserve the grid dimensions and resolution in the configuration-space representation.

1. Convert the input grid into a Boolean free-space mask using `grid == 0`. Occupied and unknown cells are therefore both treated as obstacles.
2. Pad the mask with a one-cell occupied border so that the exterior of the map is also considered forbidden.
3. Apply the Euclidean Distance Transform (`scipy.ndimage.distance_transform_edt`) to compute the distance of each free cell to the nearest non-free cell. Remove the padding and multiply the distances by the map resolution to obtain distances in metres.
4. Mark cells with distance at most 0.30 m as forbidden. All remaining cells are candidates for PRM sampling.

The current implementation is:

```python
RADIUS = 0.30
free = grid == 0
padded = np.pad(free, 1, constant_values=False)
distances = distance_transform_edt(padded)[1:-1, 1:-1] * resolution
return distances <= RADIUS
```

The threshold corresponds to 12 grid cells. Euclidean distance is appropriate because the robot footprint is circular; unlike a square inflation kernel, it reflects clearance in all directions.

This inflation is a grid-based approximation: the EDT measures distances between cell centers rather than exact distances between cell areas. A stricter conservative variant could add a discretization allowance (up to $\sqrt{2}\Delta$ when accounting for both cell areas). The current implementation uses the nominal 0.30 m threshold without this additional allowance.

### Configuration-space visualizations

The following figures compare the original occupancy map (left) with the inflated configuration space (right). Black regions are forbidden, blue points are PRM samples, light-gray lines are roadmap edges, green marks the start, orange marks the goal, and red denotes the A* route when available.

#### Wide layout (seed 0)

![Wide layout – seed 0](student_solution/figures/seeds/wide_seed_0.png)

Obstacle inflation reduces the width of the available passages; the wide layout is designed to retain a connected route.

#### Mixed layout (seed 0)

![Mixed layout – seed 0](student_solution/figures/seeds/mixed_seed_0.png)

The mixed layout illustrates why planning on the original map is insufficient: some gaps visible between physical obstacles are too narrow for the robot, while wider passages remain candidates for navigation.

#### Blocked layout (seed 0)

![Blocked layout – seed 0](student_solution/figures/seeds/blocked_seed_0.png)

The blocked layout is designed so that inflation closes the passage between start and goal. The planner must report a bounded no-path result rather than execute a partial route.

Additional saved figures: [Wide seed 1](student_solution/figures/seeds/wide_seed_1.png), [Wide seed 2](student_solution/figures/seeds/wide_seed_2.png), [Mixed seed 1](student_solution/figures/seeds/mixed_seed_1.png), [Mixed seed 2](student_solution/figures/seeds/mixed_seed_2.png), [Blocked seed 1](student_solution/figures/seeds/blocked_seed_1.png), [Blocked seed 2](student_solution/figures/seeds/blocked_seed_2.png).

## 3. Probabilistic Roadmap and A*

We uniformly sample free grid cells without replacement using NumPy's seeded random generator. The supplied start and goal are converted to grid indices, validated, and inserted as vertices 0 and 1. For each vertex, candidate neighbors are considered in increasing Euclidean distance order, until ten collision-free connections have been accepted or candidates are exhausted. Edges are undirected; incoming connections can increase a vertex's final degree beyond ten.

For collision checking, each segment is sampled using `ceil(2 * distance) + 1` points, where distance is measured in grid cells. Each interpolated point is rounded to a grid index and rejected if outside the map or in forbidden configuration space. The spacing is at most half a grid cell (0.0125 m). This is a discrete approximation and may miss a cell touched only at a corner; exact grid traversal would provide stricter coverage.

A depth-first search checks roadmap connectivity. The planner allows at most three attempts, using 300, 400 and 500 random samples (plus start and goal), with seeds incremented on each retry. If all attempts fail, the last graph is returned to A* and visualized. The initial seed defaults to 1 and is configurable through a ROS parameter.

A* uses Euclidean edge lengths and the Euclidean distance to the goal as its heuristic. Both are computed in grid units; multiplying by the resolution converts lengths to metres. The heuristic is consistent by the triangle inequality. A* returns a shortest path on the constructed roadmap, not necessarily a globally shortest path in the continuous room. Failure to find a route in a finite PRM does not, in general, prove that no physical route exists.

## 4. ROS 2 integration and execution

The planner waits for the map, start and goal, fresh localization and collision monitoring, and the movement helper. It publishes the inflated grid, roadmap, ordered path and planner status on `/hw02/cspace`, `/hw02/roadmap`, `/hw02/planned_path` and `/hw02/planner_status`, respectively, using the provided reliable/transient-local map QoS.

Each selected grid vertex is converted to its cell center in world coordinates, including the map origin. Waypoints are sent sequentially through `RobotClient.go_to(x, y)`. The executor continues spinning while awaiting the asynchronous result. The next waypoint is requested only after successful completion, with no detected collision, fresh pose and measured position within 0.05 m of the waypoint. On failure the sequence stops; pending movement is cancelled during cleanup.

If A* returns no path, the node publishes `no_path_found`, sends no movement requests and remains alive for at least three simulated seconds. The planned-path topic is used for visualization only.

## 5. Build and run

Dependencies declared in `student_solution/package.xml`: `rclpy`, `std_msgs`, `geometry_msgs`, `nav_msgs`, `visualization_msgs`, `hw02_interfaces`, `hw02_sim`, NumPy, SciPy and Matplotlib. The package uses `ament_python`.

Build the environment and solution - In each new terminal, source ROS 2, the environment and solution overlays:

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

Unit tests (function verification) - Run once the unit tests to verify coordinate transformations, C-space inflation, edge collision checking, and A* graph search:

```bash
pytest -v assignments/hw02/my_solution/student_solution/test/test_planner.py
```

Simulation - Launch a fresh simulation for each layout and seed:

```bash
ros2 launch hw02_sim simulation.launch.py layout:=wide
```

Solution - Run the readiness check and start the public observer according to `../tests/README.md` before running the planner:

```bash
ros2 run hw02_sim readiness_demo
ros2 run student_solution planner_node --ros-args -p seed:=0
```


The repository contains figures and measured execution logs for all three layouts (wide, mixed, and blocked) across seeds 0, 1, and 2. The table below summarizes the recorded planning times, retry counts, graph statistics, path lengths, and execution outcomes.

## 6. Evaluation records

All runs were executed with an initial sampling budget of $N = 300$ free configurations, $k = 10$ nearest neighbors, and up to $3$ retries (adding $+100$ samples per retry).

| Layout | Seed | Attempts | Planning Time (s) | Nodes | Edges | Path length (m) | Execution / observer result |
|---|---:|---:|---:|---:|---:|---:|---|
| Wide | 0 | 1 | 1.07 | 302 | 1814 | 7.45 | Success |
| Wide | 1 | 1 | 1.06 | 302 | 1812 | 6.14 | Success |
| Wide | 2 | 1 | 1.07 | 302 | 1765 | 6.07 | Success |
| Mixed | 0 | 1 | 0.91 | 302 | 1774 | 6.87 | Success |
| Mixed | 1 |1 | 0.89 | 302 | 1764 | 6.81 | Success |
| Mixed | 2 | 1 | 0.99 | 302 | 1776 | 6.78 | Success |
| Blocked | 0 | 3 | N/A | 502 | 2959 | N/A | Failure |
| Blocked | 1 | 3 | N/A | 502 | 2919 | N/A | Failure |
| Blocked | 2 | 3 | N/A | 502 | 2927 | N/A | Failure |

### Readiness & Verification Summary
Prior to each of the 9 evaluation runs (wide, mixed, and blocked across seeds 0, 1, and 2), `ros2 run hw02_sim readiness_demo` confirmed PASS across all simulation interfaces:

```text
PASS: advancing clock
PASS: raw map
PASS: start/goal
PASS: fresh robot pose
PASS: live contact monitoring
PASS: map/base TF
PASS: go-to helper