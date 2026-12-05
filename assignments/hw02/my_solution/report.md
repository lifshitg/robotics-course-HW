# Code Commentary
## Structure
We opted to split the code into 4 files:
- `cspace.py`: Constructs the configuration-space(cspace henceforth), and provides utility functions
  related to transalting from world coordinates to grid coordinates, and the other way around.
- `prm.py`: Gets a configuration space, and constructs a PRM, inspired by the demo in tirgul 4.
- `astar.py`: gets a PRM and the two nodes, and attempts to construct a path.
- `planner.py`: Communicates with ROS, and uses each of the previously specified paths to move the robot.

## Configuration space
This part is implemented as a class, namely so that we could store the map metadata.

The `world_to_grid` function takes world coordinates and returns the grid indices for the cell.
Similarly, the `grid_to_world(_np)` function takes grid indices and returns the coordinates of the center
of the cell.

The `make_cspace` function takes an OccupancyGrid and returns a cspace represented by a numpy array.

Converting map.data to numpy turned out to be painless, easily handled by np.array + np.reshape.
Next up, we set the boundries to 100.

Applying the margin is a bit cumbersome, we use np.ogrid to mark all cells within the radius of an occupied cell,
we apply a binary_dilation to get a boolean map, which we finally convert to the output

The `path_free` and `point_free` functions are for the PRM, checking whether a line/point is occupied respectively.

Finally, we have a `to_occupancy_grid` function for making a cspace we can publish

## PRM
As mentioned above, we based the PRM on the tirgul 4.

The connect function is mostly the same.
We reimplemented `nearest`, using `np.argpartition` as a major optimization.

We also added a `get_edges`, which is meant to be used by the planner for the diagrams.

Finally, notice that we removed the attempts and the seconds fields, mostly
because we moved them to the planner.


## A*
The `plan_path_astar` function connects the `start` and `goal` poses to the PRM and finds the shortest path on the resulting graph.

First, we validate that both `start` and `goal` are collision-free using `cspace.point_free`. If either is occupied, we return `(None, 0.0)` immediately.

Next, we make a shallow copy of the roadmap's adjacency list so we don't mutate the original PRM, and append `start` and `goal` as temporary nodes. Both are connected to their `k` nearest roadmap nodes whose connecting segment passes `cspace.path_free`. We also check for a direct collision-free edge between `start` and `goal`.

For the search itself, we use Python's `heapq` as a min-heap ordered by $f(n) = g(n) + h(n)$, where $g(n)$ is the accumulated Euclidean edge cost and $h(n)$ is the straight-line Euclidean distance to `goal`. Because the Euclidean heuristic is admissible, A* is guaranteed to return the shortest path on the roadmap. Since `heapq` has no `decrease_key` operation, we keep a `closed` set to skip stale entries when a node is popped more than once. Once `goal` is popped, we reconstruct the waypoint list via `came_from` and return `(path, total_length)`.

## The planner
`PlannerNode` (in `planner_node.py`) ties the pipeline together and handles all ROS 2 communication with `use_sim_time=True`.

All subscriptions (`/map`, `/hw02/start`, `/hw02/goal`) and publishers (`/hw02/cspace`, `/hw02/roadmap`, `/hw02/planned_path`, `/hw02/planner_status`) use `RELIABLE` + `TRANSIENT_LOCAL` QoS. This is essential so late-joining nodes (including our planner and RViz) still receive latched messages that were published once at startup.

Once all three inputs arrive, the node publishes `planning`, builds the `CSpace`, and publishes `/hw02/cspace`. It then runs PRM + A* inside a finite retry loop (`max_retries = 3`), increasing the sample count by `+150` and shifting the seed on each retry. This gives narrow passages (like `mixed`) a better chance to connect while guaranteeing termination on unsolvable maps (like `blocked`).

After planning, the node publishes the roadmap (`MarkerArray` of points and line segments) and saves a matplotlib figure of the C-Space, roadmap, and path:
- **No path found:** Publishes `no_path_found`, keeps the robot stationary, spins for 3.5 simulated seconds so listeners receive the status, and exits cleanly.
- **Path found:** Publishes `/hw02/planned_path`, transitions status through `path_found` -> `executing`, and sends each waypoint in `path[1:]` sequentially via `RobotClient.go_to()`, waiting for each future to finish before sending the next. On completion, it publishes `completed` and waits 2.5 simulated seconds before shutting down. `KeyboardInterrupt` cancels any active motion cleanly.

# Running the code
From the repository root (`robotics-course-HW`), open two terminals.

**Terminal 1 - Launch the simulation (`wide`, `mixed`, or `blocked`):**
```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
ros2 launch hw02_sim simulation.launch.py layout:=wide rviz:=true
```

**Terminal 2 - Run the code from assignments/hw02/my_solution**
```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
python3 planner_node.py
```


