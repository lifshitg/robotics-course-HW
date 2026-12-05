# Environment Setup

## Create Package

```bash
ros2 pkg create --build-type ament_python route_planner --dependencies rclpy nav_msgs geometry_msgs visualization_msgs std_msgs tf2_ros hw02_interfaces
```

The depndencies are: `rclpy`, `nav_msgs`, `geometry_msgs`, `std_msgs`, `visualization_msgs`, `tf2_ros` , `numpy`, `scipy`

## Build The Package Line

run at `my_solution`

```bash
colcon build --symlink-install
source install/setup.bash
```

## Readiness Results

```bash
tsn0w@tsn0w:~/Documents/robotics/robotics-course-HW$ python3 -m pytest -q assignments/hw02/tests/test_environment.py
.........                                                                                                                                                                        [100%]
9 passed in 0.15s

tsn0w@tsn0w:~/Documents/robotics/robotics-course-HW$ ROS_DOMAIN_ID=84 python3 -m pytest -q assignments/hw02/tests/test_motion.py
............                                                                                                                                                                     [100%]
12 passed in 13.06s

tsn0w@tsn0w:~/Documents/robotics/robotics-course-HW$ ros2 run hw02_sim readiness_demo
PASS: advancing clock
PASS: raw map
PASS: start/goal
PASS: fresh robot pose
PASS: live contact monitoring
PASS: map/base TF
PASS: go-to helper

tsn0w@tsn0w:~/Documents/robotics/robotics-course-HW$ python3 assignments/hw02/my_solution/read_map.py
Frame=map; size=320x240; resolution=0.025 m
Origin=(0.0, 0.0); occupied=8000; unknown=0
PASS: map received and saved to /home/tsn0w/Documents/robotics/robotics-course-HW/build/hw02/demo_map

tsn0w@tsn0w:~/Documents/robotics/robotics-course-HW$ python3 assignments/hw02/my_solution/move_demo.py
PASS: fresh localization and helper
PASS: outward movement
PASS: return to start

```

## Run The Solution

To run the `route_planner`  with default values run:

```bash
ros2 run route_planner route_planner_node
```

To debug, we can use the default debug log level feature ros2 already provide using the following command line:

```bash
ros2 run route_planner route_planner_node --ros-args --log-level route_planner:=debug
```

For convenient, I’ve added the few arguments to the command line:

- `layout:=<name>` - the layout used in the simulator, **used only for the destination folder name of the imaged saved during the run, c-space/route/…,** Values used are `mixed`, `wide`,  `blocked` . No default, if no supplied will not save images
- `seed:=<number>`  - the seed used in the simulation, also saved in the folder name (default to `0`)

A full command line can be:

```bash
ros2 run route_planner route_planner_node --ros-args --log-level route_planner:=debug -p layout:=mixed -p seed:=2
```

# Building Configuration Space

To build our configuration space we first analyze the map we received (`OccupancyGrid`),  which values are 0 if free.  Since the robot is of radius of 0.25m and we were asked to have a safety margin of 0.05m, we will mark a configuration as valid only if the center of the robot is more than 0.3m from it.To do so, we first need to map robot + safety radius into number of cells, this is done by dividing the 0.3m by the camera resolution.

```python
radius_cells = int(np.ceil((ROBOT_RADIUS + ROBOT_SAFETY_MARGIN) / res))
```

this number means what is the radius of the robot in terms of cells in the `Grid`,  than we will calculate for each “free” slot in the map, what is its distance from its closest occupied slot using the function  `scipy.ndimage.distance_transform_edt`  on the `Grid` with the free positions (`raw_grid == 0` ), to create an occupied binary mask we will take only slots which has smaller values than `radius_cells` (meaning the robot can be there)

```python
Occupied_binary = scipy.ndimage.distance_transform_edt(free_mask) < radius_cells
```

Note that we also need save space from the walls (image borders so we do:

```python
Occupied_binary[:radius_cells, :]  = True
Occupied_binary[-radius_cells:, :] = True
Occupied_binary[:, :radius_cells]  = True
Occupied_binary[:, -radius_cells:] = True
```

Than we just used this binary to fill up 0 where free and 100 where occupied using:

```python
cspace = np.where(Occupied_binary, 100, 0).astype(np.int8)
```

After building the configuration space, we publish our configuration space on `/hw02/cspace`

# Building Roadmap & Finding Path Using A*

Now, we first publish our status to be `'planning'` on `/hw02/planner_status`

## Sampling Policy & Retries

To build a `Roadmap`, we first need to sample points on the space. At start we try to sample `200`  points in the space (with `10000` max attempts), we do this by sample a random point in the same using:

```python
width_m = info.width * info.resolution
height_m = info.height * info.resolution
rx = np.random.uniform(0.0, width_m)
ry = np.random.uniform(0.0, height_m)
```

Once have a candidate `(rx, ry)`, we check if this point (which is in meters) is free for the robot using the `_is_point_free` function, which convert the point from meters to coordinates in the cspace (using the resolution and the function `_world_to_grid_`) and validate that the point relays in the cspace.

```python
    def _is_point_free(self, x, y):
        height, width = self.cspace_grid.shape
        row, col = self._world_to_grid(x, y)
        
        if 0 <= row < height and 0 <= col < width:
            return self.cspace_grid[row, col] == 0
        return False
```

If we failed to sample enough points (or to find a plan which will be discussed later). The policy I decided is to try again but with more `samples`  required, on each fail we will at `100`, so first would be `200` , if fail than we try `300` , and so on, for 5 retries.

## Building The Roadmap

Once, we have enough samples, we build the roadmap, for that we can take a look at the `RoadMap` class, which takes the samples (from before), and function that validate if the edge is free and robot can move through it and number of neighbors (default to `10`). To validate the that a edge is “free”, we use this function of the `RoutePlannerNode`:

```python
    def _is_edge_free(self, p1, p2):
        dist = np.hypot(p2[0] - p1[0], p2[1] - p1[1])
        if dist == 0:
            return self._is_point_free(p1[0], p1[1])

        step_size = self.raw_map.info.resolution / 4.0
        num_steps = int(np.ceil(dist / step_size))
        xs = np.linspace(p1[0], p2[0], num_steps)
        ys = np.linspace(p1[1], p2[1], num_steps)

        return all(self._is_point_free(x, y) for x, y in zip(xs, ys))
```

Which basically, draw a line between those two points, fill it with points with a long the way with step size of quarter of the resolution (to be sure we are not skipping so points on the edges) and validate that each waypoint is indeed free for the robot to move.

At this point, we publish our roadmap at `/hw02/roadmap` .

## Finding The Path Using A*

Before performing path search, the start and goal configurations are integrated into the graph. The `Roadmap` class uses two unique fields, `start_idx` and `goal_idx`, to reference these locations. These indices are used both for rendering visual debug maps (highlighting start and goal nodes with distinct colors) and for initializing the A* search sequence. After adding the `start_idx` and `goal_idx` we publish again the roadmap  at `/hw02/roadmap` now with the 2 additional nodes.

To maintain high computational efficiency during node expansion, the algorithm uses `heapq` module. Maintaining the open set as a binary min-heap ensures that insertion (`heappush`) and extraction of the minimum node (`heappop`) execute in `O(log N)` time, compared to `O(N)` for an unsorted list or set.

The search evaluates candidate nodes using the cost function `f(n) = g(n) + h(n)`, where `g(n)` represents the exact accumulated Euclidean path length from `start_idx` to the current node `n`, and `h(n)` provides an admissible heuristic given by the straight-line Euclidean distance from `n` to `goal_idx`. For every neighbor of the active node, candidate paths are evaluated; if a newly discovered path yields a smaller `g(n)` than previously recorded, the neighbor's score is updated and pushed onto the heap. The loop iteratively pops the element with the lowest `f(n)` score until `goal_idx` is dequeued, guaranteeing optimal shortest-path retrieval across the roadmap. Note that we save for each vertex who is father to be able craft the full path once finding the `goal_idx` .

Once found, the route is published at `/hw02/planned_path` and updating the status to `'path_found'` on `/hw02/planner_status` 
if path not found we publish `no_path_found`

# Traveling to Goal Based on Found Path

Once we have a path, a set of waypoints between `start` and `goal`, we can start executing step by step. We publish and update our state to `executing` at `/hw02/planner_status`  and start a timer that ticks every `0.1s` which try execute waypoint by waypoint if not already moving, we do not block, we add a class field called  `is_moving`  which indicate if we are currently on a run and should wait before trigger a new `go_to` command, we do this by adding a callback on the future that when done, if succeed, increase the current index and mark the `is_moving` to `False` so next timer tick will be go to it. In case of failure we stop the timer and update the state to be `'failed'` , otherwise, if completed all waypoints and reached the `goal` we update the status to be `'completed'`  (and clearing the timer)

# Planner Results

the `Check Navigation Result` column is the output of the test command line:

```bash
ros2 run hw02_sim check_navigation --layout <layout> --timeout 300
```

## Wide Layout

| Seed | Nodes | Edges | Path Length (m) | Path Waypoints | Planning Time (s) | Retries | Outcome | Check Navigation Result |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **0** | 200 + 2 | 1158 | 7.6702 | 12 | 0.4837 | 0 | path found | PASS: wide; goal error=0.0188 m; stopped 2 simulated seconds; contact stream clear |
| **1** | 200 + 2 | 1172 | 6.1987 | 10 | 0.4773 | 0 | path found | PASS: wide; goal error=0.0191 m; stopped 2 simulated seconds; contact stream clear |
| **2** | 200 + 2 | 1162 | 6.2715 | 10 | 0.4932 | 0 | path found | PASS: wide; goal error=0.0186 m; stopped 2 simulated seconds; contact stream clear |

### Seed = 0 Figures

![Configuration Space](figures/wide/seed_0/cspace_map.png)

![RoadMap with start & goal](figures/wide/seed_0/roadmap_202_points.png)

![Planned Path](figures/wide/seed_0/planned_path.png)

### Seed = 1 Figures

![Configuration Space](figures/wide/seed_1/cspace_map.png)

![RoadMap with start & goal](figures/wide/seed_1/roadmap_202_points.png)

![Planned Path](figures/wide/seed_1/planned_path.png)

### Seed = 2 Figures

![Configuration Space](figures/wide/seed_2/cspace_map.png)

![RoadMap with start & goal](figures/wide/seed_2/roadmap_202_points.png)

![Planned Path](figures/wide/seed_2/planned_path.png)

### Mixed Layout

| Seed | Nodes | Edges | Path Length (m) | Path Waypoints | Planning Time (s) | Retries | Outcome | Check Navigation Result |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **0** | 200 + 2 | 1168 | 7.0074 | 12 | 0.4615 | 0 | path found | PASS: mixed; goal error=0.0193 m; stopped 2 simulated seconds; contact stream clear |
| **1** | 300 + 2 | 1772 | 7.0095 | 12 | 0.9936 | 1 | path found | PASS: mixed; goal error=0.0196 m; stopped 2 simulated seconds; contact stream clear |
| **2** | 500 + 2 | 2886 | 6.9230 | 19 | 2.4192 | 3 | path found | PASS: mixed; goal error=0.0192 m; stopped 2 simulated seconds; contact stream clear |

To see figures of retries without path go to folder `figures/mixed/seed_*/roadmap_*_points.png` , the number of points is 200 for the first try (and 202 after adding the start and goal points), 300 is the second try and so on… 

### Seed = 0 Figures

![Configuration Space](figures/mixed/seed_0/cspace_map.png)

![RoadMap with start & goal](figures/mixed/seed_0/roadmap_202_points.png)

![Planned Path](figures/mixed/seed_0/planned_path.png)

### Seed = 1 Figures

![Configuration Space](figures/mixed/seed_1/cspace_map.png)

![RoadMap with start & goal](figures/mixed/seed_1/roadmap_302_points.png)

![Planned Path](figures/mixed/seed_1/planned_path.png)

### Seed = 2 Figures

![Configuration Space](figures/mixed/seed_2/cspace_map.png)

![RoadMap with start & goal](figures/mixed/seed_2/roadmap_502_points.png)

![Planned Path](figures/mixed/seed_2/planned_path.png)

### Blocked Layout

| Seed | Status | Planning Time (s) | Retries | Outcome | Check Navigation Result |
| --- | --- | --- | --- | --- | --- |
| 0 | `no_path_found` | 3.4061 | 5 |  robot remain in place | PASS: blocked; no path reported, no movement; stopped 2 simulated seconds; contact stream clear |
| 1 | `no_path_found` | 3.6024 | 5 |  robot remain in place | PASS: blocked; no path reported, no movement; stopped 2 simulated seconds; contact stream clear |
| 2 | `no_path_found` | 3.3962 | 5 |  robot remain in place | PASS: blocked; no path reported, no movement; stopped 2 simulated seconds; contact stream clear |

In the blocked layout, there is no possible way for the robot since the pillars are too close, hence the configuration space is mainly blocked, for all so i’ll show only 1 roadmap of the last retry with seed 0, but the rest of the figures can be found at: `figures/blocked/seed*/*`

![Configuration Space](figures/blocked/seed_0/cspace_map.png)

![RoadMap with start & goal](figures/blocked/seed_0/roadmap_602_points.png)
