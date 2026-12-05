# HW2 | Configuration Space, PRM and A*

**Overview.** Our ROS 2 Python planner builds a configuration space from the supplied occupancy grid, samples a PRM, searches the roadmap using A*, and executes a collision free waypoint route with RobotClient. Start, goal and map are received from ROS and there are no layout specific routes.

## Configuration space and collision checking

**Map and footprint.** The raw map is 320 × 240 cells at 0.025 meters per cell (8 x 6 m). Every cell in the map with values other than 0, including unknown cells, are considered occupied (blocked). A physical radius of 0.25 m plus a 0.05 m safety margin around the robot gives a 0.30 m planning radius. SciPy binary dilation inflates occupied cell areas in order to consider the robot as a dot. The map metadata is preserved in /hw02/cspace.

**Collision tests.** isFree() rejects nonfinite, out of bounds and occupied configuration space points. For each candidate edge, is_edge_free() tests its endpoints and every cell crossed by the segment. Thus a valid roadmap edge cannot touch an inflated obstacle or exit the map.

**Physical map versus configuration space.** Inflating pillars and walls closes gaps that are too narrow for the robot while preserving suitably wide corridors. In the original map it may be hard to judge whether or not the robot fits through the gaps of the pillars, while the configuration space is different. The wide and mixed rooms show an opening wherein the robot can go through, and the blocked room yields a disconnected roadmap.

## Probabilistic roadmap and A*

**Sampling and connectivity.** We use random.Random(seed) (seeds 0, 1 and 2) to attempt N (sizes 200, 400, 800, 1600, 3200) uniformly distributed map samples, retaining only free configurations. Notice that not all N nodes are accepted nodes. Supplied start and goal become nodes 0 and 1. Every node pair within R = 1 m is tested for safe connections (edges) which are undirected with euclidean weights, without a neighbor count limit. The graph is published on /hw02/roadmap.

**Search and bounded retries.** A* runs on that graph using f = g + h, where g accumulates euclidean edge lengths and h is euclidean distance to the goal. N starts as 200 and then a path is searched. If no path exists in a sampled roadmap, N doubles through 400, 800, 1600 and 3200 (five attempts). No valid route is not proof that a physical room is impassable, rather the sample size maybe too small - which was the reason for choosing 5 attempts for the current setup. Parent pointers of the nodes reconstruct an ordered /hw02/planned_path.

## Execution and failure handling

**ROS interfaces and execution.** We check the measured start position (≤ 0.10 m error), then send one RobotClient.go_to(x, y) at a time, awaiting each asynchronous success while spinning ROS.

**Safety.** Statuses are planning, path_found, executing, completed, no_path_found and failed. The node latches collision feedback, requires live pose or contact updates, times out individual waypoint motions after 30 wall seconds, stops on action failure and cancels pending goals on shutdown. Missing startup feedback also has a finite timeout.

## Experimental results

The following values are taken directly from recorded planner runs.

| Layout | Seed | Final N | Tries | Nodes | Edges | Plan time | Length | Outcome | Goal Error | Stopped At Finish | Contact Stream |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wide | 0 | 400 | 2 | 236 | 1,891 | 0.175 s | 7.464 m | completed | 0.0191 | 2 seconds | clear |
| wide | 1 | 800 | 3 | 451 | 8,214 | 0.778 s | 6.013 m | completed | 0.0192 | 2 seconds | clear |
| wide | 2 | 400 | 2 | 237 | 2,063 | 0.182 s | 7.519 m | completed | 0.0190 | 2 seconds | clear |
| mixed | 0 | 3,200 | 5 | 1,737 | 119,903 | 10.769 s | 6.621 m | completed | 0.0194 | 2 seconds | clear |
| mixed | 1 | 800 | 3 | 430 | 7,796 | 0.710 s | 6.830 m | completed | 0.0191 | 2 seconds | clear |
| mixed | 2 | 1,600 | 4 | 882 | 31,404 | 2.838 s | 6.687 m | completed | 0.0190 | 2 seconds | clear |
| blocked | 0 | 3,200 | 5 | 2,098 | 168,633 | 15.613 s | — | no_path_found | - | 2 seconds | clear |
| blocked | 1 | 3,200 | 5 | 2,136 | 174,429 | 16.015 s | — | no_path_found | - | 2 seconds | clear |
| blocked | 2 | 3,200 | 5 | 2,112 | 170,939 | 16.338 s | — | no_path_found | - | 2 seconds | clear |

## Build and run (Native Unix/Linux environment)

Use the same layout in Gazebo, the recorder and the public checker. Start checker and figure capture before the planner. Source the planner install after building. For a new seed, reset the world and restart the checker. for a new layout, relaunch Gazebo.

**Terminal 1 — launch simulation**

```bash
cd /path/to/robotics-course-HW
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
ros2 launch hw02_sim simulation.launch.py layout:=mixed   <-- (replace mixed with wide or blocked as needed)
```

**Terminal 2 — optional Gazebo GUI**

```bash
cd /path/to/robotics-course-HW
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
gz sim -g
```

**Terminal 3 — build and source**

```bash
cd /path/to/robotics-course-HW
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash

colcon --log-base build/hw02/planner/log build \
  --base-paths assignments/hw02/my_solution \
  --build-base build/hw02/planner/build \
  --install-base build/hw02/planner/install \
  --packages-select hw02_planner --symlink-install

source build/hw02/planner/install/setup.bash
```

**Terminal 4 — public checker**

```bash
cd /path/to/robotics-course-HW
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
ros2 run hw02_sim check_navigation --layout mixed --timeout 300   <-- (replace mixed with wide or blocked as needed)
```

**Back to Terminal 3 — run one seed**

```bash
ros2 run hw02_planner planner --ros-args -p seed:=0   <-- (replace 0 with 1 or 2 as needed)
```

## Dependencies and sampling limitations

**Dependencies.** Code imports rclpy, geometry_msgs, nav_msgs, visualization_msgs, std_msgs, hw02_sim.robot_client, NumPy and SciPy. The package.xml must declare ROS dependencies and python3-numpy / python3-scipy.

**Sampling limitation.** Five failed finite roadmaps do not prove impossibility in arbitrary environments; narrow but feasible corridors can require more samples.

## Figures and Checker results:

![Layout: blocked, Seed: 0 — configuration-space PRM roadmap and A* route](figures/blocked_seed0_roadmap_path.svg)

```bash
PASS: blocked; no path reported, no movement; stopped 2 simulated seconds; contact stream clear
```

![Layout: blocked, Seed: 1 — configuration-space PRM roadmap and A* route](figures/blocked_seed1_roadmap_path.svg)

```bash
PASS: blocked; no path reported, no movement; stopped 2 simulated seconds; contact stream clear
```

![Layout: blocked, Seed: 2 — configuration-space PRM roadmap and A* route](figures/blocked_seed2_roadmap_path.svg)

```bash
PASS: blocked; no path reported, no movement; stopped 2 simulated seconds; contact stream clear
```

![Layout: mixed, Seed: 0 — configuration-space PRM roadmap and A* route](figures/mixed_seed0_roadmap_path.svg)

```bash
PASS: mixed; goal error=0.0194 m; stopped 2 simulated seconds; contact stream clear
```

![Layout: mixed, Seed: 1 — configuration-space PRM roadmap and A* route](figures/mixed_seed1_roadmap_path.svg)

```bash
PASS: mixed; goal error=0.0191 m; stopped 2 simulated seconds; contact stream clear
```

![Layout: mixed, Seed: 2 — configuration-space PRM roadmap and A* route](figures/mixed_seed2_roadmap_path.svg)

```bash
PASS: mixed; goal error=0.0190 m; stopped 2 simulated seconds; contact stream clear
```

![Layout: wide, Seed: 0 — configuration-space PRM roadmap and A* route](figures/wide_seed0_roadmap_path.svg)

```bash
PASS: wide; goal error=0.0191 m; stopped 2 simulated seconds; contact stream clear
```

![Layout: wide, Seed: 1 — configuration-space PRM roadmap and A* route](figures/wide_seed1_roadmap_path.svg)

```bash
PASS: wide; goal error=0.0192 m; stopped 2 simulated seconds; contact stream clear
```

![Layout: wide, Seed: 2 — configuration-space PRM roadmap and A* route](figures/wide_seed2_roadmap_path.svg)

```bash
PASS: wide; goal error=0.0190 m; stopped 2 simulated seconds; contact stream clear
```