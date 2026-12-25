# HW2 Report

**Zehava Rozental** - 326109501  
**Ido Amar** - 204682769

Our ROS 2 node, `planner_node` (`hw02_solution`), runs: receive map/start/goal → C-space → PRM → A* → execute waypoints. We separated the algorithms into files so we could test each one independently before connecting them to ROS.

## Design decisions

**Inflate the obstacles, not the robot.** Since the robot is circular, its heading does not affect its footprint. We plan with a radius of 0.30 m (0.25 m + 0.05 m safety margin). Our dilation mask checks the minimum distance between cell areas, not their centers. This is slightly conservative, but ensures that even partially unsafe cells are blocked. Unknown cells and boundaries are treated as obstacles.

**Sample free cell centers without duplicates.** We select directly from free cells rather than repeatedly generating invalid points. We use the map resolution and origin to convert indices to meters, and receive start and goal from ROS instead of hardcoding them.

**PRM parameters.** We started with 500 samples to keep the graph small. We chose 15 nearest neighbors and a maximum connection distance of 1.2 m as a compromise between connectivity and computation time. If no path is found, we rebuild with 1000 and then 1500 samples, increasing the seed by one each time. Three attempts prevent endless sampling.

**Check the entire edge.** We test segment intersection with occupied cells inside its bounding rectangle, including corner contact. Checking only endpoints or fixed intervals could miss collisions. Valid edges are stored in both directions.

**A* with Euclidean distance.** The edge cost is the actual distance, and the straight-line distance to the goal never overestimates the remaining graph distance. We used `min()` on a set instead of a priority queue for simplicity. Parents are stored to reconstruct the path.

**One waypoint at a time.** We use the future returned by `go_to` to send the next point only after success, without blocking ROS callbacks. Failure stops the sequence, interruption cancels movement, and no path means no movement. We use reliable, transient-local QoS for static data and `use_sim_time`.

## Results

**Wide.** All three seeds found a path on the first attempt using 500 samples (502 nodes).

- Seed 0: 4279 edges, planning time 0.539 s, path length 6.031 m.
- Seed 1: 4261 edges, planning time 0.711 s, path length 6.050 m.
- Seed 2: 4303 edges, planning time 0.434 s, path length 6.103 m.

All three runs completed successfully.

**Mixed.** For all three seeds, 500 samples were not enough. A path was found on the second attempt using 1000 samples (1002 nodes).

- Seed 0: 8458 edges, planning time 0.752 s, path length 6.667 m.
- Seed 1: 8648 edges, planning time 1.030 s, path length 6.787 m.
- Seed 2: 8523 edges, planning time 0.798 s, path length 6.760 m.

All three runs completed successfully.

**Blocked.** No path was found after three attempts. The final roadmap contained 1500 samples, 1502 nodes and 12699 edges. The total planning time was 1.467 s. The planner returned `no_path_found` and the robot stayed in place.

The results show why we used retries with more samples instead of starting with a large roadmap. In the wide room, 500 samples were enough, while the mixed room needed a denser roadmap to find a path through the narrower passages.

Counts refer to the last attempt; times exclude plotting. In `wide`, 500 samples were enough. In `mixed`, inflation closes narrow gaps and all three seeds needed a second attempt. In `blocked`, inflated obstacles form a barrier. In general, finite PRM failure does not prove that no physical path exists.

Readiness and movement demo passed. Independent checker: PASS for wide (0.0190 m), mixed (0.0189 m) and blocked (no movement), contact streams clear. Separate checker outputs were not retained for every seed; the table gives planner outcomes.

Figures: [wide](figures/wide_seed0.png), [mixed](figures/mixed_seed0.png), [blocked](figures/blocked_seed0.png); additional seeds in `figures/`.

## Build and run

```bash
# From repository root: build environment once; source both setups in each terminal
source /opt/ros/jazzy/setup.bash
(cd assignments/hw02/environment && colcon build --symlink-install --base-paths src --executor sequential)
source assignments/hw02/environment/install/setup.bash
# Terminal 1
ros2 launch hw02_sim simulation.launch.py layout:=wide rviz:=true
# Terminal 2 (before planner)
ros2 run hw02_sim check_navigation --layout wide
# Terminal 3
cd assignments/hw02/my_solution/hw02_solution
python3 -m hw02_solution.planner_node --ros-args -p use_sim_time:=true -p seed:=0 -p run_name:=wide_seed0
```

Restart the simulation for every room/seed and change the layout, seed and run name accordingly.
