# hw02_planner

Configuration space → PRM → A* → one `go_to` per waypoint.

| File | What it does |
| --- | --- |
| `grid.py` | OccupancyGrid ↔ numpy, world ↔ cell conversion, "is this point free?" |
| `cspace.py` | Grows every obstacle cell by the 0.30 m planning radius |
| `prm.py` | Samples free points, connects k nearest neighbours, checks every edge along its full length |
| `astar.py` | A* on the roadmap (Euclidean edge cost and heuristic) |
| `planner.py` | Ties the above together, with the retry policy. No ROS, so it is testable offline |
| `planner_node.py` | ROS node: inputs, status/visual outputs, waypoint-by-waypoint driving |
| `plotting.py` | Report figures |

Settings live at the top of `planner.py`: sample schedule `1000 → 2000 → 5000`,
`k = 16` neighbours, maximum edge `1.5 m`. Random generator seed = (`seed`, attempt).

## Build (Ubuntu 24.04 + ROS 2 Jazzy, from the repository root)

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
cd assignments/hw02/my_solution && colcon build --symlink-install --base-paths hw02_planner && cd ../../..
```

## Run one demonstration

In each of three terminals, from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
source assignments/hw02/my_solution/install/setup.bash
```

Then one command per terminal:

```bash
ros2 launch hw02_sim simulation.launch.py layout:=mixed gui:=false
```
```bash
ros2 run hw02_sim check_navigation --layout mixed --timeout 300
```
```bash
ros2 run hw02_planner planner_node --ros-args -p seed:=0 -p run_name:=mixed -p figure_dir:=assignments/hw02/my_solution/figures
```

If anything else may be running a simulation on this machine (another homework,
another session), first run `export ROS_DOMAIN_ID=57 GZ_PARTITION=hw02_$USER` in
all three terminals. Otherwise two `go_to` servers can answer and goals fail at random.

By default the A* path is shortened before driving (`shortcut_path` in
`planner.py`): waypoints are skipped whenever the straight line between them passes
the same edge check as the roadmap. Add `-p shortcut:=false` to drive every A*
waypoint instead.

Restart the simulation for every layout/seed. With `figure_dir` set, the node saves
`<run>_seed<N>_plan.png`, `<run>_seed<N>_cspace.png` and `<run>_seed<N>_summary.json`.

## Tests

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
PYTHONPATH=assignments/hw02/my_solution/hw02_planner:$PYTHONPATH python3 -m pytest -q assignments/hw02/my_solution/hw02_planner/test
```
