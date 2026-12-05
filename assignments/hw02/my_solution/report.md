# HW02 — Configuration Space, PRM and A*

## 1. Environment and readiness

The implementation was developed using Ubuntu 24.04 under WSL,
ROS 2 Jazzy and Gazebo Harmonic.

All seven readiness checks passed:
- Advancing simulation clock
- Raw occupancy map
- Start and goal
- Fresh robot pose
- Live contact monitoring
- Map/base TF
- Go-to helper

Both supplied setup examples passed, including outward movement
and return to the starting position.

## 2. Configuration space

The supplied occupancy grid has dimensions 320 x 240 and a
resolution of 0.025 m per cell.

The robot radius is 0.25 m, with an additional safety margin
of 0.05 m, giving a planning radius of 0.30 m.

All nonzero occupancy values are treated as occupied, including
unknown cells. The map is padded with occupied cells to account
for its boundaries.

A Euclidean distance transform computes distances to occupied
cell centers. The inflation threshold is the planning radius
plus one cell diagonal, approximately 0.3354 m. This conservative
threshold accounts for the areas of both occupied and candidate cells.

The robot can consequently be represented as a point in the
inflated configuration space.

Collision checking rejects configurations outside the map.
Edge checking uses segment-rectangle intersection to reject
segments touching occupied cells, including corner contacts.

## 3. Probabilistic Roadmap

Free configurations are sampled uniformly without replacement
from free configuration-space cell centers.

The start and goal are obtained from the ROS topics and added
to the roadmap.

A KDTree identifies candidate neighbors. Every candidate edge
is checked for collisions before being added to the undirected
weighted graph.

Parameters:
- Initial samples: 500
- Nearest neighbors: 15
- Maximum connection distance: 1.5 m
- Maximum planning attempts: 3
- Sampling budgets: 500, 1000, 1500
- Retry seed: initial seed plus attempt index

Each retry reconstructs the roadmap using a larger sampling budget.

## 4. A* search

A* uses Euclidean edge lengths as traversal costs and Euclidean
distance to the goal as its heuristic.

The open set is implemented using a priority queue.
Costs and parent pointers are updated when a shorter route
to a configuration is discovered.

If the goal is reached, the selected path is reconstructed
using the parent pointers.

If all three planning attempts fail, the planner reports
no_path_found and does not request robot movement.

Failure to find a path in a finite roadmap is not generally
proof that the continuous configuration space is disconnected.

## 5. ROS integration and execution

The planner subscribes to the supplied occupancy map,
start and goal topics using transient-local reliable QoS.

The node uses simulation time and publishes:
- /hw02/cspace
- /hw02/roadmap
- /hw02/planned_path
- /hw02/planner_status

The selected path is executed sequentially using RobotClient.
Each destination must complete successfully before the next
destination is requested.

The ROS executor continues spinning while waiting for results.
On movement failure, the remaining sequence is abandoned.
Cancellation is requested during shutdown.

For the blocked layout, the node remains alive for four
simulated seconds after reporting no_path_found, subject to
a finite wall-clock timeout.

## 6. Evaluation

All seven required runs passed the independent navigation observer.

| Layout | Initial seed | Attempts | Nodes | Edges | Planning time (s) | Path length (m) | Goal error (m) | Result |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Wide | 0 | 1 | 502 | 4239 | 0.285 | 6.125 | 0.0191 | PASS |
| Wide | 1 | 1 | 502 | 4342 | 0.321 | 7.353 | 0.0196 | PASS |
| Wide | 2 | 1 | 502 | 4309 | 0.333 | 6.054 | 0.0195 | PASS |
| Mixed | 0 | 2 | 1002 | 8491 | 0.637 | 6.750 | 0.0194 | PASS |
| Mixed | 1 | 1 | 502 | 4331 | 0.273 | 6.982 | 0.0189 | PASS |
| Mixed | 2 | 3 | 1502 | 12858 | 1.219 | 6.759 | 0.0194 | PASS |
| Blocked | 0 | 3 | 1502 | 12804 | 1.147 | N/A | N/A | PASS |

All successful navigation runs arrived within the required
goal tolerance, remained stationary for two simulated seconds
and had clear wall/pillar contact streams.

The blocked run reported no_path_found and the observer
confirmed no movement and no collisions.

The initial mixed seed-0 execution was rejected by the
movement helper before movement began. After restarting
the simulation without RViz and running readiness checks,
the same route executed successfully. The precise cause
of the initial rejection was not established.

Mixed seed 2 was repeated and produced identical roadmap
size and path length. The reported measurements are from
the independently confirmed repeat.

## 7. Visualization and discussion

The figures below were reconstructed deterministically from
the received occupancy maps using the same planning parameters
and initial seed 0 as the evaluated runs. Their final graph
sizes match the evaluated runs.

### Wide

![Wide layout](figures/wide.png)

The wide passages remain open after inflation. All three
initial roadmaps contain a start-to-goal route.

### Mixed

![Mixed layout](figures/mixed.png)

Inflation closes the narrower gaps while preserving passages
wide enough for the robot and its safety margin. The selected
route changes direction to pass through the remaining openings.

Seeds 0 and 2 required larger sampling budgets, illustrating
the difficulty of sampling narrow passages.

### Blocked

![Blocked layout](figures/blocked.png)

The inflated pillar chain and room boundaries separate the
start and goal regions. All three finite roadmap attempts
failed to find a connecting path.

No partial path was executed.

## 8. Build and run instructions

Dependencies:
- ROS 2 Jazzy
- Gazebo Harmonic
- rclpy
- nav_msgs
- geometry_msgs
- visualization_msgs
- std_msgs
- hw02_interfaces
- hw02_sim
- NumPy
- SciPy
- Matplotlib

From the repository root:

    source /opt/ros/jazzy/setup.bash
    cd assignments/hw02/environment
    colcon build --symlink-install --base-paths src --executor sequential
    source install/setup.bash
    cd ../../..

Build the student package:

    colcon build --symlink-install \
      --base-paths assignments/hw02/my_solution/hw02_planner \
      --build-base build/hw02/student \
      --install-base install/hw02/student

In each terminal, source:

    source /opt/ros/jazzy/setup.bash
    source assignments/hw02/environment/install/setup.bash
    source install/hw02/student/setup.bash

Terminal A:

    ros2 launch hw02_sim simulation.launch.py layout:=wide

Terminal B:

    ros2 run hw02_sim readiness_demo
    ros2 run hw02_sim check_navigation --layout wide --timeout 300

Terminal C:

    ros2 run hw02_planner planner --ros-args -p seed:=0

Replace wide with mixed or blocked as appropriate.
Use seeds 0, 1 and 2 for each solvable layout.

Restart the simulation before every evaluation.

## 9. Limitations

PRM is probabilistic and sensitive to sampling density,
particularly in narrow passages.

Conservative grid inflation can exclude some configurations
that would be feasible under exact continuous geometry.

The planner relies on the supplied localization and movement
helper. It does not perform online replanning or perception.

Action-server availability alone does not guarantee fresh
simulation feedback, so the readiness checks should be
performed before executing the planner.
