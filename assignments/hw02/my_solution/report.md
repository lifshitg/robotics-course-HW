# HW2 report -- Configuration space, PRM and A*

## Build and run

Our package is `hw02_planner/`; the chosen parameters are in
`hw02_planner/config/planner_params.yaml`. From the repository root, in WSL
Ubuntu 24.04 with ROS 2 Jazzy (the environment is built as its README describes):

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
colcon --log-base assignments/hw02/my_solution/log build --symlink-install \
  --base-paths assignments/hw02/my_solution \
  --build-base assignments/hw02/my_solution/build \
  --install-base assignments/hw02/my_solution/install
source assignments/hw02/my_solution/install/setup.bash

# Terminal 1: the simulation (layout = wide | mixed | blocked)
ros2 launch hw02_sim simulation.launch.py layout:=mixed
# Terminal 2: the public observer, before the planner
ros2 run hw02_sim check_navigation --layout mixed --timeout 300
# Terminal 3: the planner (seed 0, 1 or 2)
ros2 launch hw02_planner planner.launch.py seed:=0
```

Restart the simulation before every run, so that the robot starts at the start
point. `ros2 run hw02_planner make_figures` regenerates the figures of this
report.

**Declared dependencies** (`package.xml`): rclpy, launch, launch_ros,
ament_index_python, nav_msgs, geometry_msgs, std_msgs, visualization_msgs, hw02_sim
(for `RobotClient`), hw02_interfaces, numpy, scipy, matplotlib, yaml (read by `make_figures`).

**Readiness results** (simulation headless, layout `wide`):

| Check | Result |
|---|---|
| `ros2 run hw02_sim readiness_demo` | PASS on all 7 checks: clock, raw map, start/goal, robot pose, contact monitoring, map/base TF, go-to helper |
| `read_map.py` | PASS: frame `map`, 320 x 240 cells, 0.025 m, origin (0, 0), 8000 occupied, 0 unknown |
| `move_demo.py` | PASS: outward movement and return to start |

## Configuration space

The robot is a disc and can turn in place, so its heading never matters: a
configuration is simply the position of its centre. Instead of asking whether the
whole robot fits somewhere, we grow every obstacle by the robot's radius and then
treat the robot as a point. The footprint is 0.25 m and we add the required 0.05 m
safety margin, so obstacles grow by **0.30 m**. Occupied and unknown map cells are
both obstacles, and the walls grow like any other obstacle.

**How the obstacles are grown.** A map cell only tells us that something is
somewhere inside that square, and the robot's centre can be anywhere inside its own
cell. So we forbid a cell if *any* point of it could be closer than 0.30 m to *any*
point of an occupied cell, that is, we measure between the nearest edges of the two
squares. Measuring between cell centres would be simpler, but it leaves cells near
the corners of obstacles free even though part of them is too close. With our rule
the full 0.30 m really holds, and the 5 cm margin stays free for the small errors of
driving.

### Physical map versus configuration space: which gaps close

The gaps between neighbouring pillars of each column, from bottom to top, and what
is left of them for the robot's centre:

| Layout | Column | Gaps on the map (m) | Opening left for the centre (m) |
|---|---|---|---|
| `wide` | x = 3 and x = 5 | 0.875, 0.875, 0.850 | 0.275, 0.275, 0.250: all open |
| `mixed` | x = 3 | 0.425, 0.325, **0.725**, 0.325 | closed, closed, **0.125**, closed |
| `mixed` | x = 5 | 0.350, **0.700**, 0.325, 0.425 | closed, **0.100**, closed, closed |
| `blocked` | x = 4 | 0.200, 0.200, 0.200, 0.200, 0.175 | all closed |

A gap stays open only if it is wider than the robot's 0.60 m diameter, and then
what is left is the gap minus 0.60 m.

- In `wide` every gap stays open, with about 25 cm to spare.
- In `mixed` only one gap per column survives, at different heights (near y = 3.6 at
  x = 3, near y = 2.4 at x = 5). The route has to change direction, and the openings
  are only 10-12.5 cm wide, which is what makes this room hard for random sampling.
- In `blocked` every gap is about 0.2 m, far narrower than the robot, so all of them
  close. The pillar column becomes one forbidden wall, and the start and the goal
  end up in two separate free regions.

![Raw map versus configuration space in the three rooms](figures/cspace_comparison.png)

Dark: occupied in the raw map. Light: free in the raw map but forbidden for the
robot's centre.

## PRM parameters

**How the roadmap is built.** We draw random points in the room and keep the free
ones. The random generator is seeded, so every run can be reproduced from its seed.
Sampling is finite: it stops after at most 20 draws per requested sample. Each point
is then connected to its 30 nearest neighbours, wherever the straight edge between
them is free; there is no maximum edge length. An edge counts as free only if the
**whole** segment is: we check points along it every half cell (0.0125 m), so the
robot can come at most about 6 mm closer to an obstacle than planned. The start and
the goal are added as exact points and connected in the same way.

A* then searches this graph, with edge lengths as costs and the straight-line
distance to the goal as the heuristic. The heuristic never overestimates, because
no edge is shorter than the straight line between its ends, so A* returns the
shortest route in the roadmap, or nothing; never a partial route. The goal is
accepted only when it is taken out of the queue, since until then a cheaper way to
it may still be found.

**How the numbers were chosen.** We tried many combinations on the real rooms.
`wide` is easy: 500 samples with 10
neighbours already connected the start and the goal in every seed. `mixed` is the
hard case: if no random sample happens to fall in or near one of its two narrow
openings, the roadmap splits into a start side and a goal side, and A* finds
nothing. With 2000 samples, 10 neighbours
failed in 5 of 50 seeds and 30 neighbours in none. Raising the number of neighbours
helped more cheaply than raising the number of samples, and it also gave shorter
routes. Limiting how long an edge may be never helped: on small roadmaps it removed
the long edges that were sometimes the only way across.

![Same seed in mixed: with 15 neighbours the roadmap misses the opening at x = 5, with 30 it crosses](figures/roadmap_examples.png)

| Parameter | Value |
|---|---|
| Samples | 2000 |
| Neighbours (connection limit) | the 30 nearest per node, no maximum distance |
| Edge check step | 0.0125 m (half a cell) |
| Retries | 1, with twice the samples |
| Seeds | 0, 1, 2 (a retry uses seed + 1000) |

## Finite limits and retry

If the start or the goal is itself forbidden, the planner reports no path at once.
Otherwise it builds one roadmap and searches it. If A* finds no route, it tries
**once more** with a new roadmap of twice as many samples and a different seed. If
that also fails, it reports `no_path_found` and the robot does not move.

Why exactly one retry: when a passable room fails, it is because the roadmap missed
a narrow opening, and more samples make that less likely. In a separate test with
200 seeds of `mixed` (the parameter comparison above used 50), the first roadmap
missed twice, and the retry found a route both times. But in a
room that has no route, every retry is wasted time: in `blocked` one retry raises
the time to report "no path" from about 1 s to 4 s, and a second retry would take it
to about 12 s. The limit is a number of attempts rather than a time limit, so the
result does not depend on how fast the computer is.

## Execution and failure handling

The planner plans once, as soon as the map, the start and the goal have arrived. It
reports `planning`, then `path_found` or `no_path_found`. With a path it reports
`executing` and drives the route one waypoint at a time with the provided `go_to`.
Each waypoint is sent only after the previous one has succeeded, from the callback
that reports it, so the node never blocks while the robot drives. The last waypoint
gives `completed`. If a `go_to` fails, the planner reports `failed` and sends nothing
more; it does not retry or replan. With no path the robot never moves, and the node
keeps running so its outputs stay available. Stopping the node (Ctrl+C) cancels the
active `go_to`, so the robot stops.

## Results

Each run restarted the simulation, started the public observer, then the planner.

| Layout | Seed | Samples / neighbours | Retries | Planning time (s) | Nodes | Edges | Path length (m) | Waypoints | Execution (public observer) |
|---|---|---|---|---|---|---|---|---|---|
| wide | 0 | 2000 / 30 | 0 | 1.34 | 2002 | 33,576 | 6.02 | 18 | PASS, goal error 1.88 cm, 70 s |
| wide | 1 | 2000 / 30 | 0 | 1.15 | 2002 | 33,472 | 6.01 | 17 | PASS, goal error 1.90 cm, 66 s |
| wide | 2 | 2000 / 30 | 0 | 1.16 | 2002 | 33,329 | 6.02 | 18 | PASS, goal error 1.84 cm, 69 s |
| mixed | 0 | 2000 / 30 | 0 | 1.16 | 2002 | 33,777 | 6.66 | 22 | PASS, goal error 1.79 cm, 88 s |
| mixed | 1 | 2000 / 30 | 0 | 1.18 | 2002 | 33,597 | 6.68 | 23 | PASS, goal error 1.91 cm, 87 s |
| mixed | 2 | 2000 / 30 | 0 | 1.17 | 2002 | 33,658 | 6.63 | 22 | PASS, goal error 1.92 cm, 83 s |

Planning time covers the configuration space, the roadmap and the search. With the
simulation running alongside, the same plans took 1.3-2.1 s and gave exactly the
same routes. Nodes include the start and the goal; waypoints include the start.
Execution time is in simulated seconds.

The straight line from start to goal is 6.00 m. In `wide` the route is almost
straight, between the middle pillars. In `mixed` it has to bend through the single
opening of each column, which makes it about 0.65 m longer.

![wide, seeds 0-2: configuration space, roadmap, start/goal and the selected path](figures/plan_wide.png)

![mixed, seeds 0-2: configuration space, roadmap, start/goal and the selected path](figures/plan_mixed.png)

## No path: the `blocked` room

| Seed | Roadmaps (samples) | Retries | Planning time (s) | Nodes, edges (last roadmap) | Result | Public observer |
|---|---|---|---|---|---|---|
| 0 | 2000, 4000 | 1 | 3.90 | 4002, 65,878 | no path | PASS |
| 1 | 2000, 4000 | 1 | 3.88 | 4002, 66,081 | no path | PASS |
| 2 | 2000, 4000 | 1 | 3.87 | 4002, 66,363 | no path | PASS |

The planner gives up after a bounded effort, two roadmaps in about 4 s. It then
publishes `no_path_found` and an empty route, and the robot never moves. The figure
shows the last roadmap and no route.

![blocked, seeds 0-2: the last roadmap, without a route](figures/plan_blocked.png)

**A sampling limitation versus an impossible room.** A roadmap without a route does
not prove that no route exists. In `mixed` the two first-attempt failures were bad
luck in sampling: the room is passable, but its openings are only 10-12.5 cm wide for
the robot's centre, and 2000 samples happened to put no edge through one of them. A
larger roadmap found the way.

`blocked` is different, and we know it from the map rather than from sampling: every
gap in its pillar column is narrower than the robot, so after growing the obstacles
the column is a solid wall from one side of the room to the other. No roadmap, of
any size, can cross it. The figure shows dense roadmaps on both sides and no edge
between them. Here the retry only delays the answer by about 3 s.

The planner itself cannot tell these two cases apart; it only knows that two
roadmaps found no route. The difference comes from understanding the map.

