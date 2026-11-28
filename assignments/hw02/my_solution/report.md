# HW02: Configuration Space, PRM and A*

The one-shot implementation receives the provided static map/start/goal, constructs configuration
space and our own PRM/A*, publishes results, and optionally executes waypoints
through `RobotClient`. No perception, SLAM, Nav2, reference planner, hardcoded
obstacle coordinates, or layout-dependent planning branch is used.

## Environment and commands

Validated on WSL2 Ubuntu 24.04.4, Python 3.12.3, ROS Jazzy, Gazebo Harmonic
8.15.0, NumPy 1.26.4, SciPy 1.11.4, Matplotlib 3.6.3. This is an existing
installation, not a clean-OS certification. All shared/student packages built;
talker/listener, all seven readiness checks, and both unchanged setup examples passed.
Worlds were restarted after example motion.

[package.xml](src/hw02_solution/package.xml) declares `rclpy`, `nav_msgs`,
`geometry_msgs`, `rcl_interfaces`, `builtin_interfaces`, `std_msgs`,
`visualization_msgs`, `hw02_sim`, `hw02_interfaces`, NumPy, SciPy, Matplotlib
and test dependencies. [setup.py](src/hw02_solution/setup.py) registers the
executable and Python dependencies. Installation prerequisites are in the
[shared setup guide](../environment/README.md).

Exact build, in Ubuntu/WSL Bash from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
cd assignments/hw02/environment
colcon build --symlink-install --base-paths src --executor sequential
source install/setup.bash
cd ../../..
colcon --log-base assignments/hw02/my_solution/log build \
  --symlink-install --base-paths assignments/hw02/my_solution/src \
  --build-base assignments/hw02/my_solution/build \
  --install-base assignments/hw02/my_solution/install --executor sequential
source assignments/hw02/my_solution/install/setup.bash
```

In **every** new terminal, from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
source assignments/hw02/my_solution/install/setup.bash
export ROS_DOMAIN_ID=42 GZ_PARTITION=hw02_phase1_20261120
```

Start one fresh world in A, observer in B **before** implementation in C:

```bash
# A: gui:=true shows Gazebo; it also starts physics, not a second viewer.
ros2 launch hw02_sim simulation.launch.py layout:=wide gui:=false
```
```bash
# B
ros2 run hw02_sim check_navigation --layout wide --timeout 300
```
```bash
# C
ros2 run hw02_solution planner_inputs --ros-args -p execute:=true -p seed:=0
```

Repeat `wide` and `mixed` with seeds 0/1/2; use `blocked`, seed 0 for no-path.
Launch/observer names and domain/partition must match. Stop old processes and
restart world/node for each execution. No concurrent manual or second-planner
commands. Without `execute:=true`, the same executable only plans.
Readiness/examples, before restarting for a demo:

```bash
ros2 run hw02_sim readiness_demo
python3 assignments/hw02/my_solution/read_map.py
python3 assignments/hw02/my_solution/move_demo.py
```

## Configuration space and collision checking

The entire assignment plans in 2D:

$$q=(x,y),\qquad R=0.25+0.05=0.30\ {\rm m}.$$

The circular footprint is heading-independent; the helper handles turning.
The raw map is row-major: `data[row * width + column]`, columns=X, rows=Y.
World-to-grid conversion uses the received origin/resolution.
Upper extents are excluded. Received float32 resolution can floor nominal grid-line
positions into preceding cells; no hardcoded map metadata replaces it.

[grid.py](src/hw02_solution/hw02_solution/grid.py) and
[planner_inputs.py](src/hw02_solution/hw02_solution/planner_inputs.py) validate
frames, finite coordinates, dimensions, resolution, data length/range and planar
targets. The provided map has axis-aligned identity rotation; supporting arbitrary
rotated maps is outside HW02. Inputs use reliable/transient-local QoS and
`use_sim_time`. Each input is stored once after validation; later publications
are ignored rather than compared, updated, or used for replanning.

[cspace.py](src/hw02_solution/hw02_solution/cspace.py) treats unknown `-1` and
all nonzero cells as occupied. A C-space cell is blocked when any part of its
closed square is within 0.30 m of an occupied cell's closed square. Equal-size
cell offset distance, used in the dilation kernel:

$$d=s\sqrt{\max(|\Delta c|-1,0)^2+\max(|\Delta r|-1,0)^2},\qquad d\le R.$$

This accounts for cell area, not just centers. Exterior/boundary clearance is
also inflated even without raw boundary cells; too-small rooms become blocked.
SciPy performs numerical dilation, not planning. Rasterization is conservative
and may close barely passable continuous gaps; the radius is never reduced.

Point checks are zero-length segment checks. The complete segment is intersected
analytically with closed occupied-cell rectangles using slab intervals. Candidate
bounds include neighboring cells for roundoff; corner/grid-line contact is
rejected, with a one-ULP conservative near-contact comparison. There is no finite
sampling step that could skip a thin obstacle. Nonfinite/out-of-map positions
raise errors, never return free.

## PRM, A* and execution

[roadmap.py](src/hw02_solution/hw02_solution/roadmap.py) inserts received start/goal
as vertices 0/1, accepts unique collision-free uniform random samples, and forms
undirected k-nearest candidate pairs. Each pair is collision-checked once and
stored symmetrically with Euclidean weight. SciPy `cKDTree` finds candidates only.

| Parameter/policy | Value used in every room |
| --- | --- |
| Accepted random samples | 2000, plus start and goal |
| Nearest candidates | 30 per vertex |
| Maximum draws | 20000, including rejected/duplicate candidates |
| Seed | 0, 1, or 2 |
| Distance cutoff | None |
| Attempts/retries | One planning attempt per process, zero retries |

Undirected choices can yield more than 30 final neighbors. Distinct candidate
pairs are bounded by vertex-count times neighbor-count. Exhausted sampling is an
explicit failure, not a successful partial graph. Later latched inputs never
rebuild or retry a failed/no-path plan. Restart the world and node for a new run.

[search.py](src/hw02_solution/hw02_solution/search.py) uses our own heap-based A*:

$$w(u,v)=\|u-v\|_2,\qquad h(v)=\|v-q_g\|_2,\qquad f(v)=g(v)+h(v).$$

Euclidean heuristic is admissible/consistent for the validated PRM's weights.
Stale heap entries are skipped; only improved costs are queued. Reconstruction
walks the parent chain from goal back to start, so only a complete graph route
is returned. PRM has already checked every accepted edge; A* does not repeat those checks.
Disconnected goals return no route, never a partial success; coincident endpoints
support zero length. This is shortest within the graph, not a globally shortest
continuous route. A* consumes our validated PRM, not arbitrary external graph data.

[execution.py](src/hw02_solution/hw02_solution/execution.py) polls one helper
future at a time on a steady-clock timer while ROS continues spinning. It waits
at most 30 wall seconds for helper discovery, then sends the start waypoint and
subsequent destinations. Each advance requires a successful helper result;
the helper verifies measured arrival within 0.02 m and stops before success.
As instructed, all demonstrations begin in a fresh world at the supplied start.

The provided helper handles steering, contacts, stale feedback, a two-wall-second
clock stall, 120-second destination deadline and 130-second client response
deadline. Student code does not duplicate the provided localization, arrival,
contact or clock checks. It reports action failures and stops the sequence;
there is no automatic retry or resume.
No competing velocity publisher is created.

Ctrl+C/SIGTERM cancel while ROS stays alive for up to five seconds of
acknowledgement/late acceptance. Unconfirmed cancellation is an explicit error.
Hard termination bypasses that cleanup; stop/restart simulation instead.

## Outputs and figures

All four publishers are reliable/transient-local in `map`: `/hw02/cspace`
(`OccupancyGrid`, original metadata), `/hw02/roadmap` (`MarkerArray`, samples,
edges/start/goal), `/hw02/planned_path` (`Path`), `/hw02/planner_status` (`String`).
Statuses are `planning`, `path_found`, `executing`, `completed`, `no_path_found`,
`failed`. Late subscribers receive snapshots. Invalid initial inputs are logged
and not stored. After accepting each input, no later update is processed.
No-path retains the real graph but has an empty path and requests no motion.
Leave the node alive at least three simulated seconds after no-path.

[outputs.py](src/hw02_solution/hw02_solution/outputs.py) saves PNG comparisons
using world extents, equal aspect and `origin='lower'`. Left=raw map,
right=inflated obstacles/blue PRM, green start, red goal, orange selected route.
No-path figures contain no invented route. Default output is ignored
`build/hw02/planner.png`; `figure_path` can name a submission PNG or be empty to
disable export. Export failures are explicit `failed` results with no route execution.
Figures from older processes are not automatically deleted; check the current
status/output rather than treating an old PNG as evidence of the latest run.

```bash
ros2 run hw02_solution planner_inputs --ros-args \
  -p figure_path:=assignments/hw02/my_solution/figures/wide_seed0.png
```

![Wide room](figures/wide_seed0.png)

Wide central gaps remain open after inflation.

![Mixed room](figures/mixed_seed0.png)

Some narrow gaps close. The usable first-column passage lies above the direct
line and the second below it, forcing direction changes.

![Blocked room](figures/blocked_seed0.png)

Inflated pillars join the boundaries into a barrier. Individually free endpoints
are in disconnected regions; no orange route is drawn.

## Measured results

The following results were verified with the requirements-only version on 2026-11-28.
All seeds have 2002 nodes, 2000 samples/30 neighbors/20000 draws, one attempt,
zero retries. Every real run started a public observer before the implementation.
Planning timings are separate warm-process `perf_counter` measurements of grid
validation, inflation, PRM and A*, excluding ROS/graphics/control.
Elapsed execution time includes those overheads and extra stopped-time monitoring.
They are machine-dependent measurements, not benchmark guarantees.

| Layout | Seed | Nodes | Edges | Draws | Retries | Planning (s) | Path length (m) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `wide` | 0 | 2002 | 33374 | 3398 | 0 | 0.4975 | 6.019696 |
| `wide` | 1 | 2002 | 33470 | 3516 | 0 | 0.4708 | 6.018796 |
| `wide` | 2 | 2002 | 33554 | 3375 | 0 | 0.4731 | 6.022393 |
| `mixed` | 0 | 2002 | 33525 | 3674 | 0 | 0.4745 | 6.692012 |
| `mixed` | 1 | 2002 | 33591 | 3777 | 0 | 0.4614 | 6.681439 |
| `mixed` | 2 | 2002 | 33496 | 3696 | 0 | 0.4813 | 6.690267 |
| `blocked` | 0 | 2002 | 33407 | 3054 | 0 | 0.4455 | n/a |

| Layout | Seed | Commands | Goal error (m) | Elapsed wall (s) | Public observer |
| --- | --- | --- | --- | --- | --- |
| `wide` | 0 | 19 | 0.015511 | 87.218 | PASS, stopped, no contact |
| `wide` | 1 | 20 | 0.016903 | 87.851 | PASS, stopped, no contact |
| `wide` | 2 | 19 | 0.016527 | 87.113 | PASS, stopped, no contact |
| `mixed` | 0 | 21 | 0.017602 | 101.520 | PASS, stopped, no contact |
| `mixed` | 1 | 20 | 0.017866 | 96.102 | PASS, stopped, no contact |
| `mixed` | 2 | 21 | 0.019169 | 99.847 | PASS, stopped, no contact |
| `blocked` | 0 | 0 | n/a | 12.995 | PASS, no path/no movement |

Public criteria: arrival within 0.10 m, stopped two simulated seconds, fresh
physics/contact streams and no obstacle contact. Maximum recorded error was
0.019169 m; extra monitoring confirmed three stopped simulated seconds.
Blocked stayed exactly at start with zero destinations. Action success alone is
not used as navigation evidence.

## Validation and limitations

The supplied 21 infrastructure tests and 71 student cases cover raw map/world,
geometry, deterministic PRM, shortest paths, first-valid inputs, late ROS outputs,
figures, sequential execution and cancellation. Fake ROS cases are not physics
evidence. Test commands, after the common setup, using unused domains:

```bash
ROS_DOMAIN_ID=84 python3 -m pytest -q \
  assignments/hw02/tests/test_environment.py assignments/hw02/tests/test_motion.py
ROS_DOMAIN_ID=85 colcon --log-base assignments/hw02/my_solution/log test \
  --base-paths assignments/hw02/my_solution/src \
  --build-base assignments/hw02/my_solution/build \
  --install-base assignments/hw02/my_solution/install \
  --packages-select hw02_solution --event-handlers console_direct+ \
  --return-code-on-test-failure
colcon --log-base assignments/hw02/my_solution/log test-result \
  --test-result-base assignments/hw02/my_solution/build --verbose
```

Never run fake publishers in a live simulation domain. Prior geometry validation
included exhaustive square distances, 6036 rational segment/reversal checks,
grid-line/corner roundoff and independent shortest-path/physical-clearance
oracles. Oracles are test-only, not imported application planners.
Actual SIGINT and pause/resume injections in the current version stopped during
waypoint 2, without waypoint 3, contact or automatic continuation. These test
required interruption cancellation and provided-helper failure handling.

Finite PRM failure is not impossibility proof: smaller 1000/15 settings missed
the solvable mixed room. Increasing only one setting still missed a tested seed;
2000/30 worked without layout-specific rules. Blocked failure agrees with the
C-space barrier, not an assumption based on the layout name.

All nine seeded C-space/graph/route results match the earlier implementation
exactly, and all three comparison PNGs are pixel-identical. Depth-one status
snapshots guarantee the latest state, not every short-lived intermediate event.
All agent-owned validation processes were stopped. Logs are ignored under
`build/hw02/requirements_only/`.

### Requirements-only simplification, 2026-11-28

The current implementation accepts each first valid static input and plans once.
It removes map comparison/update logic, automatic replanning, changing-input
invalidation, stale display/figure deletion, and the unused inverse-grid helper.
Execution uses only the provided action result instead of duplicating localization,
initial-alignment and measured-arrival checks. PRM checks every edge; A* does not
recheck them or support arbitrary externally constructed graphs.

| HW02 requirement | Current implementation |
| --- | --- |
| Read map/start/goal; correct origin/indexing/QoS | First valid ROS inputs, `GridMap`, reliable/transient-local |
| 0.30 m footprint, unknowns, occupied-cell area, boundaries | Unchanged C-space inflation |
| Full-length edge collision checking | Unchanged check before every accepted PRM edge |
| Own seeded PRM and Euclidean A* | Unchanged graph/route results; finite draw budget, one attempt |
| One waypoint at a time; stop on failure | One pending `RobotClient` future, success before next request |
| Cancel on interruption | Cancel and spin for acknowledgement while ROS remains alive |
| Required outputs and figures | All four latched topics and correctly oriented saved figures |
| Blocked no-path and no movement | Empty route, `no_path_found`, node stays alive with zero goals |

Source decreased from 770 to 623 lines (636 to 503 code-bearing lines).
The focused suite has 71 passing cases; tests of removed extra behaviors were
replaced by one-shot input/sequencing tests. All 21 provided tests remain unchanged.
Basic invalid initial input and file/action errors are still reported explicitly;
removing updates does not mean silently accepting bad initial map data.

RViz startup/subscriptions were verified, not manual GUI rendering. The known
[first-map shader warning](https://github.com/ros2/rviz/issues/463) is upstream;
PNGs were visually inspected without OpenGL. Third-party lint fork warnings
remain. Static axis-aligned map/circular-footprint assumptions are explicit;
this is not a dynamic-obstacle planner or general safety certification.

Source/report/figures remain in `my_solution/`; builds/logs are ignored.
HW01/shared infrastructure/examples/public tests are untouched. The fork PR
stays draft; names and formal [course submission](../../../README.md#submitting-an-assignment)
are deferred.
