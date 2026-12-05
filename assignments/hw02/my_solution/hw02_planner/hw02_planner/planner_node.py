#!/usr/bin/env python3
"""HW2 planner: C-space -> PRM -> A* -> go_to waypoints.

Run (repository root, simulation running, environment and my_solution overlays sourced):
  ros2 run hw02_planner planner --seed 0 --figure build/hw02/figures/wide_s0.png
Offline, without ROS (raw_map.npz saved by read_map.py):
  ros2 run hw02_planner planner --offline build/hw02/demo_map/raw_map.npz --figure out.png
"""
import heapq
import time

import numpy as np

PLANNING_RADIUS = 0.30  # 0.25 robot + 0.05 safety margin


# --------------------------------------------------------------------------- #
# Map class
# --------------------------------------------------------------------------- #
class Map:
    """Occupancy grid: occupied[row, col]; col <-> X, row <-> Y."""

    def __init__(self, data, resolution, origin):
        """data: 2D array (height x width). 0 = free; 100 and unknown (-1) = occupied."""
        self.occupied = np.asarray(data) != 0
        self.resolution = float(resolution)
        self.origin_x, self.origin_y = float(origin[0]), float(origin[1])
        self.height, self.width = self.occupied.shape
        # map limits in metres
        self.x_max = self.origin_x + self.width * self.resolution
        self.y_max = self.origin_y + self.height * self.resolution

    @classmethod
    def from_msg(cls, msg):
        """Build a Map from a nav_msgs/OccupancyGrid message (flat, row-major data)."""
        info = msg.info
        data = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        origin = (info.origin.position.x, info.origin.position.y)
        return cls(data, info.resolution, origin)

    def to_cell(self, x, y):
        """World point(s) in metres -> (row, col). Works for scalars and arrays."""
        col = np.floor((np.asarray(x) - self.origin_x) / self.resolution).astype(int)
        row = np.floor((np.asarray(y) - self.origin_y) / self.resolution).astype(int)
        return row, col

    def is_free(self, x, y):
        """True where (x, y) is inside the map and its cell is free.

        Scalar input -> bool, array input -> bool array. Outside the map -> False.
        """
        scalar = np.ndim(x) == 0
        x = np.atleast_1d(np.asarray(x, dtype=float))
        y = np.atleast_1d(np.asarray(y, dtype=float))
        row, col = self.to_cell(x, y)
        # bounds check first: negative indices would silently wrap around in numpy
        inside = (row >= 0) & (row < self.height) & (col >= 0) & (col < self.width)
        result = np.zeros(x.shape, dtype=bool)
        result[inside] = ~self.occupied[row[inside], col[inside]]
        return bool(result[0]) if scalar else result


# --------------------------------------------------------------------------- #
# 1. Configuration space
# --------------------------------------------------------------------------- #
def inflate(grid_map, radius):
    """Return a NEW Map where every occupied/unknown cell grows by `radius`.

    Unknown cells are already occupied (Map.__init__), and the walls are
    occupied cells, so they are inflated too.

    Reads ONLY the original grid and writes into a copy, so cells that became
    occupied because of inflation are never inflated again.
    """
    res = grid_map.resolution
    original = grid_map.occupied
    inflated = original.copy()
    h, w = original.shape

    # Offsets (di, dj) inside the disc, computed once.
    # Cells have area: use the distance between the two SQUARES, i.e. one cell
    # less on each axis than the centre-to-centre distance (conservative).
    n = int(np.ceil(radius / res)) + 1
    offsets = []
    for di in range(-n, n + 1):
        for dj in range(-n, n + 1):
            gap_i = max(abs(di) - 1, 0) * res
            gap_j = max(abs(dj) - 1, 0) * res
            if gap_i ** 2 + gap_j ** 2 <= radius ** 2:
                offsets.append((di, dj))

    # For each offset, shift the WHOLE original grid by (di, dj) and OR it in.
    # Slicing keeps only the overlapping part, so nothing wraps around the edges.
    for di, dj in offsets:
        dst_r = slice(max(di, 0), h + min(di, 0))
        src_r = slice(max(-di, 0), h + min(-di, 0))
        dst_c = slice(max(dj, 0), w + min(dj, 0))
        src_c = slice(max(-dj, 0), w + min(-dj, 0))
        inflated[dst_r, dst_c] |= original[src_r, src_c]

    origin = (grid_map.origin_x, grid_map.origin_y)
    return Map(inflated, res, origin)


# --------------------------------------------------------------------------- #
# 2. PRM
# --------------------------------------------------------------------------- #
def sample_points(grid_map, n, rng, max_tries=None):
    """Return an (m x 2) array of random FREE points (x, y) in metres, m <= n.

    Uniform rejection sampling: draw uniform (x, y) inside the map, keep only
    points that are free in grid_map, reject the rest. Stops when n points are
    kept OR after max_tries draws (finite budget), whichever comes first.
    rng = np.random.default_rng(seed) -> same seed, same points.
    """
    if max_tries is None:
        max_tries = 50 * n
    kept = []
    count, tries = 0, 0
    while count < n and tries < max_tries:
        batch = min(2 * (n - count), max_tries - tries)  # draw in batches (fast)
        x = rng.uniform(grid_map.origin_x, grid_map.x_max, batch)
        y = rng.uniform(grid_map.origin_y, grid_map.y_max, batch)
        tries += batch
        free = grid_map.is_free(x, y)
        kept.append(np.column_stack([x[free], y[free]]))
        count += int(free.sum())
    points = np.vstack(kept) if kept else np.empty((0, 2))
    return points[:n]


def edge_is_free(grid_map, p, q):
    """True if EVERY cell the segment p -> q passes through is free.

    Segment: point(t) = p + t * (q - p), t in [0, 1].
    1. find every t where the segment crosses a vertical grid line
       (x = origin_x + i*res) or a horizontal one (y = origin_y + j*res);
    2. sort them; between two consecutive values the segment is inside ONE cell;
    3. check the midpoint of every such piece -> covers all touched cells.
    Leaving the map counts as occupied (is_free returns False there).
    """
    (x0, y0), (x1, y1) = p, q
    dx, dy = x1 - x0, y1 - y0
    res = grid_map.resolution
    ts = [0.0, 1.0]

    if dx != 0:
        i_first = np.ceil((min(x0, x1) - grid_map.origin_x) / res)
        i_last = np.floor((max(x0, x1) - grid_map.origin_x) / res)
        lines_x = grid_map.origin_x + res * np.arange(i_first, i_last + 1)
        ts.extend((lines_x - x0) / dx)

    if dy != 0:
        j_first = np.ceil((min(y0, y1) - grid_map.origin_y) / res)
        j_last = np.floor((max(y0, y1) - grid_map.origin_y) / res)
        lines_y = grid_map.origin_y + res * np.arange(j_first, j_last + 1)
        ts.extend((lines_y - y0) / dy)

    t = np.unique(np.clip(ts, 0.0, 1.0))       # sorted, no duplicates
    if len(t) > 1:
        mid = (t[:-1] + t[1:]) / 2              # one point inside each cell
    else:
        mid = t                                 # p == q
    return bool(np.all(grid_map.is_free(x0 + mid * dx, y0 + mid * dy)))


def connect_neighbors(grid_map, points, k, max_dist):
    """Build the roadmap graph.

    Returns (graph, n_edges): graph[i] = [(j, length), ...] (undirected).
    For each point: distances to all other points, take the k nearest that are
    within max_dist, skip pairs already checked, keep edges that pass edge_is_free.
    """
    n = len(points)
    graph = [[] for _ in range(n)]
    checked = set()
    n_edges = 0
    for i in range(n):
        dist = np.hypot(points[:, 0] - points[i, 0], points[:, 1] - points[i, 1])
        dist[i] = np.inf                        # not a neighbour of itself
        nearest = np.argsort(dist)[:k]
        for j in nearest:
            j = int(j)
            if dist[j] > max_dist:
                break                           # sorted: the rest are farther
            pair = (min(i, j), max(i, j))
            if pair in checked:
                continue
            checked.add(pair)
            if edge_is_free(grid_map, points[i], points[j]):
                length = float(dist[j])
                graph[i].append((j, length))
                graph[j].append((i, length))
                n_edges += 1
    return graph, n_edges


# --------------------------------------------------------------------------- #
# 3. A*
# --------------------------------------------------------------------------- #
def astar(graph, points, start_idx, goal_idx):
    """Shortest path on the roadmap.

    cost = Euclidean edge length, heuristic = Euclidean distance to goal.
    Returns list of node indices start -> goal, or None if no path.

    f = g + h. Euclidean h is admissible and consistent (triangle inequality),
    so when a node is popped its g is final -> closed nodes are never reopened,
    and the result is the shortest path IN THIS ROADMAP.
    """
    goal_xy = points[goal_idx]

    def h(i):
        return float(np.hypot(points[i, 0] - goal_xy[0], points[i, 1] - goal_xy[1]))

    g = {start_idx: 0.0}             # best known cost from start
    parent = {start_idx: None}       # for path reconstruction
    open_heap = [(h(start_idx), start_idx)]   # (f, node), smallest f first
    closed = set()

    while open_heap:
        _, u = heapq.heappop(open_heap)
        if u in closed:
            continue                 # old heap entry; a better one was already handled
        if u == goal_idx:            # stop when the goal is POPPED, not when first seen
            path = []
            while u is not None:
                path.append(u)
                u = parent[u]
            return path[::-1]
        closed.add(u)
        for v, w in graph[u]:
            if v in closed:
                continue
            g_new = g[u] + w
            if g_new < g.get(v, np.inf):     # first time seen, or a shorter way
                g[v] = g_new
                parent[v] = u
                heapq.heappush(open_heap, (g_new + h(v), v))
    return None                      # open set empty: goal not reachable


# --------------------------------------------------------------------------- #
# 4. Plan = sample + connect + A*, with finite retries
# --------------------------------------------------------------------------- #
def plan(cspace, start, goal, seed, n_samples, k, max_dist, max_attempts):
    """Return (path as (m x 2) array or None, stats dict).

    Add start and goal to the sampled points BEFORE connect_neighbors.
    If no path: retry with more samples, up to max_attempts.
    stats: attempts, samples, nodes, edges, planning time, path length,
    plus the last roadmap (points, graph) for figures and RViz.

    Attempt a uses rng seed (seed * 100 + a) -> every attempt is reproducible.
    Samples double each attempt, so the total budget is finite.
    """
    t0 = time.perf_counter()
    stats = dict(seed=seed, k=k, max_dist=max_dist, attempts=0, samples=0,
                 nodes=0, edges=0, length=None, points=np.empty((0, 2)), graph=[])

    # start/goal inside an inflated obstacle -> no planning possible at all
    for name, xy in (('start', start), ('goal', goal)):
        if not cspace.is_free(*xy):
            stats['reason'] = f'{name} is inside a configuration-space obstacle'
            stats['time'] = time.perf_counter() - t0
            return None, stats

    path = None
    n = n_samples
    for attempt in range(max_attempts):
        rng = np.random.default_rng(seed * 100 + attempt)
        samples = sample_points(cspace, n, rng)
        # start and goal are the last two points, connected like any other point
        points = np.vstack([samples, [start], [goal]])
        start_idx, goal_idx = len(points) - 2, len(points) - 1
        graph, n_edges = connect_neighbors(cspace, points, k, max_dist)
        idx = astar(graph, points, start_idx, goal_idx)
        stats.update(attempts=attempt + 1, samples=n, nodes=len(points),
                     edges=n_edges, points=points, graph=graph)
        if idx is not None:
            path = points[idx]
            stats['length'] = float(np.sum(np.hypot(*np.diff(path, axis=0).T)))
            break
        n *= 2  # retry with more samples

    if path is None:
        stats['reason'] = (f'no roadmap path after {stats["attempts"]} attempts '
                           f'(last attempt: {stats["samples"]} samples)')
    stats['time'] = time.perf_counter() - t0
    return path, stats


def save_figure(raw_map, cspace, path, stats, start, goal, filename):
    """Raw map vs C-space, samples, edges, start/goal and path (if any).

    raw_map, cspace: Map objects. path, stats: as returned by plan().
    imshow(..., origin='lower', extent=...) so axes are metres and match Gazebo.
    For a no-path run the roadmap is drawn WITHOUT a fabricated route.
    """
    import matplotlib
    matplotlib.use('Agg')  # write a file, no window needed
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection

    extent = (raw_map.origin_x, raw_map.x_max, raw_map.origin_y, raw_map.y_max)
    fig, (ax_raw, ax_cs) = plt.subplots(1, 2, figsize=(14, 5.8))

    # left: physical map, not inflated
    ax_raw.imshow(raw_map.occupied, origin='lower', extent=extent, cmap='gray_r')
    ax_raw.set_title('Physical map (raw, not inflated)')

    # right: 0 = free, 1 = inflation band, 2 = original obstacle
    layers = np.where(raw_map.occupied, 2, np.where(cspace.occupied, 1, 0))
    ax_cs.imshow(layers, origin='lower', extent=extent, cmap='Greys', vmin=0, vmax=2.5)
    ax_cs.set_title('C-space (dark = physical, grey = 0.30 m inflation) + PRM')

    points, graph = stats['points'], stats['graph']
    segments = [(points[i], points[j]) for i, nb in enumerate(graph) for j, _ in nb if i < j]
    if segments:
        ax_cs.add_collection(LineCollection(segments, colors='tab:blue',
                                            linewidths=0.3, alpha=0.35))
    if len(points):
        ax_cs.plot(points[:, 0], points[:, 1], '.', ms=2, color='tab:blue', label='samples')

    if path is not None:
        ax_cs.plot(path[:, 0], path[:, 1], '-o', color='tab:red', lw=2, ms=4,
                   label=f'A* path ({stats["length"]:.2f} m)')
    else:
        ax_cs.text(extent[0] + 0.2, extent[3] - 0.45, 'no roadmap path found',
                   color='tab:red', fontsize=12, weight='bold',
                   bbox=dict(facecolor='white', alpha=0.85, edgecolor='tab:red'))

    for ax in (ax_raw, ax_cs):
        ax.plot(*start, 'o', color='tab:green', ms=9, label='start')
        ax.plot(*goal, '*', color='tab:purple', ms=14, label='goal')
        ax.set_xlim(extent[0], extent[1])
        ax.set_ylim(extent[2], extent[3])
        ax.set_aspect('equal')
        ax.set_xlabel('map X (m)')
        ax.set_ylabel('map Y (m)')
    ax_cs.legend(loc='lower right', fontsize=8)

    result = (f'path {stats["length"]:.2f} m' if path is not None
              else f'NO PATH: {stats.get("reason", "")}')
    fig.suptitle(f'seed={stats["seed"]}  attempts={stats["attempts"]}  samples={stats["samples"]}  '
                 f'k={stats["k"]}  max_dist={stats["max_dist"]}  nodes={stats["nodes"]}  '
                 f'edges={stats["edges"]}  time={stats.get("time", 0):.2f}s  |  {result}',
                 fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(filename, dpi=150, bbox_inches='tight')
    plt.close(fig)


# --------------------------------------------------------------------------- #
# 5. ROS: input, output, execution
# --------------------------------------------------------------------------- #
def run_ros(seed, n_samples, k, max_dist, max_attempts, figure='', hold=5.0, ros_args=None):
    """
    - node with use_sim_time=True
    - subscribe /map, /hw02/start, /hw02/goal with MAP_QOS (transient-local)
    - publish /hw02/cspace, /hw02/roadmap, /hw02/planned_path, /hw02/planner_status
    - statuses: planning, path_found, executing, completed, no_path_found, failed
    - path: go_to each waypoint, wait for success before the next, stop on failure
    - no path: publish no_path_found, do not move, stay alive >= 3 sim seconds
    - always robot.cancel() on exit
    Returns a process exit code (0 = ok).
    """
    # ROS imports live here, so the planning code above runs without ROS installed
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import Point, PoseStamped
    from nav_msgs.msg import OccupancyGrid, Path
    from std_msgs.msg import Bool, String
    from visualization_msgs.msg import Marker, MarkerArray
    from hw02_sim.map_server import MAP_QOS          # reliable + transient-local
    from hw02_sim.robot_client import RobotClient

    # ---- 1. setup ------------------------------------------------------------
    rclpy.init(args=ros_args)
    node = rclpy.create_node('hw02_planner', parameter_overrides=[
        Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    log = node.get_logger()
    robot = RobotClient(node)
    future = None
    state = dict(map=None, start=None, goal=None, pose=None, pose_time=0.0, collision=False)

    def xy(msg):
        return (msg.pose.position.x, msg.pose.position.y)

    def on_pose(msg):
        state['pose'], state['pose_time'] = xy(msg), time.monotonic()

    def on_collision(msg):
        state['collision'] |= msg.data                # latched: once True stays True

    node.create_subscription(OccupancyGrid, '/map', lambda m: state.update(map=m), MAP_QOS)
    node.create_subscription(PoseStamped, '/hw02/start', lambda m: state.update(start=xy(m)), MAP_QOS)
    node.create_subscription(PoseStamped, '/hw02/goal', lambda m: state.update(goal=xy(m)), MAP_QOS)
    node.create_subscription(PoseStamped, '/hw02/robot_pose', on_pose, 10)
    node.create_subscription(Bool, '/hw02/collision', on_collision, 10)

    pub_cspace = node.create_publisher(OccupancyGrid, '/hw02/cspace', MAP_QOS)
    pub_roadmap = node.create_publisher(MarkerArray, '/hw02/roadmap', MAP_QOS)
    pub_path = node.create_publisher(Path, '/hw02/planned_path', MAP_QOS)
    pub_status = node.create_publisher(String, '/hw02/planner_status', MAP_QOS)

    def set_status(text):
        pub_status.publish(String(data=text))
        log.info(f'status: {text}')

    def wait(condition, seconds):
        """Keep spinning (callbacks keep running) until condition() or timeout."""
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def stay_alive(sim_seconds, wall_cap=60.0):
        """Stay alive for sim_seconds of SIMULATED time (node clock = /clock)."""
        t0 = node.get_clock().now()
        wait(lambda: (node.get_clock().now() - t0).nanoseconds * 1e-9 >= sim_seconds, wall_cap)

    # ---- 3. output messages ---------------------------------------------------
    def publish_results(map_msg, cspace, path, stats):
        stamp = node.get_clock().now().to_msg()

        cs = OccupancyGrid()
        cs.header.frame_id, cs.header.stamp = 'map', stamp
        cs.info = map_msg.info                         # same metadata as the raw map
        cs.data = np.where(cspace.occupied, 100, 0).astype(np.int8).ravel().tolist()
        pub_cspace.publish(cs)

        points, graph = stats['points'], stats['graph']
        samples = Marker(ns='samples', id=0, type=Marker.POINTS, action=Marker.ADD)
        samples.scale.x = samples.scale.y = 0.04
        samples.color.b, samples.color.a = 1.0, 1.0
        samples.points = [Point(x=float(px), y=float(py)) for px, py in points]
        edges = Marker(ns='edges', id=1, type=Marker.LINE_LIST, action=Marker.ADD)
        edges.scale.x = 0.005
        edges.color.g, edges.color.b, edges.color.a = 0.6, 1.0, 0.5
        for i, neighbours in enumerate(graph):
            for j, _ in neighbours:
                if i < j:                              # each undirected edge once
                    edges.points += [Point(x=float(points[i][0]), y=float(points[i][1])),
                                     Point(x=float(points[j][0]), y=float(points[j][1]))]
        for m in (samples, edges):
            m.header.frame_id, m.header.stamp = 'map', stamp
            m.pose.orientation.w = 1.0
        pub_roadmap.publish(MarkerArray(markers=[samples, edges]))

        route = Path()
        route.header.frame_id, route.header.stamp = 'map', stamp
        if path is not None:                           # empty Path when there is no route
            for px, py in path:
                pose = PoseStamped()
                pose.header = route.header
                pose.pose.position.x, pose.pose.position.y = float(px), float(py)
                pose.pose.orientation.w = 1.0
                route.poses.append(pose)
        pub_path.publish(route)

    try:
        # ---- 2. planning ------------------------------------------------------
        set_status('planning')
        if not wait(lambda: None not in (state['map'], state['start'], state['goal']), 30):
            log.error('map/start/goal not received within 30 s (simulation running? sourced?)')
            set_status('failed')
            return 1
        map_msg, start, goal = state['map'], state['start'], state['goal']
        raw = Map.from_msg(map_msg)
        cspace = inflate(raw, PLANNING_RADIUS)
        path, stats = plan(cspace, start, goal, seed, n_samples, k, max_dist, max_attempts)
        log.info(f'seed={seed} attempts={stats["attempts"]} samples={stats["samples"]} '
                 f'nodes={stats["nodes"]} edges={stats["edges"]} time={stats["time"]:.2f}s '
                 + (f'length={stats["length"]:.2f} m waypoints={len(path)}' if path is not None
                    else f'NO PATH: {stats.get("reason")}'))
        publish_results(map_msg, cspace, path, stats)
        if figure:
            save_figure(raw, cspace, path, stats, start, goal, figure)
            log.info(f'figure saved: {figure}')

        # ---- 4. decide ------------------------------------------------------------
        if path is None:
            set_status('no_path_found')                # never move toward a disconnected goal
            stay_alive(hold)
            return 0

        set_status('path_found')
        if not wait(lambda: robot.ready() and state['pose'] is not None
                    and time.monotonic() - state['pose_time'] < 1.0, 30):
            log.error('movement helper or fresh robot pose not available')
            set_status('failed')
            return 1

        # ---- 5. execute waypoints one by one ----------------------------------
        set_status('executing')
        waypoints = path[1:]                           # path[0] is the start pose
        for n, (wx, wy) in enumerate(waypoints, start=1):
            future = robot.go_to(float(wx), float(wy))
            done = wait(future.done, 135)
            if not done or not future.result().success or state['collision']:
                reason = (future.result().message if done else 'no result in time')
                if state['collision']:
                    reason += ' (collision reported)'
                log.error(f'waypoint {n}/{len(waypoints)} ({wx:.2f}, {wy:.2f}) failed: {reason}')
                set_status('failed')
                return 1
            log.info(f'waypoint {n}/{len(waypoints)} reached ({wx:.2f}, {wy:.2f})')
        set_status('completed')
        stay_alive(hold)                               # observer checks 2 s stationary
        return 0

    except (KeyboardInterrupt, ExternalShutdownException):
        return 1
    finally:
        # ---- 6. cleanup: stop any pending movement ------------------------------
        robot.cancel()
        wait(lambda: future is None or future.done(), 2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# --------------------------------------------------------------------------- #
def main():
    import argparse
    import sys
    parser = argparse.ArgumentParser(description='HW2 planner: C-space, PRM, A*')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--samples', type=int, default=600, help='samples on the first attempt')
    parser.add_argument('--k', type=int, default=15, help='nearest neighbours per point')
    parser.add_argument('--max-dist', type=float, default=1.5, help='max edge length (m)')
    parser.add_argument('--attempts', type=int, default=3, help='attempts; samples double each time')
    parser.add_argument('--figure', default='', help='save a PNG figure to this path')
    parser.add_argument('--hold', type=float, default=5.0, help='sim seconds to stay alive at the end')
    parser.add_argument('--offline', default='', help='raw_map.npz from read_map.py: plan without ROS')
    parser.add_argument('--start', type=float, nargs=2, default=(1.0, 3.0), help='offline only')
    parser.add_argument('--goal', type=float, nargs=2, default=(7.0, 3.0), help='offline only')

    try:                                   # strip --ros-args ... if ROS is installed
        from rclpy.utilities import remove_ros_args
        own_args = remove_ros_args(sys.argv)[1:]
    except ImportError:
        own_args = sys.argv[1:]
    args = parser.parse_args(own_args)

    if not args.offline:
        return run_ros(args.seed, args.samples, args.k, args.max_dist, args.attempts,
                       args.figure, args.hold, ros_args=sys.argv)

    # offline: NPZ -> Map -> inflate -> plan -> figure
    data = np.load(args.offline)
    raw = Map(data['data'], float(data['resolution']), data['origin'])
    cspace = inflate(raw, PLANNING_RADIUS)
    start, goal = tuple(args.start), tuple(args.goal)
    path, stats = plan(cspace, start, goal, args.seed, args.samples, args.k,
                       args.max_dist, args.attempts)
    print(f'seed={args.seed} attempts={stats["attempts"]} samples={stats["samples"]} '
          f'nodes={stats["nodes"]} edges={stats["edges"]} time={stats["time"]:.2f}s '
          + (f'length={stats["length"]:.2f} m waypoints={len(path)}' if path is not None
             else f'NO PATH: {stats.get("reason")}'))
    if args.figure:
        save_figure(raw, cspace, path, stats, start, goal, args.figure)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
