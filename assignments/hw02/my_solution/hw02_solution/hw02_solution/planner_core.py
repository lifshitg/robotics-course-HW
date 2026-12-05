"""Pure planning core for HW2: configuration space, PRM and A*.

No ROS imports here, so the whole pipeline can be tested offline on a numpy grid.

Conventions
-----------
* ``grid[row, col]`` with row <-> Y and col <-> X (same as OccupancyGrid row-major data).
* World point (x, y) lies in cell col = floor((x - ox) / res), row = floor((y - oy) / res).
* A cell of the C-space grid is *occupied* if ANY point inside it is in collision, i.e. a
  disk of radius R centred anywhere in the cell can touch an occupied raw cell.  A
  continuous configuration is therefore free iff the C-space cell that contains it is free
  (conservative, never optimistic).
"""
from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field

import numpy as np
from scipy.ndimage import binary_dilation, label
from scipy.spatial import cKDTree


# ----------------------------------------------------------------------------- C-space
@dataclass
class GridInfo:
    resolution: float
    width: int
    height: int
    origin_x: float = 0.0
    origin_y: float = 0.0

    @property
    def x_max(self):
        return self.origin_x + self.width * self.resolution

    @property
    def y_max(self):
        return self.origin_y + self.height * self.resolution


def raw_occupied(data, info: GridInfo) -> np.ndarray:
    """OccupancyGrid data -> bool grid. Anything that is not exactly 0 (free) is occupied,
    so unknown (-1) and partial probabilities count as obstacles."""
    grid = np.asarray(data, dtype=np.int16).reshape(info.height, info.width)
    return grid != 0


def inflation_kernel(radius: float, res: float) -> np.ndarray:
    """Cell offsets (di, dj) such that some point of the centre cell is within ``radius``
    of some point of the offset cell.  Square-to-square distance between two cells whose
    centres differ by (di, dj) cells is res * hypot(max(|di|-1, 0), max(|dj|-1, 0))."""
    k = int(math.ceil(radius / res)) + 1
    d = np.arange(-k, k + 1)
    di, dj = np.meshgrid(d, d, indexing='ij')
    gap = res * np.hypot(np.maximum(np.abs(di) - 1, 0), np.maximum(np.abs(dj) - 1, 0))
    return gap <= radius + 1e-9


def build_cspace(raw: np.ndarray, info: GridInfo, radius: float) -> np.ndarray:
    """Inflate occupied cells (walls, pillars, unknown) by the planning radius.
    Cells beyond the map edge are treated as occupied (border_value=1)."""
    return binary_dilation(raw, structure=inflation_kernel(radius, info.resolution),
                           border_value=1)


# ----------------------------------------------------------------------------- checks
class CollisionChecker:
    def __init__(self, cspace: np.ndarray, info: GridInfo):
        self.c = cspace
        self.info = info
        self.res = info.resolution

    def cell(self, x, y):
        return (int(math.floor((y - self.info.origin_y) / self.res)),
                int(math.floor((x - self.info.origin_x) / self.res)))

    def inside(self, x, y):
        return (self.info.origin_x <= x < self.info.x_max and
                self.info.origin_y <= y < self.info.y_max)

    def point_free(self, x, y) -> bool:
        if not (math.isfinite(x) and math.isfinite(y)) or not self.inside(x, y):
            return False
        r, c = self.cell(x, y)
        return not self.c[r, c]

    def segment_cells(self, p, q):
        """Every grid cell the segment p->q passes through (exact grid traversal,
        Amanatides & Woo).  When the segment crosses a cell corner exactly, both
        side-neighbours are also returned (supercover), so nothing is skipped."""
        res, ox, oy = self.res, self.info.origin_x, self.info.origin_y
        x0, y0 = (p[0] - ox) / res, (p[1] - oy) / res
        x1, y1 = (q[0] - ox) / res, (q[1] - oy) / res
        cx, cy = int(math.floor(x0)), int(math.floor(y0))
        ex, ey = int(math.floor(x1)), int(math.floor(y1))
        dx, dy = x1 - x0, y1 - y0
        sx = 1 if dx > 0 else -1
        sy = 1 if dy > 0 else -1
        tdx = abs(1.0 / dx) if dx != 0 else math.inf
        tdy = abs(1.0 / dy) if dy != 0 else math.inf
        tmx = ((cx + (sx > 0)) - x0) / dx if dx != 0 else math.inf
        tmy = ((cy + (sy > 0)) - y0) / dy if dy != 0 else math.inf
        cells = [(cy, cx)]
        n = abs(ex - cx) + abs(ey - cy)
        for _ in range(n):
            if abs(tmx - tmy) < 1e-12:            # passes exactly through a corner
                cells.append((cy, cx + sx))
                cells.append((cy + sy, cx))
                cx += sx; cy += sy
                tmx += tdx; tmy += tdy
                n -= 1
            elif tmx < tmy:
                cx += sx; tmx += tdx
            else:
                cy += sy; tmy += tdy
            cells.append((cy, cx))
            if (cy, cx) == (ey, ex):
                break
        return cells

    def edge_free(self, p, q) -> bool:
        """Whole edge must stay inside the map and touch no occupied C-space cell."""
        if not (self.point_free(*p) and self.point_free(*q)):
            return False
        h, w = self.c.shape
        for r, c in self.segment_cells(p, q):
            if not (0 <= r < h and 0 <= c < w) or self.c[r, c]:
                return False
        return True


# ----------------------------------------------------------------------------- PRM + A*
@dataclass
class PRMParams:
    seed: int = 0
    n_initial: int = 600          # samples in the first round
    n_per_retry: int = 600        # extra samples added in every retry round
    max_retries: int = 4          # => at most 600 + 4*600 = 3000 samples
    k_neighbors: int = 15         # k-nearest candidates per node
    max_edge_len: float = 1.5     # metres; longer candidate edges are not tried
    max_attempts_factor: int = 50  # rejection-sampling attempts per requested sample
    shortcut: bool = True         # collision-checked shortcutting of the A* result
    bridge_fraction: float = 0.3  # share of samples drawn with the bridge test
    bridge_sigma: float = 0.25    # metres, std of the bridge half-length


@dataclass
class PlanResult:
    success: bool
    reason: str
    path: list = field(default_factory=list)        # [(x, y), ...] incl. start & goal
    raw_path: list = field(default_factory=list)    # A* result before shortcutting
    nodes: np.ndarray = None
    edges: list = field(default_factory=list)       # [(i, j)]
    rounds: int = 0
    samples: int = 0
    plan_time: float = 0.0
    path_length: float = 0.0
    raw_path_length: float = 0.0
    grid_connected: bool | None = None              # diagnostic only


def path_length(path):
    return float(sum(math.dist(a, b) for a, b in zip(path, path[1:])))


def astar(nodes, adj, s, g):
    """A* on the roadmap. Cost = Euclidean edge length, heuristic = Euclidean distance
    to goal (admissible and consistent => first pop of goal is optimal on the graph)."""
    h = lambda i: math.dist(nodes[i], nodes[g])
    gcost = {s: 0.0}
    parent = {s: None}
    openq = [(h(s), 0.0, s)]
    closed = set()
    while openq:
        f, gc, u = heapq.heappop(openq)
        if u in closed:
            continue
        if u == g:
            out = []
            while u is not None:
                out.append(u); u = parent[u]
            return out[::-1], gc
        closed.add(u)
        for v, w in adj[u]:
            ng = gc + w
            if v not in closed and ng < gcost.get(v, math.inf):
                gcost[v] = ng
                parent[v] = u
                heapq.heappush(openq, (ng + h(v), ng, v))
    return None, math.inf


def shortcut_path(path, checker):
    """Greedy: from each waypoint jump to the farthest later waypoint reachable by a
    collision-free straight edge.  Only removes waypoints, never invents new ones."""
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not checker.edge_free(path[i], path[j]):
            j -= 1
        out.append(path[j]); i = j
    return out


class PRMPlanner:
    def __init__(self, cspace, info: GridInfo, params: PRMParams):
        self.checker = CollisionChecker(cspace, info)
        self.info = info
        self.p = params
        self.rng = np.random.default_rng(params.seed)
        self.nodes = np.zeros((0, 2))
        self.edges = set()

    def _uniform(self):
        return (self.rng.uniform(self.info.origin_x, self.info.x_max),
                self.rng.uniform(self.info.origin_y, self.info.y_max))

    def _bridge(self):
        """Bridge test (Hsu et al. 2003): q1 and q2 both in collision, midpoint free
        => the midpoint very likely lies in a narrow passage.  Returns None on failure."""
        free = self.checker.point_free
        q1 = self._uniform()
        if free(*q1):
            return None
        q2 = (q1[0] + self.rng.normal(0, self.p.bridge_sigma),
              q1[1] + self.rng.normal(0, self.p.bridge_sigma))
        if free(*q2):
            return None
        m = ((q1[0] + q2[0]) / 2, (q1[1] + q2[1]) / 2)
        return m if free(*m) else None

    def _sample(self, n):
        n_bridge = int(round(n * self.p.bridge_fraction))
        out, attempts = [], 0
        budget = n * self.p.max_attempts_factor
        while len(out) < n_bridge and attempts < budget:   # narrow-passage samples
            attempts += 1
            m = self._bridge()
            if m is not None:
                out.append(m)
        attempts = 0
        while len(out) < n and attempts < budget:          # uniform free samples
            attempts += 1
            q = self._uniform()
            if self.checker.point_free(*q):
                out.append(q)
        return np.array(out).reshape(-1, 2)

    def _connect(self, idx_new):
        tree = cKDTree(self.nodes)
        k = min(self.p.k_neighbors + 1, len(self.nodes))
        for i in idx_new:
            dists, nbrs = tree.query(self.nodes[i], k=k,
                                     distance_upper_bound=self.p.max_edge_len)
            for d, j in zip(np.atleast_1d(dists), np.atleast_1d(nbrs)):
                if not math.isfinite(d) or j == i:
                    continue
                e = (min(i, j), max(i, j))
                if e in self.edges:
                    continue
                if self.checker.edge_free(self.nodes[i], self.nodes[j]):
                    self.edges.add(e)

    def _query(self, start, goal):
        """Temporarily attach start/goal to their k nearest roadmap nodes and run A*."""
        n = len(self.nodes)
        allnodes = np.vstack([self.nodes, start, goal])
        s, g = n, n + 1
        adj = [[] for _ in range(n + 2)]
        for i, j in self.edges:
            w = math.dist(allnodes[i], allnodes[j])
            adj[i].append((j, w)); adj[j].append((i, w))
        extra = []
        if n:
            tree = cKDTree(self.nodes)
            k = min(self.p.k_neighbors, n)
            for t in (s, g):
                dists, nbrs = tree.query(allnodes[t], k=k,
                                         distance_upper_bound=self.p.max_edge_len)
                for d, j in zip(np.atleast_1d(dists), np.atleast_1d(nbrs)):
                    if math.isfinite(d) and self.checker.edge_free(allnodes[t], allnodes[j]):
                        adj[t].append((j, d)); adj[j].append((t, d)); extra.append((t, j))
        ids, cost = astar(allnodes, adj, s, g)
        return ids, allnodes, extra

    def plan(self, start, goal) -> PlanResult:
        t0 = time.perf_counter()
        start, goal = tuple(map(float, start)), tuple(map(float, goal))
        res = PlanResult(False, '')
        for name, pt in (('start', start), ('goal', goal)):
            if not self.checker.point_free(*pt):
                res.reason = f'{name} {pt} is in collision in configuration space'
                res.plan_time = time.perf_counter() - t0
                return res
        ids = None
        for rnd in range(self.p.max_retries + 1):
            n_new = self.p.n_initial if rnd == 0 else self.p.n_per_retry
            new = self._sample(n_new)
            first = len(self.nodes)
            self.nodes = np.vstack([self.nodes, new])
            self._connect(range(first, len(self.nodes)))
            ids, allnodes, extra = self._query(start, goal)
            res.rounds = rnd + 1
            if ids is not None:
                break
        res.nodes, res.samples = self.nodes, len(self.nodes)
        res.edges = sorted(self.edges)
        if ids is None:
            res.reason = (f'no roadmap path after {res.rounds} rounds / '
                          f'{res.samples} samples')
            res.plan_time = time.perf_counter() - t0
            return res
        raw = [tuple(map(float, allnodes[i])) for i in ids]
        res.raw_path, res.raw_path_length = raw, path_length(raw)
        res.path = shortcut_path(raw, self.checker) if self.p.shortcut else raw
        res.path_length = path_length(res.path)
        res.success, res.reason = True, 'path found'
        res.plan_time = time.perf_counter() - t0
        return res


def grid_connected(cspace, info, start, goal) -> bool:
    """Diagnostic only (NOT used to decide anything): are start and goal in the same
    4-connected free component of the C-space grid?  Helps tell 'room really blocked'
    from 'PRM sampling budget too small'."""
    lab, _ = label(~cspace)
    ck = CollisionChecker(cspace, info)
    a, b = lab[ck.cell(*start)], lab[ck.cell(*goal)]
    return bool(a != 0 and a == b)
