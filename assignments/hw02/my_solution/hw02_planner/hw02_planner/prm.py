"""Probabilistic Roadmap (PRM).

1. Sample random points; keep the ones that are free in configuration space.
2. Join each point to its nearest neighbours with straight edges, but only if
   the WHOLE edge stays in free configuration space (see `edge_is_free`).

Node 0 is always the start and node 1 is always the goal, so they are
connected by exactly the same rules as the random samples.
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial import cKDTree

from .grid import GridMap

START, GOAL = 0, 1


@dataclass
class Roadmap:
    nodes: np.ndarray                                 # shape (N, 2): x, y of every node
    neighbours: dict = field(default_factory=dict)    # node -> list of (other node, edge length)

    def add_edge(self, a, b):
        length = float(np.linalg.norm(self.nodes[a] - self.nodes[b]))
        self.neighbours.setdefault(a, []).append((b, length))
        self.neighbours.setdefault(b, []).append((a, length))

    def edges(self):
        """Every edge once, as (a, b) with a < b."""
        return [(a, b) for a, linked in self.neighbours.items() for b, _ in linked if a < b]


def edge_is_free(cspace: GridMap, a, b):
    """Reject a segment if it touches any occupied or out-of-bounds cell.

    Grid-line intersections divide the segment into pieces inside single cells.
    Check their midpoints and all cells adjacent to each intersection. This also
    checks both sides of an edge along a grid line and all four cells at a corner.
    """
    start = (np.asarray(a, dtype=float) - [cspace.origin_x, cspace.origin_y]) / cspace.resolution
    end = (np.asarray(b, dtype=float) - [cspace.origin_x, cspace.origin_y]) / cspace.resolution
    if not (np.isfinite(start).all() and np.isfinite(end).all()):
        return False
    if not (0 <= start[0] < cspace.columns and 0 <= end[0] < cspace.columns and
            0 <= start[1] < cspace.rows and 0 <= end[1] < cspace.rows):
        return False
    delta = end - start
    crossings = [np.array([0.0, 1.0])]
    for initial, final, change in zip(start, end, delta):
        if change != 0:
            lines = np.arange(np.floor(min(initial, final)) + 1,
                              np.ceil(max(initial, final)))
            crossings.append((lines - initial) / change)
    times = np.sort(np.concatenate(crossings))
    times = np.concatenate((times, (times[:-1] + times[1:]) / 2))
    points = start + times[:, None] * delta

    # Snap numerical round-off at grid lines before considering adjacent cells.
    nearest = np.rint(points)
    on_line = np.abs(points - nearest) <= 1e-10
    points = np.where(on_line, nearest, points)
    cells = np.floor(points).astype(int)
    for x_offset in (0, 1):
        columns = cells[:, 0] - (on_line[:, 0] & bool(x_offset))
        for y_offset in (0, 1):
            rows = cells[:, 1] - (on_line[:, 1] & bool(y_offset))
            inside = (rows >= 0) & (rows < cspace.rows) & (columns >= 0) & (columns < cspace.columns)
            if not inside.all() or cspace.occupied[rows, columns].any():
                return False
    return True


def sample_free_points(cspace: GridMap, count, rng):
    """Draw `count` uniform random points in the map and keep only the free ones."""
    (x_min, x_max), (y_min, y_max) = cspace.x_range, cspace.y_range
    points = rng.uniform([x_min, y_min], [x_max, y_max], size=(count, 2))
    return points[cspace.is_free(points[:, 0], points[:, 1])]


def build_roadmap(cspace: GridMap, start, goal, sample_count, rng,
                  neighbours_per_node=16, max_edge_length=1.5):
    """Sample, then connect every node to up to k nearest neighbours within max_edge_length."""
    samples = sample_free_points(cspace, sample_count, rng)
    nodes = np.vstack([start, goal, samples])
    roadmap = Roadmap(nodes=nodes)

    tree = cKDTree(nodes)
    # k + 1 because the closest "neighbour" of a node is the node itself.
    distances, indices = tree.query(nodes, k=neighbours_per_node + 1,
                                    distance_upper_bound=max_edge_length)
    already_checked = set()
    for a in range(len(nodes)):
        for distance, b in zip(distances[a], indices[a]):
            if b == a or not np.isfinite(distance):   # itself, or no neighbour in range
                continue
            pair = (min(a, b), max(a, b))
            if pair in already_checked:
                continue
            already_checked.add(pair)
            if edge_is_free(cspace, nodes[a], nodes[b]):
                roadmap.add_edge(a, b)
    return roadmap
