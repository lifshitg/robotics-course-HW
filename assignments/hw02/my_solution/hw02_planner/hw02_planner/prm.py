"""Build a PRM with Euclidean costs and collision-checked edges."""

from dataclasses import dataclass
from math import isfinite

import numpy as np
from scipy.spatial import cKDTree

from .collision import edge_is_free

Point = tuple[float, float]


class InvalidQuery(ValueError):
    """Start or goal is not a free configuration."""


@dataclass
class Roadmap:
    """Start and goal are nodes 0 and 1. Adjacency maps node IDs to costs."""

    points: list[Point]
    adjacency: list[dict[int, float]]


def build_roadmap(
    blocked: np.ndarray,
    start: Point,
    goal: Point,
    *,
    origin: Point,
    resolution: float,
    sample_count: int = 1500,
    neighbor_count: int = 30,
    max_edge_length: float = 1.0,
    seed: int = 0,
) -> Roadmap:
    """Sample free cell centers and connect nearby nodes with legal edges."""
    if sample_count < 0 or neighbor_count < 1:
        raise ValueError('Sample count must be nonnegative and neighbor count must be positive')
    if not isfinite(max_edge_length) or max_edge_length <= 0.0:
        raise ValueError('Maximum edge length must be positive and finite')

    for point in (start, goal):
        if not edge_is_free(blocked, point, point, origin=origin, resolution=resolution):
            raise InvalidQuery('Start and goal must both be free configurations')

    free_cells = np.flatnonzero(blocked == 0)
    rng = np.random.default_rng(seed)
    chosen = rng.choice(free_cells, size=min(sample_count, free_cells.size), replace=False)
    rows, columns = np.unravel_index(chosen, blocked.shape)
    x = origin[0] + (columns + 0.5) * resolution
    y = origin[1] + (rows + 0.5) * resolution
    targets = {start, goal}
    points = [start, goal]
    points.extend(point for point in zip(x.tolist(), y.tolist()) if point not in targets)

    adjacency: list[dict[int, float]] = [{} for _ in points]
    distances, candidates = cKDTree(points).query(points, k=min(neighbor_count + 1, len(points)))
    checked: set[tuple[int, int]] = set()

    for source, (near_distances, near_nodes) in enumerate(zip(distances, candidates)):
        for cost, candidate in zip(near_distances, near_nodes):
            target = int(candidate)
            if source == target or cost > max_edge_length:
                continue

            pair = (min(source, target), max(source, target))
            if pair in checked:
                continue
            checked.add(pair)
            if edge_is_free(
                blocked, points[source], points[target], origin=origin, resolution=resolution
            ):
                adjacency[source][target] = float(cost)
                adjacency[target][source] = float(cost)

    return Roadmap(points, adjacency)
