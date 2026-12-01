"""ROS-independent grid geometry, finite PRM construction and A*."""
from dataclasses import dataclass
import heapq
import math
import time

import numpy as np
from scipy.ndimage import binary_dilation
from scipy.spatial import cKDTree


@dataclass
class Grid:
    occupied: np.ndarray
    resolution: float
    origin: tuple[float, float] = (0.0, 0.0)
    yaw: float = 0.0

    def __post_init__(self):
        self.occupied = np.asarray(self.occupied) != 0
        if self.occupied.ndim != 2 or not all(self.occupied.shape):
            raise ValueError('Map must be a nonempty two-dimensional array')
        if not all(math.isfinite(v) for v in (*self.origin, self.yaw, self.resolution)):
            raise ValueError('Map geometry must be finite')
        if self.resolution <= 0:
            raise ValueError('Map resolution must be positive')

    def to_grid(self, points):
        points = np.asarray(points, dtype=float) - self.origin
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return points @ np.array([[c, -s], [s, c]]) / self.resolution

    def to_world(self, points):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.asarray(points) @ np.array([[c, s], [-s, c]]) * self.resolution + self.origin

    def point_free(self, point):
        return self.segment_free(point, point)

    def segment_free(self, start, end):
        """Check the closed supercover, including both sides of grid lines."""
        endpoints = self.to_grid([start, end])
        if not np.isfinite(endpoints).all():
            return False
        height, width = self.occupied.shape
        if np.any(endpoints <= 0) or np.any(endpoints >= [width, height]):
            return False
        delta = endpoints[1] - endpoints[0]
        crossings = [np.array([0.0, 1.0])]
        for axis in (0, 1):
            if abs(delta[axis]) > 1e-12:
                low, high = sorted(endpoints[:, axis])
                lines = np.arange(math.floor(low) + 1, math.ceil(high))
                crossings.append((lines - endpoints[0, axis]) / delta[axis])
        times = np.unique(np.concatenate(crossings))
        times = np.concatenate((times, (times[:-1] + times[1:]) / 2))
        points = endpoints[0] + times[:, None] * delta
        # A boundary/corner contact must check the adjacent cell(s), too.
        upper = np.floor(points + 1e-9).astype(int)
        lower = np.floor(points - 1e-9).astype(int)
        for columns in (lower[:, 0], upper[:, 0]):
            for rows in (lower[:, 1], upper[:, 1]):
                if (np.any(columns < 0) or np.any(columns >= width) or
                        np.any(rows < 0) or np.any(rows >= height)):
                    return False
                if np.any(self.occupied[rows, columns]):
                    return False
        return True

    def inflate(self, radius=0.30):
        if not math.isfinite(radius) or radius < 0:
            raise ValueError('Planning radius must be finite and nonnegative')
        reach = math.ceil(radius / self.resolution) + 1
        offsets = np.arange(-reach, reach + 1)
        # Minimum distance between closed square cells, not their centers.
        gaps = np.maximum(np.abs(offsets) - 1, 0) * self.resolution
        kernel = gaps[:, None] ** 2 + gaps[None, :] ** 2 <= radius ** 2 + 1e-12
        inflated = binary_dilation(self.occupied, structure=kernel, border_value=1)
        return Grid(inflated, self.resolution, self.origin, self.yaw)


def astar(graph, points, start=0, goal=1):
    """Euclidean edge costs and an admissible Euclidean goal heuristic."""
    distances = {start: 0.0}
    parents = {}
    queue = [(float(np.linalg.norm(points[start] - points[goal])), 0.0, start)]
    while queue:
        _, distance, current = heapq.heappop(queue)
        if distance > distances[current]:
            continue
        if current == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parents[path[-1]])
            return path[::-1]
        for neighbor, cost in graph[current]:
            candidate = distance + cost
            if candidate < distances.get(neighbor, math.inf):
                distances[neighbor] = candidate
                parents[neighbor] = current
                heuristic = float(np.linalg.norm(points[neighbor] - points[goal]))
                heapq.heappush(queue, (candidate + heuristic, candidate, neighbor))
    return []


@dataclass
class Roadmap:
    points: np.ndarray
    edges: list[tuple[int, int]]
    path: list[int]
    attempts: int
    sampled: int
    planning_seconds: float

    @property
    def waypoints(self):
        return self.points[self.path]

    @property
    def path_length(self):
        return float(np.linalg.norm(np.diff(self.waypoints, axis=0), axis=1).sum())


def plan(grid, start, goal, *, seed=0, samples=600, neighbors=20,
         max_distance=1.5, attempts=3):
    if seed < 0 or samples < 1 or neighbors < 1 or attempts < 1:
        raise ValueError('Seed must be nonnegative and sample/neighbor/attempt counts positive')
    if not math.isfinite(max_distance) or max_distance <= 0:
        raise ValueError('Connection distance must be finite and positive')
    if not grid.point_free(start) or not grid.point_free(goal):
        raise ValueError('Start or goal touches occupied configuration space or map bounds')
    begin = time.perf_counter()
    rng = np.random.default_rng(seed)
    free_rows, free_columns = np.nonzero(~grid.occupied)
    for attempt in range(1, attempts + 1):
        count = min(samples * attempt, len(free_rows))
        selection = rng.choice(len(free_rows), count, replace=False)
        sampled = grid.to_world(np.column_stack((
            free_columns[selection] + 0.5, free_rows[selection] + 0.5)))
        points = np.vstack((start, goal, sampled))
        tree = cKDTree(points)
        distances, indices = tree.query(points, k=min(neighbors + 1, len(points)))
        candidates = set()
        for index, (nearby, lengths) in enumerate(zip(indices, distances)):
            for neighbor, length in zip(nearby, lengths):
                if index != neighbor and length <= max_distance:
                    candidates.add((min(index, int(neighbor)), max(index, int(neighbor))))
        graph = [[] for _ in points]
        edges = []
        for a, b in sorted(candidates):
            if grid.segment_free(points[a], points[b]):
                cost = float(np.linalg.norm(points[a] - points[b]))
                graph[a].append((b, cost))
                graph[b].append((a, cost))
                edges.append((a, b))
        path = astar(graph, points)
        result = Roadmap(points, edges, path, attempt, count, time.perf_counter() - begin)
        if path:
            return result
    return result
