"""The probabilistic roadmap: free samples, each connected to its k nearest neighbours."""

from __future__ import annotations

import numpy as np

DRAWS_PER_SAMPLE = 20       # finite sampling budget, even on a map with no free space


class Roadmap:
    """Undirected graph of collision-free configurations."""

    def __init__(self, cspace, *, num_samples: int, num_neighbors: int, seed: int):
        """Sample up to `num_samples` free configurations and connect them."""
        self._cspace = cspace
        self.num_neighbors = num_neighbors
        self._points: list[tuple[float, float]] = []
        self._adjacency: list[dict[int, float]] = []     # _adjacency[i] = {j: cost}
        self._num_edges = 0

        # --- sample: uniform rejection sampling, finite budget ---
        rng = np.random.default_rng(seed)
        x_min, x_max, y_min, y_max = cspace.bounds
        for _ in range(DRAWS_PER_SAMPLE * num_samples):
            if len(self._points) == num_samples:
                break
            x, y = rng.uniform((x_min, y_min), (x_max, y_max))
            if cspace.is_free(x, y):
                self._append((float(x), float(y)))

        # --- connect: k nearest, each pair checked once ---
        # k nearest is not symmetric (i may pick j and j pick i), so remember every
        # pair already checked, including rejected ones.
        coordinates = self.points
        checked: set[tuple[int, int]] = set()
        for i in range(len(coordinates)):
            for j in self._candidates(coordinates, coordinates[i], exclude=i):
                pair = (min(i, j), max(i, j))
                if pair not in checked:
                    checked.add(pair)
                    self._try_edge(i, j)

    def _append(self, point) -> int:
        self._points.append(point)
        self._adjacency.append({})
        return len(self._points) - 1

    def _candidates(self, coordinates: np.ndarray, point, exclude: int | None = None):
        """Indices of the k nearest rows of `coordinates`, without `exclude`."""
        distances = np.hypot(coordinates[:, 0] - point[0], coordinates[:, 1] - point[1])
        if exclude is not None:
            distances[exclude] = np.inf
        # stable sort: ties keep index order, so the roadmap is reproducible
        order = np.argsort(distances, kind='stable')[:self.num_neighbors]
        return [int(j) for j in order if j != exclude]

    def _try_edge(self, i: int, j: int) -> None:
        """Edge-check i-j; if free, store it in both directions with its length."""
        a, b = self._points[i], self._points[j]
        if self._cspace.segment_is_free(a, b):
            cost = float(np.hypot(b[0] - a[0], b[1] - a[1]))
            self._adjacency[i][j] = cost
            self._adjacency[j][i] = cost
            self._num_edges += 1

    def add_node(self, point) -> int:
        """Insert start or goal exactly as given (no snapping to a sample) and connect it."""
        existing = self.points                      # before the new node is added
        node_id = self._append(tuple(point))
        if self._cspace.is_free(*point):
            for j in self._candidates(existing, point):
                self._try_edge(node_id, j)
        return node_id

    def neighbors(self, node_id: int):
        """Iterate (neighbour_id, euclidean_cost)."""
        return iter(self._adjacency[node_id].items())

    def point(self, node_id: int) -> tuple[float, float]:
        return self._points[node_id]

    @property
    def points(self) -> np.ndarray:
        """All node coordinates as an (n, 2) array."""
        return np.array(self._points, dtype=float).reshape(-1, 2)

    def edges(self):
        """Iterate (i, j, cost) once per undirected edge, with i < j."""
        for i, neighbours in enumerate(self._adjacency):
            for j, cost in neighbours.items():
                if i < j:
                    yield i, j, cost

    @property
    def num_nodes(self) -> int:
        return len(self._points)

    @property
    def num_edges(self) -> int:
        return self._num_edges
