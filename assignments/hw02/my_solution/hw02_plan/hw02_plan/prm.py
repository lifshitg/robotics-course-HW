import numpy as np
from scipy.spatial import cKDTree


class Roadmap:
    def __init__(self, cspace, num_samples, k_neighbors, rng):
        self.cspace = cspace
        self.k = k_neighbors
        self.nodes = []
        self.edges = {}
        self.edge_list = []
        self.samples = 0
        self._sample(num_samples, rng)
        self.samples = len(self.nodes)
        self._connect()

    def _sample(self, num_samples, rng):
        x0, x1, y0, y1 = self.cspace.extent()
        attempts = 0
        cap = max(1, num_samples) * 100
        while len(self.nodes) < num_samples and attempts < cap:
            attempts += 1
            x = rng.uniform(x0, x1)
            y = rng.uniform(y0, y1)
            if self.cspace.is_free(x, y):
                self.nodes.append((x, y))

    def _connect(self):
        self.edges = {i: [] for i in range(len(self.nodes))}
        if len(self.nodes) < 2:
            return
        points = np.array(self.nodes)
        tree = cKDTree(points)
        k = min(self.k + 1, len(self.nodes))
        _, indices = tree.query(points, k=k)
        seen = set()
        for i, neighbors in enumerate(np.atleast_2d(indices)):
            for raw in neighbors:
                j = int(raw)
                if j == i:
                    continue
                key = (i, j) if i < j else (j, i)
                if key in seen:
                    continue
                seen.add(key)
                if self.cspace.segment_free(self.nodes[i], self.nodes[j]):
                    self._link(i, j)

    def _link(self, i, j):
        weight = float(np.hypot(self.nodes[i][0] - self.nodes[j][0],
                                self.nodes[i][1] - self.nodes[j][1]))
        self.edges[i].append((j, weight))
        self.edges[j].append((i, weight))
        self.edge_list.append((i, j) if i < j else (j, i))

    def add_node(self, point):
        index = len(self.nodes)
        self.nodes.append((float(point[0]), float(point[1])))
        self.edges[index] = []
        if index == 0:
            return index
        tree = cKDTree(np.array(self.nodes[:index]))
        k = min(self.k, index)
        _, indices = tree.query(self.nodes[index], k=k)
        for raw in np.atleast_1d(indices):
            j = int(raw)
            if self.cspace.segment_free(self.nodes[index], self.nodes[j]):
                self._link(index, j)
        return index

    def edge_count(self):
        return len(self.edge_list)
