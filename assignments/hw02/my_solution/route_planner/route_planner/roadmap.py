import heapq
import numpy as np




class Roadmap:
    def __init__(self, samples, is_edge_free_fn, k=10):
        self.k = k
        self.points = list(samples)
        self.start_idx = None
        self.goal_idx = None
        self.adjacency = {i: [] for i in range(len(self.points))}
        self.is_edge_free_fn = is_edge_free_fn
        self._build()

    def add_start(self, pt):
        self.start_idx = self.add_point(pt)
        return self.start_idx

    def add_goal(self, pt):
        self.goal_idx = self.add_point(pt)
        return self.goal_idx

    def add_point(self, pt):
        new_idx = len(self.points)
        self.points.append(pt)
        self.adjacency[new_idx] = []

        if new_idx == 0:
            return new_idx

        candidate_indices = list(range(new_idx))
        candidate_positions = np.array(self.points[:-1])

        self._connect_node_to_candidates(new_idx, candidate_indices, candidate_positions)
        return new_idx

    def solve(self):
        if self.start_idx is None or self.goal_idx is None:
            raise ValueError("Start or Goal node has not been added to the Roadmap!")

        goal_pt = self.points[self.goal_idx]

        def heuristic(node_idx):
            pt = self.points[node_idx]
            return float(np.hypot(goal_pt[0] - pt[0], goal_pt[1] - pt[1]))

        g_score = {i: float('inf') for i in range(len(self.points))}
        g_score[self.start_idx] = 0.0
        f_score = {i: float('inf') for i in range(len(self.points))}
        f_score[self.start_idx] = heuristic(self.start_idx)
        open_set = [(f_score[self.start_idx], self.start_idx)]
        came_from = {}

        while open_set:
            current_f, current = heapq.heappop(open_set)

            if current == self.goal_idx:
                path_indices = [current]
                while current in came_from:
                    current = came_from[current]
                    path_indices.append(current)
                path_indices.reverse()
                return [self.points[i] for i in path_indices]

            if current_f > f_score[current]:
                continue

            for neighbor_idx, edge_cost in self.adjacency[current]:
                tentative_g = g_score[current] + edge_cost

                if tentative_g < g_score[neighbor_idx]:
                    came_from[neighbor_idx] = current
                    g_score[neighbor_idx] = tentative_g
                    f_score[neighbor_idx] = tentative_g + heuristic(neighbor_idx)
                    heapq.heappush(open_set, (f_score[neighbor_idx], neighbor_idx))
        return None

    def get_path_length(self, path):
        if not path or len(path) < 2:
            return 0.0

        total_length = 0.0
        for i in range(len(path) - 1):
            p1 = path[i]
            p2 = path[i + 1]
            dx = p2[0] - p1[0]
            dy = p2[1] - p1[1]
            segment_dist = np.hypot(dx, dy)
            total_length += segment_dist

        return float(total_length)

    def total_edges(self) -> int:
        return sum(len(neighbors) for neighbors in self.adjacency.values()) // 2

    def _build(self):
        if not self.points:
            return
        
        positions = np.array(self.points)
        num_points = len(self.points)

        for i in range(num_points):
            candidate_indices = [idx for idx in range(num_points) if idx != i]
            candidate_positions = positions[candidate_indices]
            self._connect_node_to_candidates(i, candidate_indices, candidate_positions)

    def _connect_node_to_candidates(self, node_idx, candidate_indices, candidate_positions):
        if len(candidate_indices) == 0:
            return

        node_pt = self.points[node_idx]
        dists = np.linalg.norm(candidate_positions - np.array(node_pt), axis=1)
        closest_local_indices = np.argsort(dists)[:self.k]

        for local_idx in closest_local_indices:
            neighbor_idx = candidate_indices[local_idx]
            neighbor_pt = self.points[neighbor_idx]
            edge_len = float(dists[local_idx])

            if self.is_edge_free_fn(node_pt, neighbor_pt):
                if (neighbor_idx, edge_len) not in self.adjacency[node_idx]:
                    self.adjacency[node_idx].append((neighbor_idx, edge_len))
                if (node_idx, edge_len) not in self.adjacency[neighbor_idx]:
                    self.adjacency[neighbor_idx].append((node_idx, edge_len))

