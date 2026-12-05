"""A* over the roadmap, with the straight-line distance to the goal as the heuristic."""

from __future__ import annotations

import heapq
import math

import numpy as np


def astar(roadmap, start_id: int, goal_id: int):
    """Return the list of node ids from start to goal, or None if they are not connected."""
    goal_x, goal_y = roadmap.point(goal_id)
    coordinates = roadmap.points
    h = np.hypot(coordinates[:, 0] - goal_x, coordinates[:, 1] - goal_y).tolist()

    best_g = {start_id: 0.0}          # best known cost from start
    parent = {}                       # node -> previous node on its best path
    queue = [(h[start_id], 0.0, start_id)]

    while queue:
        _, g, node = heapq.heappop(queue)
        if g > best_g[node]:          # stale entry: node was improved after this push
            continue
        if node == goal_id:           # goal test on pop, not on discovery
            path = [goal_id]
            while path[-1] != start_id:
                path.append(parent[path[-1]])
            return path[::-1]
        for neighbor, cost in roadmap.neighbors(node):
            candidate = g + cost
            if candidate < best_g.get(neighbor, math.inf):
                best_g[neighbor] = candidate
                parent[neighbor] = node
                heapq.heappush(queue, (candidate + h[neighbor], candidate, neighbor))
    return None


def path_length(points) -> float:
    """Total Euclidean length of a sequence of (x, y) waypoints."""
    return float(sum(math.dist(a, b) for a, b in zip(points, points[1:])))
