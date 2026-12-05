import heapq
import math
import numpy as np
from cspace import CSpace
from prm import Roadmap


def plan_path_astar(
    cspace: CSpace,
    roadmap: Roadmap,
    start: tuple[float, float] | np.ndarray,
    goal: tuple[float, float] | np.ndarray,
    k_connect: int | None = None,
) -> tuple[list[tuple[float, float]] | None, float]:
    """
    Connect start and goal to the PRM Roadmap and run A*.

    Returns:
        (path, path_length): ordered list of (x, y) waypoints from start to goal
        and total Euclidean length, or (None, 0.0) if no path exists.
    """
    start_pt = np.asarray(start, dtype=np.float64)
    goal_pt = np.asarray(goal, dtype=np.float64)

    if not cspace.point_free(start_pt):
        return None, 0.0
    if not cspace.point_free(goal_pt):
        return None, 0.0

    k = k_connect if k_connect is not None else roadmap.neighbors
    n = len(roadmap.points)

    # Shallow copy so the original Roadmap stays untouched
    if n > 0:
        all_points = np.vstack([roadmap.points, start_pt, goal_pt])
    else:
        all_points = np.vstack([start_pt, goal_pt])

    adj: list[list[tuple[int, float]]] = [list(nbrs) for nbrs in roadmap.adjacency]
    start_id = n
    goal_id = n + 1
    adj.append([])  # start_id
    adj.append([])  # goal_id

    # Connect start and goal to their k nearest valid PRM nodes
    if n > 0:
        k_eff = min(k, n - 1) if n > 1 else 1
        for query_id, query_pt in ((start_id, start_pt), (goal_id, goal_pt)):
            nearest_ids = roadmap.nearest(query_pt, k_eff) if n > 1 else [0]
            for j in nearest_ids:
                j = int(j)
                if cspace.path_free(query_pt, roadmap.points[j]):
                    d = float(np.linalg.norm(query_pt - roadmap.points[j]))
                    adj[query_id].append((j, d))
                    adj[j].append((query_id, d))

    # Allow direct start -> goal connection if collision-free
    if cspace.path_free(start_pt, goal_pt):
        direct_dist = float(np.linalg.norm(goal_pt - start_pt))
        adj[start_id].append((goal_id, direct_dist))
        adj[goal_id].append((start_id, direct_dist))

    # A* search: priority queue holds (f_score, g_score, node_id)
    h_start = float(np.linalg.norm(goal_pt - start_pt))
    open_heap: list[tuple[float, float, int]] = [(h_start, 0.0, start_id)]
    g_score: dict[int, float] = {start_id: 0.0}
    came_from: dict[int, int] = {}
    closed: set[int] = set()

    while open_heap:
        _, current_g, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        closed.add(current)

        if current == goal_id:
            path_ids = [current]
            while current in came_from:
                current = came_from[current]
                path_ids.append(current)
            path_ids.reverse()
            path = [(float(all_points[idx, 0]), float(all_points[idx, 1])) for idx in path_ids]
            return path, current_g

        for neighbor, edge_cost in adj[current]:
            if neighbor in closed:
                continue
            tentative_g = current_g + float(edge_cost)
            if tentative_g < g_score.get(neighbor, math.inf):
                g_score[neighbor] = tentative_g
                came_from[neighbor] = current
                h = float(np.linalg.norm(goal_pt - all_points[neighbor]))
                heapq.heappush(open_heap, (tentative_g + h, tentative_g, neighbor))

    return None, 0.0