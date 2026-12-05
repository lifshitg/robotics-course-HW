"""Find the shortest start-to-goal route in a PRM and drop waypoints the robot can drive past."""

from heapq import heappop, heappush
from math import dist, inf

import numpy as np

from .collision import edge_is_free
from .prm import Point, Roadmap


def find_path(roadmap: Roadmap) -> list[int] | None:
    """Return node IDs from start to goal, or None if the graph is disconnected."""
    start, goal = 0, 1
    goal_point = roadmap.points[goal]

    best_cost = [inf] * len(roadmap.points)
    best_cost[start] = 0.0
    parent: dict[int, int] = {}
    frontier = [(dist(roadmap.points[start], goal_point), 0.0, start)]

    while frontier:
        _, cost_so_far, current = heappop(frontier)
        if cost_so_far > best_cost[current]:
            continue

        if current == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            path.reverse()
            return path

        for neighbor, edge_cost in roadmap.adjacency[current].items():
            new_cost = cost_so_far + edge_cost
            if new_cost >= best_cost[neighbor]:
                continue

            best_cost[neighbor] = new_cost
            parent[neighbor] = current
            heuristic = dist(roadmap.points[neighbor], goal_point)
            heappush(frontier, (new_cost + heuristic, new_cost, neighbor))

    return None


def shortcut_route(
    blocked: np.ndarray,
    points: list[Point],
    *,
    origin: Point,
    resolution: float,
) -> list[Point]:
    """
    Drop each waypoint whose last kept point and next point are joined by a free segment.

    One pass from start to goal with the same full edge check as the roadmap, so every
    leg of the result is collision-free and the route is never longer than the input.
    """
    if len(points) < 3:
        return list(points)
    route = [points[0]]
    for index in range(1, len(points) - 1):
        if not edge_is_free(
            blocked, route[-1], points[index + 1], origin=origin, resolution=resolution
        ):
            route.append(points[index])
    route.append(points[-1])
    return route
