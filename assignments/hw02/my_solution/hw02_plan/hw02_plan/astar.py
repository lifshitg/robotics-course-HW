import heapq

import numpy as np


def _distance(a, b):
    return float(np.hypot(a[0] - b[0], a[1] - b[1]))


def search(nodes, edges, start_index, goal_index):
    goal = nodes[goal_index]
    best = {start_index: 0.0}
    came_from = {}
    closed = set()
    heap = [(_distance(nodes[start_index], goal), 0.0, start_index)]
    while heap:
        _, cost, current = heapq.heappop(heap)
        if current == goal_index:
            order = [current]
            while current in came_from:
                current = came_from[current]
                order.append(current)
            return order[::-1]
        if current in closed:
            continue
        closed.add(current)
        for neighbor, weight in edges.get(current, []):
            tentative = cost + weight
            if tentative < best.get(neighbor, float('inf')):
                best[neighbor] = tentative
                came_from[neighbor] = current
                heapq.heappush(heap, (tentative + _distance(nodes[neighbor], goal), tentative, neighbor))
    return None


def shortcut(points, cspace):
    if len(points) <= 2:
        return list(points)
    result = [points[0]]
    i = 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not cspace.segment_free(points[i], points[j]):
            j -= 1
        result.append(points[j])
        i = j
    return result


def length(points):
    return float(sum(_distance(points[i], points[i + 1]) for i in range(len(points) - 1)))
