"""A* search on the PRM graph"""
import heapq
import math


def astar(nodes, adjacency, start, goal):
    """Return (node_index_path, cost, expanded_count) from start to goal, or None if unreachable.

    nodes[i] = (x, y); adjacency[i] = [(neighbor_index, edge_length), ...].
    """
    def straight_line_to_goal(node):    # h
        return math.hypot(nodes[node][0] - nodes[goal][0], nodes[node][1] - nodes[goal][1])

    cost_so_far = {start: 0.0} # g
    came_from = {}
    expanded = set()
    push_counter = 0    # tie-breaker so the heap never has to compare nodes
    open_heap = [(straight_line_to_goal(start), push_counter, start)]

    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current in expanded:
            continue
        if current == goal:
            path = [current]
            while path[-1] in came_from:
                path.append(came_from[path[-1]])
            return path[::-1], cost_so_far[current], len(expanded)
        expanded.add(current)
        for neighbour, edge_length in adjacency[current]:
            if neighbour in expanded:
                continue
            new_cost = cost_so_far[current] + edge_length
            if new_cost < cost_so_far.get(neighbour, math.inf):
                cost_so_far[neighbour] = new_cost
                came_from[neighbour] = current
                push_counter += 1
                heapq.heappush(open_heap, (new_cost + straight_line_to_goal(neighbour), push_counter, neighbour))
    return None