import heapq
import math


def astar(nodes, graph, start_idx=0, goal_idx=1):

    def heuristic(i):
        return math.dist(nodes[i], nodes[goal_idx])

    queue = [(heuristic(start_idx), 0.0, start_idx)]
    costs = {start_idx: 0.0}
    parent = {}

    while queue:
        _, g, current = heapq.heappop(queue)

        if g > costs.get(current, math.inf):
            continue

        if current == goal_idx:
            path = [current]

            while current != start_idx:
                current = parent[current]
                path.append(current)

            return path[::-1]

        for neighbor, weight in graph[current]:
            tentative = g + weight

            if tentative < costs.get(neighbor, math.inf):
                costs[neighbor] = tentative
                parent[neighbor] = current

                heapq.heappush(
                    queue,
                    (tentative + heuristic(neighbor),
                     tentative, neighbor)
                )

    return None
