import math


def astar(nodes, graph, start=0, goal=1):
    """Find the shortest path from start to goal using A*."""

    # Nodes that still need to be checked
    open_set = {start}

    # Distance from the start to each node
    g_score = {start: 0.0}

    # Store the previous node in the best known path
    parent = {}

    while open_set:

        # Find the node with the lowest f = g + h
        current = min(
            open_set,
            key=lambda n: g_score[n] + math.dist(
                nodes[n], nodes[goal]
            )
        )

        # If we reached the goal, rebuild the path
        if current == goal:
            path = [goal]

            while current != start:
                current = parent[current]
                path.append(current)

            path.reverse()

            return path

        # Remove the current node from the open set
        open_set.remove(current)

        # Check all connected neighbors
        for neighbor, cost in graph[current].items():

            # Calculate the new distance from the start
            new_cost = g_score[current] + cost

            # Check if this path is better than the previous one
            if new_cost < g_score.get(neighbor, math.inf):

                # Save the better distance and previous node
                g_score[neighbor] = new_cost
                parent[neighbor] = current

                # Add the neighbor to the open set
                open_set.add(neighbor)

    # No path was found
    return None
