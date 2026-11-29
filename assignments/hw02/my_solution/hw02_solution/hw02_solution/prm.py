import math
import numpy as np


def line_touches_cell(start, end, row, col):
    """Check if a line touches a grid cell."""

    t_min = 0.0
    t_max = 1.0

    # Check the X and Y axes separately
    for axis, cell in enumerate([col, row]):

        direction = end[axis] - start[axis]

        lower = cell - 1e-9
        upper = cell + 1 + 1e-9

        # The line is parallel to this axis boundary
        if abs(direction) < 1e-12:
            if start[axis] < lower or start[axis] > upper:
                return False
        else:
            t1 = (lower - start[axis]) / direction
            t2 = (upper - start[axis]) / direction

            t_min = max(t_min, min(t1, t2))
            t_max = min(t_max, max(t1, t2))

            if t_min > t_max:
                return False

    return True


def edge_is_free(start, end, cspace, resolution, origin):
    """Check if a straight path is collision-free."""

    height, width = cspace.shape

    # Convert world coordinates to grid coordinates
    start = (np.array(start) - origin) / resolution
    end = (np.array(end) - origin) / resolution

    # Reject points outside the map
    for point in [start, end]:
        if not (0 < point[0] < width and
                0 < point[1] < height):
            return False

    # Find the rectangular area containing the line
    min_col = max(0, math.floor(min(start[0], end[0]) - 1e-9))
    max_col = min(width - 1, math.floor(max(start[0], end[0]) + 1e-9))

    min_row = max(0, math.floor(min(start[1], end[1]) - 1e-9))
    max_row = min(height - 1, math.floor(max(start[1], end[1]) + 1e-9))

    # Find occupied cells inside this area
    area = cspace[min_row:max_row + 1,
                  min_col:max_col + 1]

    occupied_cells = np.argwhere(area != 0)

    # Check if the line touches any occupied cell
    for row, col in occupied_cells:
        row = row + min_row
        col = col + min_col

        if line_touches_cell(start, end, row, col):
            return False

    return True


def sample_points(cspace, resolution, origin, num_samples, seed):
    """Generate random points in free space."""

    rng = np.random.default_rng(seed)

    # Find all free cells
    free_cells = np.argwhere(cspace == 0)

    # Select random free cells without duplicates
    count = min(num_samples, len(free_cells))

    indices = rng.choice(
        len(free_cells),
        size=count,
        replace=False
    )

    points = []

    # Convert each selected cell to world coordinates
    for index in indices:
        row, col = free_cells[index]

        x = origin[0] + (col + 0.5) * resolution
        y = origin[1] + (row + 0.5) * resolution

        points.append((x, y))

    return points


def build_prm(cspace, resolution, origin, start, goal,
              num_samples=500, k=15, max_distance=1.2, seed=0):
    """Build a roadmap connecting collision-free points."""

    # Check that start and goal are valid
    if not edge_is_free(start, start, cspace, resolution, origin):
        raise ValueError("Start is not in free space")

    if not edge_is_free(goal, goal, cspace, resolution, origin):
        raise ValueError("Goal is not in free space")

    # Generate random points
    points = sample_points(
        cspace, resolution, origin, num_samples, seed
    )

    # Add start and goal as the first two nodes
    nodes = [tuple(start), tuple(goal)] + points
    nodes = np.array(nodes)

    # Create an empty graph
    graph = [{} for _ in range(len(nodes))]

    # Connect each node to its nearest neighbors
    for i in range(len(nodes)):

        # Calculate distances from the current node
        distances = np.linalg.norm(nodes - nodes[i], axis=1)

        # Do not connect a node to itself
        distances[i] = np.inf

        # Find the k nearest neighbors
        neighbors = np.argsort(distances)[:k]

        for j in neighbors:

            distance = distances[j]

            # Reject connections that are too long
            if distance > max_distance:
                continue

            # Skip connections that already exist
            if j in graph[i]:
                continue

            # Check the entire edge for collisions
            if edge_is_free(
                nodes[i], nodes[j],
                cspace, resolution, origin
            ):
                # Add the edge in both directions
                graph[i][j] = float(distance)
                graph[j][i] = float(distance)

    return nodes, graph
