

import heapq
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch


# grid   2D array indexed grid[row, col]; row - map Y, col - map X
# point  (x, y) in metres in the map frame
# origin (x, y) of the map's lower-left corner

def world_to_grid(point, origin, resolution):
    col = int(np.floor((point[0] - origin[0]) / resolution))
    row = int(np.floor((point[1] - origin[1]) / resolution))
    return row, col


def grid_to_world(cell, origin, resolution):
    row, col = cell
    return (origin[0] + (col + 0.5) * resolution,
            origin[1] + (row + 0.5) * resolution)


def inflate(grid, resolution, radius): # Return inflated Configuration Space
    obstacles = grid != 0
    reach = int(np.floor(radius / resolution + 1e-9)) + 1
    padded = np.pad(obstacles, reach, constant_values=True)
    rows, cols = grid.shape
    cspace = np.zeros((rows, cols), dtype=bool)
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            gap = resolution * np.hypot(max(abs(dr) - 1, 0), max(abs(dc) - 1, 0))
            if gap <= radius + 1e-9:
                cspace |= padded[reach + dr:reach + dr + rows,
                                 reach + dc:reach + dc + cols]
    return cspace


def point_free(cspace, point, origin, resolution): # Check if point is free
    row, col = world_to_grid(point, origin, resolution)
    rows, cols = cspace.shape
    inside = 0 <= row < rows and 0 <= col < cols
    return inside and not cspace[row, col]


def edge_free(cspace, a, b, origin, resolution): # check if everything from a to b is free
    a, b = np.array(a, dtype=float), np.array(b, dtype=float)
    step = resolution / 4 
    count = int(np.ceil(np.linalg.norm(b - a) / step)) + 1
    for point in np.linspace(a, b, count):
        if not point_free(cspace, point, origin, resolution):
            return False
    return True


def sample_free(cspace, origin, resolution, count, rng): # draw random (from rng seed) free points in the space
    rows, cols = cspace.shape
    low = np.array(origin, dtype=float)
    high = low + resolution * np.array([cols, rows])
    samples = []
    for _ in range(20 * count):
        if len(samples) >= count:
            break
        x, y = rng.uniform(low, high)
        if point_free(cspace, (x, y), origin, resolution):
            samples.append((float(x), float(y)))
    return samples


def build_prm(cspace, origin, resolution, nodes, k_neighbors):
    graph = {i: [] for i in range(len(nodes))}
    points = np.asarray(nodes, dtype=float)
    tried = set()
    for i in range(len(nodes)):
        distances = np.hypot(*(points - points[i]).T)
        nearest = [int(j) for j in np.argsort(distances) if j != i]
        for j in nearest[:k_neighbors]:
            pair = (min(i, j), max(i, j))
            if pair in tried:
                continue
            tried.add(pair)
            if edge_free(cspace, nodes[i], nodes[j], origin, resolution):
                length = float(distances[j])
                graph[i].append((j, length))
                graph[j].append((i, length))
    return graph


def astar(nodes, graph, start_index, goal_index): # return list of nodes - the waypoints
    def h(i):
        return np.hypot(nodes[goal_index][0] - nodes[i][0],
                        nodes[goal_index][1] - nodes[i][1])

    open_list = [(h(start_index), start_index)]
    best_g = {start_index: 0.0}
    parent = {}
    while open_list:
        _, current = heapq.heappop(open_list)
        if current == goal_index:
            path = [current]
            while path[-1] != start_index:
                path.append(parent[path[-1]])
            return path[::-1]
        for neighbour, length in graph[current]:
            new_g = best_g[current] + length
            if neighbour not in best_g or new_g < best_g[neighbour]:
                best_g[neighbour] = new_g
                parent[neighbour] = current
                heapq.heappush(open_list, (new_g + h(neighbour), neighbour))
    return None


def path_length(points):
    return float(sum(np.hypot(b[0] - a[0], b[1] - a[1])
                     for a, b in zip(points, points[1:])))


def save_figure(filename, grid, cspace, origin, resolution, nodes, graph, start,
                goal, path):

    rows, cols = cspace.shape
    extent = (origin[0], origin[0] + cols * resolution,
              origin[1], origin[1] + rows * resolution)

   
    cells = cspace.astype(int)
    cells[grid != 0] = 2
    colors = ['white', 'lightsalmon', 'black']

    fig, ax = plt.subplots(figsize=(10, 8))
    ax.imshow(cells, origin='lower', extent=extent, cmap=ListedColormap(colors),
              vmin=0, vmax=2, interpolation='nearest')

    lines = [(nodes[i], nodes[j]) for i in graph for j, _ in graph[i] if i < j]
    ax.add_collection(LineCollection(lines, colors='gray', linewidths=0.3))

    if len(nodes) > 2:
        xs, ys = zip(*nodes[2:])
        ax.plot(xs, ys, 'b.', markersize=3, label='samples')
    if path is not None:
        xs, ys = zip(*path)
        ax.plot(xs, ys, 'r-', linewidth=2, label='selected path')
    ax.plot(*start, 'go', markersize=10, label='start')
    ax.plot(*goal, 'm*', markersize=14, label='goal')

    handles, _ = ax.get_legend_handles_labels()
    handles += [Patch(color='black', label='physical obstacle'),
                Patch(color='lightsalmon', label='added by inflation')]
    ax.legend(handles=handles, loc='upper center', bbox_to_anchor=(0.5, -0.08),
              ncol=3)
    ax.set_title(filename.stem + ('' if path is not None else ': no path found'))
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_aspect('equal')
    fig.savefig(filename, dpi=150, bbox_inches='tight')
    plt.close(fig)
