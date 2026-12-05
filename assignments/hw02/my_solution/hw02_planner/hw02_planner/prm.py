import numpy as np
from scipy.spatial import cKDTree
from .cspace import edge_is_free, is_free


def build_prm(cspace, resolution, origin, start, goal,
              n_samples=500, k=15, max_distance=1.5, seed=0):

    rng = np.random.default_rng(seed)
    free_cells = np.argwhere(~cspace)

    if not is_free(start, cspace, resolution, origin):
        raise ValueError("Start is occupied")

    if not is_free(goal, cspace, resolution, origin):
        raise ValueError("Goal is occupied")

    count = min(n_samples, len(free_cells))
    indices = rng.choice(len(free_cells), count, replace=False)

    samples = free_cells[indices][:, ::-1]
    samples = (samples + 0.5) * resolution + np.asarray(origin)

    nodes = np.vstack([start, goal, samples])
    tree = cKDTree(nodes)
    graph = {i: [] for i in range(len(nodes))}
    checked = set()

    for i, point in enumerate(nodes):
        distances, neighbors = tree.query(
            point, k=min(k + 1, len(nodes))
        )

        for distance, j in zip(distances, neighbors):
            j = int(j)

            if i == j or distance > max_distance:
                continue

            pair = (min(i, j), max(i, j))

            if pair in checked:
                continue

            checked.add(pair)

            if edge_is_free(
                nodes[i], nodes[j], cspace, resolution, origin
            ):
                graph[i].append((j, float(distance)))
                graph[j].append((i, float(distance)))

    return nodes, graph
