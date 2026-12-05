"""Probabilistic roadmap (PRM) over the 2-D configuration space.

Stages: Halton sampling -> reject samples in inflated space -> connect k nearest neighbours
with edges that are free along their whole length.  Start and goal are added with `connect_point`.
"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from hw02_planner.prm.halton_sampling import halton_points


@dataclass
class Roadmap:
    nodes: np.ndarray             # (n, 2) free configurations (x, y)
    rejected_samples: np.ndarray  # (m, 2) candidates thrown away because they were in collision
    edges: list                   # [(i, j), ...] with i < j, undirected
    adjacency: list               # adjacency[i] = [(neighbour_index, edge_length_m), ...]
    edge_checks: int = 0          # how many candidate edges were tested
    edge_collisions: int = 0      # how many of them hit an obstacle (rejected)


def try_connect(roadmap, cspace, node_a, node_b):
    """Add edge node_a--node_b (cost = its length) if the whole segment is free. Returns True if added."""
    roadmap.edge_checks += 1
    point_a, point_b = roadmap.nodes[node_a], roadmap.nodes[node_b]
    if not cspace.edge_free(point_a, point_b):
        roadmap.edge_collisions += 1
        return False
    length = float(np.hypot(*(point_b - point_a)))
    roadmap.edges.append((min(node_a, node_b), max(node_a, node_b)))
    roadmap.adjacency[node_a].append((node_b, length))
    roadmap.adjacency[node_b].append((node_a, length))
    return True


def build_prm(cspace, n_samples, k, seed, max_edge_length):
    """Build a roadmap: `n_samples` Halton candidates, collisions rejected, k-nearest-neighbour edges.

    Neighbors further than `max_edge_length` metres are not tried.  Same seed -> same roadmap.
    """
    # Stage 1: sample only where the robot center could possibly be (inside the room,
    # one inflation radius away from the border); rejection still decides the rest.
    x_min, x_max, y_min, y_max = cspace.extent
    margin = cspace.inflation_radius
    candidates = halton_points(n_samples, seed, (x_min + margin, x_max - margin,
                                                 y_min + margin, y_max - margin))

    # Stage 2: a candidate survives only if its cell is free in the inflated grid.
    is_free = cspace.points_free(candidates)
    roadmap = Roadmap(nodes=candidates[is_free], rejected_samples=candidates[~is_free],
                      edges=[], adjacency=[[] for _ in range(int(is_free.sum()))])
    node_count = len(roadmap.nodes)
    if node_count < 2:
        return roadmap

    # Stage 3: k nearest neighbors via a KD-tree.  Every node finds itself first, hence k + 1.
    # Neighbors beyond max_edge_length come back with index == node_count ("none").
    tree = cKDTree(roadmap.nodes)
    _, neighbour_indices = tree.query(roadmap.nodes, k=min(k + 1, node_count), distance_upper_bound=max_edge_length)
    tested_pairs = set()                       # A-B and B-A are the same edge: test it once
    for node, neighbours in enumerate(neighbour_indices):
        for neighbour in neighbours:
            neighbour = int(neighbour)
            if neighbour == node or neighbour >= node_count:
                continue
            pair = (min(node, neighbour), max(node, neighbour))
            if pair in tested_pairs:
                continue
            tested_pairs.add(pair)
            try_connect(roadmap, cspace, *pair)
    return roadmap


def connect_point(roadmap, cspace, point, k, max_edge_length, search_factor=4):
    """Add `point` (start or goal) as a node linked to up to k collision-free nearby nodes.

    Tries the k * search_factor nearest nodes. Returns the new node index, or None if the
    point itself is in inflated space. The node may end up with no edges (A* then fails).
    """
    point = np.asarray(point, dtype=float)
    if not cspace.points_free(point)[0]:
        return None
    new_node = len(roadmap.nodes)
    distances = np.hypot(*(roadmap.nodes - point).T)
    nearest_first = np.argsort(distances)[:k * search_factor]
    roadmap.nodes = np.vstack([roadmap.nodes, point])
    roadmap.adjacency.append([])
    connected = 0
    for other in nearest_first:
        if connected >= k or distances[other] > max_edge_length:
            break
        if try_connect(roadmap, cspace, new_node, int(other)):
            connected += 1
    return new_node