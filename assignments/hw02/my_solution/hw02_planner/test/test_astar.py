"""Graph search: A* against Dijkstra on seeded graphs and on the course roadmaps."""

from math import dist, isclose, isinf

from hw02_planner.astar import find_path
from hw02_planner.cspace import build_cspace
from hw02_planner.prm import build_roadmap, Roadmap
import numpy as np
import pytest
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra


def route_cost(roadmap, route):
    """Sum the edge costs along a route of node IDs."""
    return sum(roadmap.adjacency[a][b] for a, b in zip(route, route[1:]))


def dijkstra_cost(roadmap):
    """Return the shortest start-to-goal cost from SciPy, an independent reference."""
    rows, columns, costs = [], [], []
    for source, neighbors in enumerate(roadmap.adjacency):
        for target, cost in neighbors.items():
            rows.append(source)
            columns.append(target)
            costs.append(cost)
    size = len(roadmap.points)
    graph = csr_matrix((costs, (rows, columns)), shape=(size, size))
    return dijkstra(graph, indices=0)[1]


def check_route(roadmap):
    route, best = find_path(roadmap), dijkstra_cost(roadmap)
    if route is None:
        assert isinf(best)
        return None
    assert route[0] == 0 and route[-1] == 1
    assert all(b in roadmap.adjacency[a] for a, b in zip(route, route[1:]))
    assert isclose(route_cost(roadmap, route), best, rel_tol=1e-12)
    return route


def test_known_graph():
    points = [(0.0, 0.0), (2.0, 0.0), (1.0, 1.0), (1.0, -3.0)]
    roadmap = Roadmap(points, [{} for _ in points])
    for a, b in ((0, 2), (2, 1), (0, 3), (3, 1)):  # no direct 0-1 edge
        roadmap.adjacency[a][b] = roadmap.adjacency[b][a] = dist(points[a], points[b])
    route = find_path(roadmap)
    assert route == [0, 2, 1]
    assert isclose(route_cost(roadmap, route), 2 * 2 ** 0.5)


def test_disconnected_goal():
    roadmap = Roadmap([(0.0, 0.0), (5.0, 0.0), (1.0, 0.0)], [{2: 1.0}, {}, {0: 1.0}])
    assert find_path(roadmap) is None


def test_matches_dijkstra_on_seeded_graphs():
    rng = np.random.default_rng(11)
    found = 0
    for _ in range(80):
        size = int(rng.integers(5, 200))
        points = [tuple(map(float, point)) for point in rng.uniform(0.0, 10.0, (size, 2))]
        adjacency = [{} for _ in points]
        for _ in range(2 * size):
            a, b = (int(node) for node in rng.integers(0, size, 2))
            if a != b:
                adjacency[a][b] = adjacency[b][a] = dist(points[a], points[b])
        found += check_route(Roadmap(points, adjacency)) is not None
    assert 0 < found < 80  # both outcomes are covered


@pytest.mark.parametrize('layout', ['wide', 'mixed', 'blocked'])
def test_matches_dijkstra_on_course_roadmaps(layout):
    scenario = pytest.importorskip('hw02_sim.scenario')
    raw = scenario.raw_map(layout)
    resolution = float(np.float32(scenario.RESOLUTION))  # as received in nav_msgs/MapMetaData
    height, width = raw.shape
    blocked = build_cspace(raw.ravel(), width=width, height=height, resolution=resolution)
    for seed in range(3):
        roadmap = build_roadmap(blocked, scenario.START, scenario.GOAL, origin=(0.0, 0.0),
                                resolution=resolution, seed=seed)
        route = check_route(roadmap)
        assert (route is None) == (layout == 'blocked')
