"""Roadmap construction: free start and goal, legal edges and repeatable seeds."""

from math import dist, isclose

from hw02_planner.collision import edge_is_free
from hw02_planner.prm import build_roadmap, InvalidQuery
import numpy as np
import pytest

ORIGIN, RESOLUTION = (0.0, 0.0), 0.1
START, GOAL = (1.0, 2.0), (5.0, 2.0)


def room():
    """Return an inflated 6 x 4 m test map at 0.1 m whose middle wall has one gap."""
    blocked = np.zeros((40, 60), dtype=bool)
    blocked[[0, -1], :] = True
    blocked[:, [0, -1]] = True
    blocked[:, 29:31] = True
    blocked[18:22, 29:31] = False
    return blocked


def roadmap(seed=3):
    """Build a small roadmap in the test room."""
    return build_roadmap(room(), START, GOAL, origin=ORIGIN, resolution=RESOLUTION,
                         sample_count=300, seed=seed)


def test_start_or_goal_in_collision():
    with pytest.raises(InvalidQuery):
        build_roadmap(room(), (3.0, 1.0), GOAL, origin=ORIGIN, resolution=RESOLUTION)
    with pytest.raises(InvalidQuery):
        build_roadmap(room(), START, (0.05, 2.0), origin=ORIGIN, resolution=RESOLUTION)


def test_edges_are_short_symmetric_and_free():
    graph = roadmap()
    assert graph.points[:2] == [START, GOAL]
    assert len(graph.points) == 302
    for a, neighbors in enumerate(graph.adjacency):
        for b, cost in neighbors.items():
            assert graph.adjacency[b][a] == cost
            assert isclose(cost, dist(graph.points[a], graph.points[b]))
            assert cost <= 1.0
            assert edge_is_free(room(), graph.points[a], graph.points[b], origin=ORIGIN,
                                resolution=RESOLUTION)


def test_same_seed_same_roadmap():
    assert roadmap(seed=3) == roadmap(seed=3)
    assert roadmap(seed=3) != roadmap(seed=4)
