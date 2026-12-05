"""Shortcutting: fewer waypoints, every leg still free, never longer than the A* route."""

from math import dist

from hw02_planner.astar import find_path, shortcut_route
from hw02_planner.collision import edge_is_free
from hw02_planner.cspace import build_cspace
from hw02_planner.prm import build_roadmap
import numpy as np
import pytest

ORIGIN, RESOLUTION = (0.0, 0.0), 0.1


def legs_are_free(blocked, route, resolution=RESOLUTION):
    """Return whether every leg of the route passes the full edge check."""
    return all(edge_is_free(blocked, a, b, origin=ORIGIN, resolution=resolution)
               for a, b in zip(route, route[1:]))


def length(route):
    """Return the summed leg lengths of a route."""
    return sum(dist(a, b) for a, b in zip(route, route[1:]))


def test_straight_corridor_becomes_one_leg():
    blocked = np.zeros((20, 40), dtype=bool)
    points = [(0.5 + 0.3 * i, 1.0 + 0.01 * (i % 2)) for i in range(12)]
    route = shortcut_route(blocked, points, origin=ORIGIN, resolution=RESOLUTION)
    assert route == [points[0], points[-1]]


def test_corner_around_a_wall_is_kept():
    blocked = np.zeros((40, 40), dtype=bool)
    blocked[0:30, 19:21] = True  # a wall at x = 1.9..2.1 from the floor up to y = 3.0
    points = [(0.5, 0.5), (0.5, 2.0), (1.0, 3.5), (2.0, 3.5), (3.0, 3.5), (3.5, 2.0), (3.5, 0.5)]
    assert legs_are_free(blocked, points)
    route = shortcut_route(blocked, points, origin=ORIGIN, resolution=RESOLUTION)
    assert route == [(0.5, 0.5), (2.0, 3.5), (3.5, 0.5)]  # only the point above the wall stays
    assert legs_are_free(blocked, route)
    assert length(route) < length(points)


def test_short_routes_are_unchanged():
    blocked = np.zeros((10, 10), dtype=bool)
    for points in ([], [(0.5, 0.5)], [(0.5, 0.5), (0.9, 0.9)]):
        assert shortcut_route(blocked, points, origin=ORIGIN, resolution=RESOLUTION) == points


@pytest.mark.parametrize('layout', ['wide', 'mixed'])
def test_course_routes(layout):
    scenario = pytest.importorskip('hw02_sim.scenario')
    raw = scenario.raw_map(layout)
    resolution = float(np.float32(scenario.RESOLUTION))  # as received in nav_msgs/MapMetaData
    height, width = raw.shape
    blocked = build_cspace(raw.ravel(), width=width, height=height, resolution=resolution)
    for seed in range(3):
        roadmap = build_roadmap(blocked, scenario.START, scenario.GOAL, origin=ORIGIN,
                                resolution=resolution, seed=seed)
        points = [roadmap.points[node] for node in find_path(roadmap)]
        route = shortcut_route(blocked, points, origin=ORIGIN, resolution=resolution)
        assert route[0] == points[0] and route[-1] == points[-1]
        assert [point for point in points if point in route] == route  # keeps A* order
        assert len(route) < len(points)
        assert legs_are_free(blocked, route, resolution)
        assert length(route) <= length(points) + 1e-9
