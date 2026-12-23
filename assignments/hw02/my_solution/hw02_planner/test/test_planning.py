"""Offline tests for grid conversion, inflation, edge checking and A*.

Run from the repository root after sourcing ROS and the HW2 environment:
    python3 -m pytest -q assignments/hw02/my_solution/hw02_planner/test
"""
import math
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from hw02_planner.astar import astar
from hw02_planner.cspace import build_configuration_space
from hw02_planner.grid import GridMap
from hw02_planner.planner import plan, shortcut_path
from hw02_planner.prm import Roadmap, edge_is_free

RES = 0.025


def empty_room(width_m=2.0, height_m=2.0, border=True):
    occupied = np.zeros((round(height_m / RES), round(width_m / RES)), dtype=bool)
    if border:
        occupied[[0, -1], :] = True
        occupied[:, [0, -1]] = True
    return GridMap(occupied=occupied, resolution=RES, origin_x=0.0, origin_y=0.0)


# ---- grid conversion -------------------------------------------------------

def test_world_to_cell_and_back():
    grid = GridMap(np.zeros((240, 320), bool), RES, 0.0, 0.0)
    row, column = grid.world_to_cell(1.0, 3.0)
    assert (row, column) == (120, 40)              # row is Y, column is X
    x, y = grid.cell_center(row, column)
    assert abs(x - 1.0) <= RES and abs(y - 3.0) <= RES


def test_points_outside_the_map_are_not_free():
    grid = empty_room(border=False)
    assert not grid.is_free(-0.1, 1.0)
    assert not grid.is_free(1.0, 2.1)
    assert grid.is_free(1.0, 1.0)


# ---- configuration space ---------------------------------------------------

def test_single_obstacle_cell_grows_into_disc_of_planning_radius():
    grid = empty_room(border=False)
    grid.occupied[40, 40] = True                     # one cell around (1.0125, 1.0125)
    cspace = build_configuration_space(grid, robot_radius=0.30)
    cx, cy = grid.cell_center(40, 40)
    assert not cspace.is_free(cx + 0.29, cy)         # inside radius: blocked
    assert not cspace.is_free(cx, cy - 0.30)         # on the radius: blocked
    assert cspace.is_free(cx + 0.36, cy)             # clearly outside: free


def test_inflation_protects_every_point_in_a_free_cell():
    grid = empty_room(border=False)
    grid.occupied[40, 40] = True
    cspace = build_configuration_space(grid, robot_radius=0.30)
    # Distance between each cell's square and the occupied square, independently
    # of the distance-transform approximation used by the implementation.
    rows, columns = np.indices(grid.occupied.shape)
    dx = np.maximum(np.abs(columns - 40) - 1, 0) * RES
    dy = np.maximum(np.abs(rows - 40) - 1, 0) * RES
    assert np.all(cspace.occupied[np.hypot(dx, dy) <= 0.30])
    assert not cspace.is_free(1.300001, 1.125001)


def test_unknown_cells_are_treated_as_obstacles():
    class Info:                                       # minimal stand-in for an OccupancyGrid
        width, height, resolution = 80, 80, RES
        class origin:
            class position:
                x = y = 0.0
    class Msg:
        info = Info
        data = [0] * (80 * 80)
    Msg.data[40 * 80 + 40] = -1
    grid = GridMap.from_msg(Msg)
    assert grid.occupied[40, 40]


def test_walls_are_inflated():
    cspace = build_configuration_space(empty_room(), robot_radius=0.30)
    assert not cspace.is_free(0.25, 1.0)             # too close to the left wall
    assert cspace.is_free(0.40, 1.0)


# ---- edge checking ---------------------------------------------------------

def test_edge_through_obstacle_is_rejected_even_if_both_ends_are_free():
    grid = empty_room(border=False)
    grid.occupied[:, 40] = True                      # thin vertical wall at x = 1.0
    cspace = build_configuration_space(grid, robot_radius=0.30)
    a, b = (0.4, 1.0), (1.6, 1.0)
    assert cspace.is_free(*a) and cspace.is_free(*b)
    assert not edge_is_free(cspace, a, b)


def test_edge_that_leaves_the_map_is_rejected():
    cspace = empty_room(border=False)
    assert not edge_is_free(cspace, (0.5, 0.5), (2.5, 0.5))


def test_edge_in_open_space_is_accepted():
    cspace = build_configuration_space(empty_room(), robot_radius=0.30)
    assert edge_is_free(cspace, (0.5, 0.5), (1.5, 1.5))


@pytest.mark.parametrize('a,b', [
    ((0.99, 1.02), (1.02, 0.99)),  # cuts a tiny piece of the corner
    ((0.5, 1.5), (1.5, 0.5)),      # touches only the corner
    ((1.0, 0.5), (1.0, 1.5)),      # follows the boundary of an occupied cell
    ((0.5, 1.0), (1.5, 1.0)),
    ((1.0, 1.0), (1.0, 1.0)),      # a point on the corner
])
def test_edge_rejects_occupied_corner_or_boundary_contact(a, b):
    occupied = np.zeros((4, 4), dtype=bool)
    occupied[1, 1] = True
    grid = GridMap(occupied, 1.0, 0.0, 0.0)
    assert not edge_is_free(grid, a, b)
    assert not edge_is_free(grid, b, a)


def test_edge_on_free_grid_boundary_is_accepted():
    grid = GridMap(np.zeros((4, 4), dtype=bool), 1.0, 0.0, 0.0)
    assert edge_is_free(grid, (1.0, 0.5), (1.0, 2.5))


def test_edge_checker_matches_independent_segment_rectangle_intersections():
    def intersects_cell(a, b, row, column):
        lower, upper = 0.0, 1.0
        for start, end, minimum in zip(a, b, (column, row)):
            delta = end - start
            if delta == 0:
                if not minimum <= start <= minimum + 1:
                    return False
                continue
            enter, leave = sorted(((minimum - start) / delta,
                                   (minimum + 1 - start) / delta))
            lower, upper = max(lower, enter), min(upper, leave)
            if lower > upper:
                return False
        return True

    occupied = np.zeros((5, 5), dtype=bool)
    occupied[1, 2] = occupied[3, 1] = True
    grid = GridMap(occupied, 1.0, 0.0, 0.0)
    rng = np.random.default_rng(42)
    for a, b in rng.uniform(0.001, 4.999, size=(300, 2, 2)):
        expected = not (intersects_cell(a, b, 1, 2) or intersects_cell(a, b, 3, 1))
        assert edge_is_free(grid, a, b) == expected


@pytest.mark.parametrize('invalid', ['start', 'goal'])
def test_node_reports_invalid_endpoint_without_a_roadmap(invalid):
    pytest.importorskip('rclpy')
    from hw02_planner.planner_node import PlannerNode

    grid = empty_room()
    info = SimpleNamespace(height=grid.rows, width=grid.columns, resolution=RES,
                           origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)))
    node = Mock()
    node.map_msg = SimpleNamespace(info=info, data=grid.to_msg_data())
    point = lambda x, y: SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y)))
    node.start_msg = point(0.01, 0.01) if invalid == 'start' else point(1.0, 1.0)
    node.goal_msg = point(0.01, 0.01) if invalid == 'goal' else point(1.0, 1.0)
    node.seed = 0
    node.shortcut = True

    PlannerNode.plan_route(node)

    assert node.result.roadmap is None
    assert node.state == 'done'
    node.publish_roadmap.assert_not_called()
    node.set_status.assert_any_call('no_path_found')
    node.robot.go_to.assert_not_called()


# ---- A* --------------------------------------------------------------------

def make_graph(points, edges):
    roadmap = Roadmap(nodes=np.array(points, dtype=float))
    for a, b in edges:
        roadmap.add_edge(a, b)
    return roadmap


def test_astar_picks_the_shorter_route():
    #      2 (long detour, high above)
    #  0 ---- 3 ---- 1
    points = [(0, 0), (2, 0), (1, 5), (1, 0)]
    roadmap = make_graph(points, [(0, 2), (2, 1), (0, 3), (3, 1)])
    assert astar(roadmap, 0, 1) == [0, 3, 1]


def test_astar_returns_none_when_goal_is_disconnected():
    roadmap = make_graph([(0, 0), (5, 0), (1, 0)], [(0, 2)])
    assert astar(roadmap, 0, 1) is None


# ---- shortcutting ------------------------------------------------------------

def test_straight_free_path_collapses_to_start_and_goal():
    cspace = build_configuration_space(empty_room(), robot_radius=0.30)
    points = [(0.5, 0.5), (0.8, 0.8), (1.1, 1.1), (1.5, 1.5)]
    assert shortcut_path(cspace, points) == [(0.5, 0.5), (1.5, 1.5)]


def test_shortcut_keeps_the_corner_around_a_wall():
    grid = empty_room(width_m=3.0, height_m=3.0)
    grid.occupied[:80, 60] = True                    # wall at x = 1.5 from the floor up to y = 2.0
    cspace = build_configuration_space(grid, robot_radius=0.30)
    # Go up the left side, over the top of the wall, and down the right side.
    points = [(0.6, 0.6), (0.6, 1.5), (1.0, 2.5), (1.5, 2.55), (2.0, 2.5), (2.4, 1.5), (2.4, 0.6)]
    route = shortcut_path(cspace, points)
    assert route[0] == points[0] and route[-1] == points[-1]
    assert len(route) < len(points)
    assert not edge_is_free(cspace, points[0], points[-1])   # the direct line is blocked...
    assert len(route) > 2                                   # ...so a corner point must survive
    for a, b in zip(route, route[1:]):
        assert edge_is_free(cspace, a, b)


# ---- whole pipeline on the real rooms -------------------------------------

def supplied_room(layout):
    scenario = pytest.importorskip('hw02_sim.scenario')
    return GridMap(scenario.raw_map(layout) != 0, RES, 0.0, 0.0)


@pytest.mark.parametrize('layout', ['wide', 'mixed'])
def test_solvable_rooms_get_a_collision_free_path(layout):
    result = plan(supplied_room(layout), (1.0, 3.0), (7.0, 3.0), seed=0)
    assert result.found
    for path in (result.waypoints, result.route):
        for a, b in zip(path, path[1:]):
            assert edge_is_free(result.cspace, a, b)
    assert len(result.route) < len(result.waypoints)


def test_blocked_room_reports_no_path():
    result = plan(supplied_room('blocked'), (1.0, 3.0), (7.0, 3.0), seed=0)
    assert not result.found and result.waypoints is None


def test_same_seed_gives_same_path():
    room = supplied_room('wide')
    first = plan(room, (1.0, 3.0), (7.0, 3.0), seed=1).waypoints
    second = plan(room, (1.0, 3.0), (7.0, 3.0), seed=1).waypoints
    assert first == second
