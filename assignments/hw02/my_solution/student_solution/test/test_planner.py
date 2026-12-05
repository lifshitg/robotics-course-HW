import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped

from student_solution.prm import (
    _build_configuration_space,
    grid_to_world,
    is_collision_free,
    pose_to_grid,
)
from student_solution.a_star import a_star


def _make_pose(x: float, y: float) -> PoseStamped:
    msg = PoseStamped()
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    return msg


def test_grid_world_conversions_with_origin():
    resolution = 0.025
    origin_x, origin_y = -2.0, 1.5

    pose = _make_pose(-2.0 + 10 * resolution + 0.005, 1.5 + 20 * resolution + 0.005)
    row, col = pose_to_grid(pose, resolution, origin_x, origin_y)
    assert (row, col) == (20, 10)

    wx, wy = grid_to_world((row, col), resolution, origin_x, origin_y)
    assert wx == pytest.approx(origin_x + (10 + 0.5) * resolution)
    assert wy == pytest.approx(origin_y + (20 + 0.5) * resolution)


def test_cspace_inflation():
    resolution = 0.025
    grid = np.zeros((100, 100), dtype=np.int8)
    grid[50, 50] = 100

    cspace = _build_configuration_space(grid, resolution)

    # inside inflation radius (0.30m)
    assert bool(cspace[50, 50]) is True
    assert bool(cspace[50, 61]) is True

    # outside inflation radius
    assert bool(cspace[50, 63]) is False


def test_edge_collision_checking():
    cspace = np.zeros((40, 40), dtype=bool)
    cspace[:, 20] = True  # vertical wall

    p_left = np.array([15, 5])
    p_right = np.array([15, 35])
    p_left_2 = np.array([25, 10])

    assert is_collision_free(p_left, p_right, cspace) is False
    assert is_collision_free(p_left, p_left_2, cspace) is True


def test_a_star_shortest_path_and_disconnected():
    samples = np.array([
        [0, 0],
        [0, 1],
        [0, 2],
        [0, 3],
    ])
    graph = {
        0: {1: 1.0, 3: 10.0},
        1: {0: 1.0, 2: 1.0},
        2: {1: 1.0, 3: 1.0},
        3: {2: 1.0, 0: 10.0},
    }

    path = a_star(graph, samples, 0, 3)
    assert path == [0, 1, 2, 3]

    # disconnected graph
    disconnected_graph = {
        0: {1: 1.0},
        1: {0: 1.0},
        2: {3: 1.0},
        3: {2: 1.0},
    }
    assert a_star(disconnected_graph, samples, 0, 3) is None