"""Configuration space: cell-square distance, unknown cells, boundary and row-major indexing."""

from itertools import product
from math import hypot

from hw02_planner.cspace import build_cspace, PLANNING_RADIUS_M
import numpy as np
import pytest


def direct_cspace(values, width, height, resolution):
    """Block each cell whose square lies within the planning radius of an occupied square."""
    reach = int(PLANNING_RADIUS_M / resolution) + 2
    blocked = np.zeros((height, width), dtype=bool)
    for row, column in product(range(height), range(width)):
        for d_row, d_column in product(range(-reach, reach + 1), repeat=2):
            other_row, other_column = row + d_row, column + d_column
            inside = 0 <= other_row < height and 0 <= other_column < width
            if inside and values[other_row * width + other_column] == 0:
                continue  # free cell; cells outside the map count as occupied
            gap = hypot(max(abs(d_row) - 1, 0), max(abs(d_column) - 1, 0)) * resolution
            if gap <= PLANNING_RADIUS_M + 1e-9:
                blocked[row, column] = True
                break
    return blocked


def one_cell(value, size=101):
    """Return a row-major map with a single non-free cell in the middle."""
    values = np.zeros((size, size), dtype=np.int8)
    values[size // 2, size // 2] = value
    return values.ravel()


@pytest.mark.parametrize('resolution, width, height, obstacles', [
    (0.1, 30, 20, [(5, 7, 100), (12, 20, -1), (17, 3, 100)]),
    (0.05, 40, 30, [(9, 11, -1), (20, 28, 100)]),
    (0.025, 60, 44, [(15, 20, 100), (30, 45, -1)]),
])
def test_matches_direct_calculation(resolution, width, height, obstacles):
    values = [0] * (width * height)
    for row, column, value in obstacles:  # (row, column, value) in a non-square map
        values[row * width + column] = value
    blocked = build_cspace(values, width=width, height=height, resolution=resolution)
    assert blocked.shape == (height, width)
    assert blocked.any() and not blocked.all()
    assert np.array_equal(blocked, direct_cspace(values, width, height, resolution))


def test_one_obstacle_blocks_545_cells():
    blocked = build_cspace(one_cell(100), width=101, height=101, resolution=0.025)
    assert blocked[30:71, 30:71].sum() == 545
    # 12 free cells between the squares is exactly 0.30 m, so the 13th cell is still blocked
    assert blocked[50, 63] and not blocked[50, 64]


def test_float32_resolution_gives_the_same_grid():
    # nav_msgs/MapMetaData stores the resolution as float32 (0.02500000037...)
    received = float(np.float32(0.025))
    assert np.array_equal(
        build_cspace(one_cell(100), width=101, height=101, resolution=0.025),
        build_cspace(one_cell(100), width=101, height=101, resolution=received),
    )


def test_unknown_cells_are_occupied():
    blocked = build_cspace(one_cell(-1), width=101, height=101, resolution=0.025)
    assert blocked[30:71, 30:71].sum() == 545


def test_room_boundary_is_occupied():
    blocked = build_cspace([0] * (60 * 70), width=70, height=60, resolution=0.025)
    column = blocked[:, 35]
    assert column[:13].all() and not column[13:47].any() and column[47:].all()


def test_rejects_bad_map_metadata():
    with pytest.raises(ValueError):
        build_cspace([], width=0, height=0, resolution=0.025)
    with pytest.raises(ValueError):
        build_cspace([0] * 4, width=2, height=2, resolution=float('nan'))
