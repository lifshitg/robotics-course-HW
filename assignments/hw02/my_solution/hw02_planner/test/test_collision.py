"""Full-edge checking against an independent segment and cell-square intersection test."""

from math import nan

from hw02_planner.collision import edge_is_free
import numpy as np
import pytest

ONE_CELL = np.zeros((10, 10), dtype=bool)
ONE_CELL[5, 5] = True  # the square [5, 6] x [5, 6] at resolution 1 and origin (0, 0)

TARGETED = [
    ('blocked midpoint, free endpoints', (0.5, 5.5), (9.5, 5.5), False),
    ('free parallel row', (0.5, 7.5), (9.5, 7.5), True),
    ('endpoint inside a blocked cell', (1.5, 1.5), (5.2, 5.2), False),
    ('touches only the corner (6, 6)', (3.0, 9.0), (9.0, 3.0), False),
    ('ends exactly on the corner (5, 5)', (4.0, 4.0), (5.0, 5.0), False),
    ('cuts the corner by 1e-6', (3.0, 9.0 - 1e-6), (9.0, 3.0 - 1e-6), False),
    ('misses the corner by 1e-6', (3.0, 9.0 + 1e-6), (9.0, 3.0 + 1e-6), True),
    ('along the bottom edge y = 5', (0.5, 5.0), (9.5, 5.0), False),
    ('along the right edge x = 6', (6.0, 0.5), (6.0, 9.5), False),
    ('along a free grid line y = 7', (0.5, 7.0), (9.5, 7.0), True),
    ('leaves the map', (0.5, 0.5), (-0.5, 0.5), False),
    ('NaN endpoint', (0.5, 0.5), (nan, 1.0), False),
]


def is_free(start, end, blocked=ONE_CELL, origin=(0.0, 0.0), resolution=1.0):
    return edge_is_free(blocked, start, end, origin=origin, resolution=resolution)


def touches_square(start, end, square):
    """Return whether the closed segment meets the closed square (x0, x1, y0, y1)."""
    low, high = 0.0, 1.0
    for axis, (lower, upper) in enumerate((square[:2], square[2:])):
        delta = end[axis] - start[axis]
        if delta == 0.0:
            if not lower <= start[axis] <= upper:
                return False
            continue
        enter, leave = sorted(((lower - start[axis]) / delta, (upper - start[axis]) / delta))
        low, high = max(low, enter), min(high, leave)
        if low > high:
            return False
    return True


def reference_free(blocked, start, end, origin, resolution):
    """Test the segment against every blocked square directly, in cell units (Liang-Barsky)."""
    height, width = blocked.shape
    first = [(start[axis] - origin[axis]) / resolution for axis in (0, 1)]
    last = [(end[axis] - origin[axis]) / resolution for axis in (0, 1)]
    if not all(0.0 <= x < width and 0.0 <= y < height for x, y in (first, last)):
        return False
    slack = 1e-9  # touching a blocked square counts, as with the grid tolerance of edge_is_free
    return not any(
        touches_square(first, last,
                       (column - slack, column + 1 + slack, row - slack, row + 1 + slack))
        for row, column in np.argwhere(blocked)
    )


@pytest.mark.parametrize('name, start, end, expected', TARGETED,
                         ids=[case[0] for case in TARGETED])
def test_targeted_cases(name, start, end, expected):
    assert is_free(start, end) == expected
    assert is_free(end, start) == expected
    assert reference_free(ONE_CELL, start, end, (0.0, 0.0), 1.0) == expected


def test_grid_conversion_uses_origin_and_resolution():
    blocked = np.zeros((12, 15), dtype=bool)
    blocked[2, 3] = True  # x 1.6..1.8 and y -1.6..-1.4 for origin (1, -2) and 0.2 m cells
    origin, resolution = (1.0, -2.0), 0.2
    assert not is_free((1.7, -1.5), (1.7, -1.5), blocked, origin, resolution)
    assert is_free((1.5, -1.5), (1.5, -1.5), blocked, origin, resolution)
    assert is_free((2.3, -1.9), (2.3, 0.1), blocked, origin, resolution)
    assert not is_free((1.5, -1.5), (2.0, -1.5), blocked, origin, resolution)


def test_matches_reference_on_random_maps():
    rng = np.random.default_rng(7)
    origin, resolution = np.array((1.0, -2.0)), 0.2
    size = np.array((15, 12))  # width and height in cells
    segments = 0
    for _ in range(24):
        blocked = rng.random((12, 15)) < 0.15
        for _ in range(100):
            start = origin + rng.uniform(0.0, 1.0, 2) * size * resolution
            end = origin + rng.uniform(0.0, 1.0, 2) * size * resolution
            if rng.random() < 0.3:  # grid corners and grid lines
                start = origin + rng.integers(0, size) * resolution
            start, end, corner = tuple(start), tuple(end), tuple(origin)
            expected = reference_free(blocked, start, end, corner, resolution)
            assert is_free(start, end, blocked, corner, resolution) == expected
            assert is_free(end, start, blocked, corner, resolution) == expected
            segments += 1
    assert segments == 2400


def test_rejects_bad_resolution():
    with pytest.raises(ValueError):
        is_free((0.5, 0.5), (1.5, 0.5), resolution=0.0)
