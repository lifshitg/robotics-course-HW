"""Configuration space: the inflated grid, and the point and segment checks."""

import math

import numpy as np
from scipy.ndimage import binary_dilation


def edge_distance_kernel(planning_radius: float, resolution: float) -> np.ndarray:
    """Boolean stamp: True at offsets (dy, dx) that a blocked cell forbids.

    The array is (2k+1) x (2k+1), centred on the blocked cell; index
    [k + dy, k + dx] is the offset of dy rows and dx columns. An offset is
    forbidden when the edge-to-edge distance between the two squares is less
    than the planning radius.
    """
    limit = planning_radius / resolution          # radius in cells (may be fractional)
    k = math.ceil(limit) + 1                      # gap |d| - 1 < limit  =>  |d| <= ceil(limit)
    offsets = np.arange(-k, k + 1)
    dy, dx = np.meshgrid(offsets, offsets, indexing='ij')
    gap_x = np.maximum(np.abs(dx) - 1, 0)         # whole cells between the two squares
    gap_y = np.maximum(np.abs(dy) - 1, 0)
    return np.hypot(gap_x, gap_y) < limit


class ConfigurationSpace:
    """The inflated grid, and the two questions the planner asks it."""

    def __init__(self, grid, resolution: float, origin: tuple[float, float],
                 planning_radius: float, edge_check_step: float):
        """Build the inflated grid from a raw occupancy array.

        `grid` is the raw map as a (height, width) array; `resolution` is metres
        per cell; `origin` is the (x, y) of the grid's lower-left corner;
        `edge_check_step` is the spacing, in metres, of the points that
        segment_is_free() checks.
        """
        grid = np.asarray(grid)
        self.resolution = float(resolution)
        self.origin_x, self.origin_y = float(origin[0]), float(origin[1])
        self.height, self.width = grid.shape
        self.edge_check_step = float(edge_check_step)

        # Physical obstacles. "!= 0" so that unknown cells (-1) count as occupied,
        # as the handout requires. The border cells are occupied, so walls are included.
        self.blocked = grid != 0

        # C-space obstacles: stamp the kernel on every blocked cell
        # ("| blocked" keeps them forbidden even for radius 0, where the kernel is empty).
        kernel = edge_distance_kernel(planning_radius, self.resolution)
        self.inflated = binary_dilation(self.blocked, structure=kernel) | self.blocked

    @property
    def bounds(self) -> tuple[float, float, float, float]:
        """(x_min, x_max, y_min, y_max) of the map in metres: where to sample."""
        return (self.origin_x, self.origin_x + self.width * self.resolution,
                self.origin_y, self.origin_y + self.height * self.resolution)

    def world_to_grid(self, x, y):
        """(x, y) in metres -> (row, column) of the cell that contains the point.

        Accepts scalars or numpy arrays. Not range checked: callers check bounds.
        """
        column = np.floor_divide(np.subtract(x, self.origin_x), self.resolution)
        row = np.floor_divide(np.subtract(y, self.origin_y), self.resolution)
        return row.astype(int), column.astype(int)

    def _inside(self, rows, columns) -> bool:
        """All (row, column) inside the grid. Check this before indexing: a negative
        index would silently wrap around the array."""
        rows_inside = np.all((0 <= rows) & (rows < self.height))
        columns_inside = np.all((0 <= columns) & (columns < self.width))
        return bool(rows_inside and columns_inside)

    def is_free(self, x: float, y: float) -> bool:
        """True when the robot centre may be placed at (x, y); outside the map is not free."""
        row, column = self.world_to_grid(x, y)
        if not self._inside(row, column):
            return False
        return not bool(self.inflated[row, column])

    def segment_is_free(self, a, b) -> bool:
        """True when the whole segment a -> b stays inside free C-space.

        The segment is sampled at ceil(length / step) + 1 evenly spaced points,
        both endpoints included. An edge that leaves the map is rejected.
        """
        a = np.asarray(a, dtype=float)
        b = np.asarray(b, dtype=float)
        count = math.ceil(math.hypot(*(b - a)) / self.edge_check_step) + 1
        t = np.linspace(0.0, 1.0, count)
        rows, columns = self.world_to_grid(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        if not self._inside(rows, columns):
            return False
        return not bool(self.inflated[rows, columns].any())
