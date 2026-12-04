"""Configuration space of the circular robot, built from the raw occupancy grid.

The robot is planned as a point in (x, y): obstacles are inflated by the planning radius
(0.25 m robot + 0.05 m margin = 0.30 m), so one cell lookup tests the whole robot.
Grid convention: data[row, col], column <-> X, row <-> Y, row 0 at the bottom.
"""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt


def inflate(occupied_cells, cell_size, inflation_radius):
    """Return a bool grid that is True where the robot center may NOT be.

    A cell is blocked if its center is within `inflation_radius` + half a cell diagonal
    of the nearest occupied cell center (Euclidean distance transform).
    """
    if not occupied_cells.any():
        # Nothing to grow, and the distance transform is undefined without any obstacle cell.
        return occupied_cells.copy()

    # distance_transform_edt gives, for every NONZERO cell, the distance (in cells) to
    # the nearest ZERO cell.  Occupied cells get distance 0, so they stay blocked automatically.
    distance_in_cells = distance_transform_edt(~occupied_cells)
    distance_to_obstacle = distance_in_cells * cell_size                  # metres
    obstacle_position_slack = cell_size * math.sqrt(2) / 2                # half a cell diagonal
    return distance_to_obstacle <= inflation_radius + obstacle_position_slack


class CSpace:
    """Inflated occupancy grid with point and segment collision queries."""

    def __init__(self, raw_grid, resolution, origin=(0.0, 0.0), inflation_radius=0.30):
        """Inflate `raw_grid` (0 free, 100 occupied, anything else unknown = occupied)."""
        raw_grid = np.asarray(raw_grid)
        self.resolution = float(resolution)                 # metres per cell
        self.origin_x = float(origin[0])                    # world position of cell [0, 0] corner
        self.origin_y = float(origin[1])
        self.inflation_radius = float(inflation_radius)
        self.height, self.width = raw_grid.shape            # in cells
        self.raw_occupied = raw_grid != 0
        self.inflated_blocked = inflate(self.raw_occupied, self.resolution, self.inflation_radius)

    # --- coordinate helpers -------------------------------------------------
    @property
    def extent(self):
        """(x_min, x_max, y_min, y_max) of the map in metres."""
        return (self.origin_x, self.origin_x + self.width * self.resolution,
                self.origin_y, self.origin_y + self.height * self.resolution)

    def world_to_cells(self, xy_points):
        """Map world (x, y) points to (row_indices, col_indices); indices may fall outside the grid."""
        xy_points = np.atleast_2d(np.asarray(xy_points, dtype=float))     # shape (n, 2)
        col_indices = np.floor((xy_points[:, 0] - self.origin_x) / self.resolution).astype(int)
        row_indices = np.floor((xy_points[:, 1] - self.origin_y) / self.resolution).astype(int)
        return row_indices, col_indices

    def to_occupancy_data(self):
        """Flat row-major int8 list (0 free / 100 blocked) for nav_msgs/OccupancyGrid."""
        return np.where(self.inflated_blocked, 100, 0).astype(np.int8).ravel().tolist()

    # --- collision queries --------------------------------------------------
    def points_free(self, xy_points):
        """Bool array: True where the robot center may be. Points outside the map are collisions."""
        row_indices, col_indices = self.world_to_cells(xy_points)
        inside_map = ((row_indices >= 0) & (row_indices < self.height) &
                      (col_indices >= 0) & (col_indices < self.width))
        is_free = np.zeros(len(row_indices), dtype=bool)               # outside the map stays False
        # Only look up the cells that exist.
        is_free[inside_map] = ~self.inflated_blocked[row_indices[inside_map], col_indices[inside_map]]
        return is_free

    def edge_free(self, start_point, end_point):
        """True if the whole straight segment is free, sampled every half cell, both ends included."""
        start_point = np.asarray(start_point, dtype=float)
        end_point = np.asarray(end_point, dtype=float)
        segment_length = float(np.hypot(*(end_point - start_point)))
        sample_step = self.resolution / 2
        sample_count = max(2, int(math.ceil(segment_length / sample_step)) + 1)   # at least both ends
        # fractions 0 -> 1 along the segment; point = start + fraction * (end - start)
        fractions = np.linspace(0.0, 1.0, sample_count)[:, None]
        sample_points = start_point + fractions * (end_point - start_point)
        return bool(self.points_free(sample_points).all())