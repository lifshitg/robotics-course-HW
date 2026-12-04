"""Configuration space for a round robot.

The robot is a disc and turning does not change its shape, so a configuration is
just its centre (x, y). The centre is allowed in a cell only if the whole disc of
radius `robot_radius` around it stays clear of every obstacle cell.

How it is computed
------------------
For each offset between two grid cells, compute the shortest distance between
their square areas. Use those offsets as a dilation kernel: a candidate cell is
blocked if any point in it is at most `robot_radius` from an obstacle square.
This is conservative for every point in a free cell without closing as much
space as a centre-to-centre distance plus two half-diagonals would.

The map border is already a ring of occupied cells, so walls are inflated by the
same rule, and unknown cells were already turned into obstacles by GridMap.
"""
import math

import numpy as np
from scipy import ndimage

from .grid import GridMap

PLANNING_RADIUS = 0.25 + 0.05   # robot footprint + safety margin (metres)


def build_configuration_space(raw: GridMap, robot_radius=PLANNING_RADIUS) -> GridMap:
    extent = math.ceil(robot_radius / raw.resolution) + 1
    offsets = np.arange(-extent, extent + 1)
    gap = np.maximum(np.abs(offsets) - 1, 0) * raw.resolution
    kernel = np.hypot(gap[:, None], gap[None, :]) <= robot_radius + 1e-12
    occupied = ndimage.binary_dilation(raw.occupied, structure=kernel)
    return GridMap(occupied=occupied,
                   resolution=raw.resolution,
                   origin_x=raw.origin_x,
                   origin_y=raw.origin_y)
