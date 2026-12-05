"""Build a conservative configuration-space grid for the circular robot."""

from math import ceil, isfinite

import numpy as np
from scipy.ndimage import binary_dilation

PLANNING_RADIUS_M = 0.30


def build_cspace(data, *, width: int, height: int, resolution: float) -> np.ndarray:
    """Return a row-major grid where true cells are blocked for the robot center."""
    if width < 1 or height < 1 or not isfinite(resolution) or resolution <= 0.0:
        raise ValueError('Map dimensions and resolution must be positive and finite')

    occupied = np.asarray(data).reshape(height, width) != 0
    reach = ceil(PLANNING_RADIUS_M / resolution) + 1
    offsets = np.arange(-reach, reach + 1)

    # Check the gap between cell squares so a free cell is safe across its full area.
    gap = np.maximum(np.abs(offsets) - 1, 0) * resolution
    tolerance = PLANNING_RADIUS_M * np.finfo(np.float32).eps
    footprint = np.hypot(gap[:, None], gap[None, :]) <= PLANNING_RADIUS_M + tolerance

    return binary_dilation(occupied, structure=footprint, border_value=1)
