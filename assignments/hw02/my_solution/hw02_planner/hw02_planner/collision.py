"""Check straight edges against the blocked cells of a configuration-space grid."""

from math import ceil, floor, isfinite

import numpy as np

GRID_TOLERANCE = 1e-9


def edge_is_free(
    blocked: np.ndarray,
    start: tuple[float, float],
    end: tuple[float, float],
    *,
    origin: tuple[float, float],
    resolution: float,
) -> bool:
    """Return whether the full segment avoids blocked cells on an axis-aligned map."""
    if not isfinite(resolution) or resolution <= 0.0:
        raise ValueError('Map resolution must be positive and finite')

    height, width = blocked.shape
    limits = np.array([width, height])
    endpoints = (np.asarray((start, end), dtype=float) - origin) / resolution
    if not np.all((0.0 <= endpoints) & (endpoints < limits)):
        return False

    first, last = endpoints
    delta = last - first
    crossings = [np.array([0.0, 1.0])]
    for axis in range(2):
        if delta[axis] == 0.0:
            continue
        low, high = sorted((first[axis], last[axis]))
        lines = np.arange(floor(low) + 1, ceil(high))
        crossings.append((lines - first[axis]) / delta[axis])

    points = first + np.concatenate(crossings)[:, None] * delta
    # At a grid line or corner, include every cell sharing the point.
    lower = np.floor(points - GRID_TOLERANCE).astype(np.intp)
    upper = np.floor(points + GRID_TOLERANCE).astype(np.intp)
    x_low, y_low = np.clip(lower, 0, limits - 1).T
    x_high, y_high = np.clip(upper, 0, limits - 1).T

    return not np.any(
        blocked[y_low, x_low]
        | blocked[y_low, x_high]
        | blocked[y_high, x_low]
        | blocked[y_high, x_high]
    )
