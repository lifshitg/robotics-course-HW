import numpy as np
from scipy.ndimage import distance_transform_edt

PLAN_RADIUS = 0.30


class CSpace:
    def __init__(self, grid, resolution, origin):
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))
        occupied = grid != 0
        clearance = distance_transform_edt(~occupied) * self.resolution
        self.occupied = occupied | (clearance < PLAN_RADIUS)
        self.height, self.width = self.occupied.shape

    def cell(self, x, y):
        col = int(np.floor((x - self.origin[0]) / self.resolution))
        row = int(np.floor((y - self.origin[1]) / self.resolution))
        return row, col

    def is_free(self, x, y):
        row, col = self.cell(x, y)
        if not (0 <= row < self.height and 0 <= col < self.width):
            return False
        return not bool(self.occupied[row, col])

    def segment_free(self, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = np.hypot(dx, dy)
        steps = max(1, int(np.ceil(length / self.resolution)))
        t = np.linspace(0.0, 1.0, steps + 1)
        xs = a[0] + t * dx
        ys = a[1] + t * dy
        cols = np.floor((xs - self.origin[0]) / self.resolution).astype(int)
        rows = np.floor((ys - self.origin[1]) / self.resolution).astype(int)
        if rows.min() < 0 or rows.max() >= self.height or cols.min() < 0 or cols.max() >= self.width:
            return False
        return not bool(np.any(self.occupied[rows, cols]))

    def extent(self):
        x0, y0 = self.origin
        return x0, x0 + self.width * self.resolution, y0, y0 + self.height * self.resolution
