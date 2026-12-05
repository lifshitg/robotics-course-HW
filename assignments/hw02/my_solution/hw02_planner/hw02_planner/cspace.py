import numpy as np
from scipy.ndimage import distance_transform_edt


def build_cspace(grid, resolution, radius=0.30):
    occupied = np.asarray(grid) != 0

    padded = np.pad(
        occupied, 1,
        mode="constant",
        constant_values=True
    )

    distances = distance_transform_edt(~padded)
    distances = distances[1:-1, 1:-1] * resolution

    threshold = radius + np.sqrt(2) * resolution

    return distances <= threshold


def is_free(point, cspace, resolution, origin=(0.0, 0.0)):
    x, y = point
    col = int(np.floor((x - origin[0]) / resolution))
    row = int(np.floor((y - origin[1]) / resolution))

    height, width = cspace.shape

    if not (0 <= row < height and 0 <= col < width):
        return False

    return not bool(cspace[row, col])


def edge_is_free(a, b, cspace, resolution, origin=(0.0, 0.0)):
    if not is_free(a, cspace, resolution, origin):
        return False

    if not is_free(b, cspace, resolution, origin):
        return False

    p = (np.asarray(a, dtype=float) - origin) / resolution
    q = (np.asarray(b, dtype=float) - origin) / resolution
    d = q - p

    lower = np.floor(np.minimum(p, q) - 1e-9).astype(int)
    upper = np.floor(np.maximum(p, q) + 1e-9).astype(int)

    height, width = cspace.shape

    for row in range(lower[1], upper[1] + 1):
        for col in range(lower[0], upper[0] + 1):

            if 0 <= row < height and 0 <= col < width:
                if not cspace[row, col]:
                    continue

            t_min, t_max = 0.0, 1.0

            for axis, cell in enumerate((col, row)):
                if abs(d[axis]) < 1e-12:
                    if not cell <= p[axis] <= cell + 1:
                        t_min, t_max = 1.0, 0.0
                        break
                else:
                    t1 = (cell - p[axis]) / d[axis]
                    t2 = (cell + 1 - p[axis]) / d[axis]

                    t_min = max(t_min, min(t1, t2))
                    t_max = min(t_max, max(t1, t2))

            if t_min <= t_max + 1e-10:
                return False

    return True
