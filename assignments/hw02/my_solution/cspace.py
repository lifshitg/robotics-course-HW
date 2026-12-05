from nav_msgs.msg import OccupancyGrid, MapMetaData
from std_msgs.msg import Header
import numpy as np
from scipy.ndimage import binary_dilation
from typing import Tuple

MARGIN_RADIUS = 0.3

class CSpace:
    grid: np.ndarray
    info: MapMetaData

    def __init__(self, map: OccupancyGrid):
        self.info = map.info

        height = self.info.height
        width = self.info.width
        resolution = self.info.resolution
        radius = int(np.ceil(MARGIN_RADIUS / resolution))

        cspace = np.array(map.data, dtype=np.int8).reshape(height, width).T
        cspace[[0, -1], :] = 100
        cspace[:, [0, -1]] = 100

        x, y = np.ogrid[-radius:radius + 1, -radius:radius + 1]

        struct = (x ** 2) + (y ** 2) <= radius ** 2
        occupied = binary_dilation(cspace, structure=struct)

        self.grid = np.where(occupied, 100, 0).astype(np.int8)

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        return (int(x // self.info.resolution), int(y // self.info.resolution))

    def grid_to_world(self, x: int, y: int) -> Tuple[float, float]:
        return ((x + 0.5) * self.info.resolution, (y + 0.5) * self.info.resolution)

    def world_to_grid_np(self, pts) -> Tuple[np.ndarray, np.ndarray]:
        pts = np.asarray(pts)
        idx = np.floor(pts / self.info.resolution).astype(np.intp)
        return idx[..., 0], idx[..., 1]

    def point_free(self, q) -> bool:
        return self.grid[self.world_to_grid_np(q)] == 0

    def path_free(self, a, b) -> bool:
        dist = np.linalg.norm(b - a)
        steps = int(np.ceil(dist / (self.info.resolution / 2)))

        if steps <= 1:
            return True

        t = np.linspace(0.0, 1.0, steps + 1)[:, None] # reshape t into (len(t), 1)
        pts = a + t * (b - a)

        x, y = self.world_to_grid_np(pts)
        return not np.any(self.grid[x, y])


    def to_occupancy_grid(self, header: Header) -> OccupancyGrid:
        msg = OccupancyGrid()
        msg.header = header
        msg.info = self.info
        msg.data = np.asarray(self.grid).T.ravel(order="C")

        return msg
