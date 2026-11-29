import math
import numpy as np
from scipy.ndimage import binary_dilation


def build_cspace(raw_map, resolution):
    # Robot radius and safety margin in meters
    robot_radius = 0.25
    safety_margin = 0.05
    radius = robot_radius + safety_margin

    # Treat obstacles and unknown cells as occupied
    occupied = raw_map != 0

    # Convert the planning radius from meters to cells
    cells = math.ceil(radius / resolution) + 1

    # Create an empty inflation mask
    size = 2 * cells + 1
    mask = np.zeros((size, size), dtype=bool)

    # Check every cell around the center of the mask
    for y in range(-cells, cells + 1):
        for x in range(-cells, cells + 1):

            # Calculate the distance between cell edges
            dx = max(abs(x) - 1, 0) * resolution
            dy = max(abs(y) - 1, 0) * resolution

            distance = math.sqrt(dx**2 + dy**2)

            # Include cells inside the planning radius
            if distance <= radius + 1e-12:
                mask[y + cells, x + cells] = True

    # Inflate obstacles and treat the map borders as occupied
    inflated = binary_dilation(
        occupied,
        structure=mask,
        border_value=1
    )

    # Return an occupancy grid: 0 = free, 100 = occupied
    return inflated.astype(np.int8) * 100
