"""Step 1 of the PRM: Halton (low-discrepancy) sampling of the 2-D (x, y) space.

Why Halton and not plain random?
    A Halton sequence fills the square evenly. For a PRM that matters most in narrow passages,
    where one missing sample can disconnect the roadmap.

HW02 wants three different seeds, so we use a randomised Halton sequence.
The seed picks a random 2-D offset that is added to every point modulo 1.
"""
import numpy as np


def radical_inverse(index, base):
    """Mirror the digits of `index` (written in `base`) around the radix point.

    Example, base 2: 1 -> 0.1b = 0.5, 2 (10b) -> 0.01b = 0.25, 3 (11b) -> 0.11b = 0.75.
    """
    result, scale = 0.0, 1.0 / base
    while index > 0:
        result += scale * (index % base)
        index //= base
        scale /= base
    return result


def halton_sequence(n, bases=(2, 3), start=1):
    """First `n` points of the Halton sequence in the unit square.

    Each dimension needs its own coprime base (2 and 3).
    Index 0 is skipped because it maps to the corner (0, 0).
    """
    return np.array([[radical_inverse(i, b) for b in bases]
                     for i in range(start, start + n)], dtype=float)


def halton_points(n, seed, bounds):
    """`n` randomised-Halton points scaled to `bounds = (xmin, xmax, ymin, ymax)`."""
    xmin, xmax, ymin, ymax = bounds
    shift = np.random.default_rng(seed).random(2) # Only choose rotation via seed
    unit = (halton_sequence(n) + shift) % 1.0
    return np.column_stack([xmin + unit[:, 0] * (xmax - xmin), ymin + unit[:, 1] * (ymax - ymin)])