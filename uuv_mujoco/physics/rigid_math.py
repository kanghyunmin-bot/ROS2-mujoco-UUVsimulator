"""Small vector operations shared by the CPU physics adapters."""
import numpy as np


def _cross(a, b):
    # The hot loop always handles exactly one pair of three-vectors.
    return np.array((a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]))
