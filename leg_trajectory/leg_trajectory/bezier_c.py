import numpy as np


def Bezier(p0, p1, p2, p3, N):
    t = np.linspace(0, 1, N)[:, None]

    u = 1 - t

    curve = u**3 * p0 + 3 * u**2 * t * p1 + 3 * t**2 * u * p2 + t**3 * p3

    return curve
