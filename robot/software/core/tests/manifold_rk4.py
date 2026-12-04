"""Local exponential-chart RK4 for dynamics verification."""

import numpy as np

from duk_core.spatial.motion import crm


def step(integrate, acceleration, q, v, dt):
    """RK4 on a recentered exponential chart of SE(3) × R^n.

    Dexp right inverse uses the Bernoulli series through degree six. Each
    chart is recentered at every step; increments in these tests are small.
    """

    def slope(position, speed):
        ad = crm(position[:6])
        ad2 = ad @ ad
        ad4 = ad2 @ ad2
        inverse = np.eye(6) + ad / 2 + ad2 / 12 - ad4 / 720 + ad4 @ ad2 / 30240
        rate = np.r_[inverse @ speed[:6], speed[6:]]
        return dt * rate, dt * acceleration(integrate(q, position), speed)

    p1, v1 = slope(np.zeros_like(v), v)
    p2, v2 = slope(p1 / 2, v + v1 / 2)
    p3, v3 = slope(p2 / 2, v + v2 / 2)
    p4, v4 = slope(p3, v + v3)
    return (
        integrate(q, (p1 + 2 * p2 + 2 * p3 + p4) / 6),
        v + (v1 + 2 * v2 + 2 * v3 + v4) / 6,
    )
