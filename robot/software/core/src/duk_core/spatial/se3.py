"""Rigid transforms and SE(3) maps in [linear; angular] order."""

from dataclasses import dataclass, field

import numpy as np

from . import so3


@dataclass(frozen=True, slots=True)
class Transform:
    """Pose of a child frame in a parent frame, mapping x to R x + p."""

    R: np.ndarray = field(default_factory=lambda: np.eye(3))
    p: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def __post_init__(self):
        rotation = np.asarray(self.R, dtype=float)
        position = np.asarray(self.p, dtype=float)
        if rotation.shape != (3, 3) or position.shape != (3,):
            raise ValueError("Expected a (3, 3) rotation and (3,) translation")
        object.__setattr__(self, "R", rotation)
        object.__setattr__(self, "p", position)

    def compose(self, other):
        """Apply another transform, then this transform."""
        return Transform(self.R @ other.R, self.act(other.p))

    def inverse(self):
        return Transform(self.R.T, -self.R.T @ self.p)

    def act(self, point):
        """Map a point in child coordinates into parent coordinates."""
        return self.R @ point + self.p

    def action(self):
        """Plücker motion action on [linear; angular] vectors."""
        result = np.zeros((6, 6))
        result[:3, :3] = result[3:, 3:] = self.R
        result[:3, 3:] = so3.skew(self.p) @ self.R
        return result

    def dual_action(self):
        """Power-dual force action on [force; torque] vectors."""
        result = np.zeros((6, 6))
        result[:3, :3] = result[3:, 3:] = self.R
        result[3:, :3] = so3.skew(self.p) @ self.R
        return result


def exp(twist):
    """Integrate a constant local twist over unit time."""
    rho, phi = np.asarray(twist).reshape(2, 3)
    return Transform(so3.exp(phi), so3.left_jacobian(phi) @ rho)


def log(transform):
    """Principal SE(3) logarithm as a [linear; angular] vector."""
    phi = so3.log(transform.R)
    return np.r_[so3.left_jacobian_inverse(phi) @ transform.p, phi]
