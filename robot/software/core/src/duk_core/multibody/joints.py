"""Joint geometry and configuration manifold operations."""

from dataclasses import dataclass
from typing import Protocol

import numpy as np

from ..spatial import se3, so3
from ..spatial.se3 import Transform


class Joint(Protocol):
    """Joint protocol with a constant local motion subspace S."""

    nq: int
    nv: int
    S: np.ndarray

    def neutral(self): ...

    def transform(self, q) -> Transform: ...

    def integrate(self, q, v, dt): ...

    def difference(self, q0, q1): ...


def _quaternion_rotation(quaternion):
    quaternion = np.asarray(quaternion, dtype=float)
    norm = np.linalg.norm(quaternion)
    if norm == 0 or not np.isfinite(norm):
        raise ValueError("Expected a finite nonzero xyzw quaternion")
    xyz = quaternion[:3] / norm
    cross = so3.skew(xyz)
    return np.eye(3) + 2 * ((quaternion[3] / norm) * cross + cross @ cross)


def _quaternion_product(q, r):
    return np.r_[
        q[3] * r[:3] + r[3] * q[:3] + so3.skew(q[:3]) @ r[:3],
        q[3] * r[3] - q[:3] @ r[:3],
    ]


class FreeFlyer:
    """Position and xyzw quaternion, with a body-frame [linear; angular] twist."""

    nq = 7
    nv = 6
    S = np.eye(6)
    S.setflags(write=False)

    def neutral(self):
        return np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])

    def transform(self, q):
        return Transform(_quaternion_rotation(q[3:]), q[:3])

    def integrate(self, q, v, dt):
        step = dt * np.asarray(v)
        local_step = so3.left_jacobian(step[3:]) @ step[:3]
        position = self.transform(q).act(local_step)
        half_angle = np.linalg.norm(step[3:]) / 2
        delta = np.r_[0.5 * np.sinc(half_angle / np.pi) * step[3:], np.cos(half_angle)]
        quat = _quaternion_product(q[3:], delta)
        return np.r_[position, quat / np.linalg.norm(quat)]

    def difference(self, q0, q1):
        return se3.log(self.transform(q0).inverse().compose(self.transform(q1)))


@dataclass(frozen=True, slots=True)
class Revolute:
    """Scalar angle in radians about a unit axis in the joint frame."""

    axis: np.ndarray
    nq = nv = 1

    def __post_init__(self):
        axis = np.array(self.axis, dtype=float)
        if axis.shape != (3,) or not np.isclose(
            np.linalg.norm(axis), 1.0, rtol=0, atol=1e-12
        ):
            raise ValueError("Revolute axis must be a finite unit 3-vector")
        axis.setflags(write=False)
        object.__setattr__(self, "axis", axis)

    @property
    def S(self):
        return np.r_[np.zeros(3), self.axis][:, None]

    def neutral(self):
        return np.zeros(1)

    def transform(self, q):
        return Transform(so3.exp(q[0] * self.axis))

    def integrate(self, q, v, dt):
        return np.asarray(q) + dt * np.asarray(v)

    def difference(self, q0, q1):
        return np.asarray(q1) - np.asarray(q0)
