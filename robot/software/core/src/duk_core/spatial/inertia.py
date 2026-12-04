"""Rigid-body inertia in [linear; angular] spatial ordering."""

from dataclasses import dataclass

import numpy as np

from .so3 import skew


@dataclass(frozen=True, slots=True)
class SpatialInertia:
    """Mass, CoM offset, and rotational inertia about the CoM in SI."""

    mass: float
    com: np.ndarray
    I_com: np.ndarray

    def __post_init__(self):
        if not np.isfinite(self.mass) or self.mass <= 0:
            raise ValueError("Mass must be finite and positive")
        com = np.array(self.com, dtype=float)
        tensor = np.array(self.I_com, dtype=float)
        if com.shape != (3,) or not np.isfinite(com).all():
            raise ValueError("CoM must contain three finite coordinates")
        if (
            tensor.shape != (3, 3)
            or not np.isfinite(tensor).all()
            or not np.allclose(
                tensor, tensor.T, atol=1e-12 * np.max(np.abs(tensor)), rtol=0
            )
        ):
            raise ValueError("CoM inertia must be a finite symmetric 3×3 matrix")
        tensor = 0.5 * (tensor + tensor.T)
        moments = np.linalg.eigvalsh(tensor)
        if moments[0] <= 0:
            raise ValueError("CoM inertia must be positive definite")
        if moments[2] > moments[0] + moments[1] + 1e-12 * moments[2]:
            raise ValueError(
                "Principal moments violate the inertia triangle inequality"
            )
        com.setflags(write=False)
        tensor.setflags(write=False)
        object.__setattr__(self, "com", com)
        object.__setattr__(self, "I_com", tensor)

    def matrix(self):
        """Map a [linear; angular] twist to momentum about the frame origin."""
        c = skew(self.com)
        matrix = np.zeros((6, 6))
        matrix[:3, :3] = self.mass * np.eye(3)
        matrix[3:, :3] = self.mass * c
        matrix[:3, 3:] = -self.mass * c
        matrix[3:, 3:] = self.I_com - self.mass * (c @ c)
        return matrix

    def transform(self, transform):
        """Express this inertia in the parent frame of the transform."""
        return SpatialInertia(
            self.mass,
            transform.act(self.com),
            transform.R @ self.I_com @ transform.R.T,
        )

    def __add__(self, other):
        mass = self.mass + other.mass
        com = self.com + (other.mass / mass) * (other.com - self.com)
        offset = skew(other.com - self.com)
        reduced_mass = self.mass * (other.mass / mass)
        return SpatialInertia(
            mass, com, self.I_com + other.I_com - reduced_mass * (offset @ offset)
        )
