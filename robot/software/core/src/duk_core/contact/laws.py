"""Unilateral compliance and isotropic regularized Coulomb friction."""

from dataclasses import dataclass
from typing import Literal

import numpy as np
from numpy.typing import ArrayLike


@dataclass(frozen=True, slots=True)
class ContactForces:
    normal: np.ndarray
    tangent: np.ndarray
    dissipated_power: np.ndarray


@dataclass(frozen=True, slots=True)
class CompliantContact:
    """Spring–damper or Hunt–Crossley law in SI.

    Hunt–Crossley uses damping as the coefficient c in k δ^p (1 + c δdot).
    Its exponent is supplied by the caller. The linear law uses damping in N s/m.
    """

    stiffness: float
    damping: float
    slip_scale: float
    normal_law: Literal["linear", "hunt_crossley"] = "linear"
    exponent: float | None = None

    def __post_init__(self):
        if (
            not np.isfinite([self.stiffness, self.damping, self.slip_scale]).all()
            or min(self.stiffness, self.slip_scale) <= 0
            or self.damping < 0
            or self.normal_law not in ("linear", "hunt_crossley")
            or (self.normal_law == "hunt_crossley" and self.exponent is None)
            or (
                self.exponent is not None
                and (not np.isfinite(self.exponent) or self.exponent <= 0)
            )
        ):
            raise ValueError(
                "Invalid stiffness, damping, slip scale, exponent or normal law"
            )

    @property
    def spring_exponent(self) -> float:
        return 1.0 if self.normal_law == "linear" else float(self.exponent)

    def potential(self, gap: ArrayLike) -> np.ndarray:
        """Stored elastic energy per contact in joules."""
        power = self.spring_exponent + 1
        return (
            self.stiffness
            * np.maximum(-np.asarray(gap, dtype=float), 0) ** power
            / power
        )

    def forces(
        self,
        gap: ArrayLike,
        normal_speed: ArrayLike,
        tangential_speed: ArrayLike,
        friction: ArrayLike,
    ) -> ContactForces:
        """Broadcast over contacts with one or two components on the last tangent axis.

        Positive normal speed separates the wheel from the surface. Dissipated
        power is positive and includes the effect of clipping the normal force.
        """
        gap, vn, vt, mu = (
            np.asarray(value, dtype=float)
            for value in (gap, normal_speed, tangential_speed, friction)
        )
        if (
            vt.ndim == 0
            or vt.shape[-1] not in (1, 2)
            or not all(np.isfinite(value).all() for value in (gap, vn, vt, mu))
            or np.any(mu < 0)
        ):
            raise ValueError(
                "Provide finite contact data, nonnegative friction and one or two tangents"
            )
        shape = np.broadcast_shapes(gap.shape, vn.shape, vt.shape[:-1], mu.shape)
        gap, vn, mu = (np.broadcast_to(value, shape) for value in (gap, vn, mu))
        vt = np.broadcast_to(vt, (*shape, vt.shape[-1]))
        spring = self.stiffness * np.maximum(-gap, 0) ** self.spring_exponent
        damping = self.damping if self.normal_law == "linear" else self.damping * spring
        normal = np.where(gap <= 0, np.maximum(spring - damping * vn, 0), 0)
        speed = (
            np.abs(vt[..., 0])
            if vt.shape[-1] == 1
            else np.hypot(vt[..., 0], vt[..., 1])
        )
        direction = np.divide(
            vt, speed[..., None], out=np.zeros_like(vt), where=speed[..., None] > 0
        )
        with np.errstate(over="ignore"):
            tangent = (
                -(mu * normal * np.tanh(speed / self.slip_scale))[..., None] * direction
            )
        return ContactForces(
            normal, tangent, (spring - normal) * vn - np.sum(tangent * vt, axis=-1)
        )
