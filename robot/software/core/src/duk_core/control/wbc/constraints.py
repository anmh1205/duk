"""Rigid rolling constraints and an inscribed polygonal friction cone."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True, slots=True)
class Rows:
    matrix: np.ndarray
    lower: np.ndarray
    upper: np.ndarray
    category: str

    @classmethod
    def equality(cls, matrix, target, category):
        return cls(matrix, target, target, category)

    def violation(self, x):
        value = self.matrix @ x
        return float(
            max(
                0,
                np.max(self.lower - value, initial=0),
                np.max(value - self.upper, initial=0),
            )
        )


@dataclass(frozen=True, slots=True)
class Limits:
    torque: tuple[float, ...]
    hip_position: tuple[float, float]
    hip_speed: float
    lookahead: float
    friction: tuple[float, float]
    minimum_normal: float
    facets: int = 4
    gap_gain: float = 0.0
    normal_speed_gain: float = 0.0

    def __post_init__(self):
        if (
            len(self.torque) != 4
            or len(self.hip_position) != 2
            or len(self.friction) != 2
            or not np.isfinite(
                [
                    *self.torque,
                    *self.hip_position,
                    *self.friction,
                    self.hip_speed,
                    self.lookahead,
                    self.minimum_normal,
                    self.gap_gain,
                    self.normal_speed_gain,
                ]
            ).all()
            or min(*self.torque, self.hip_speed, self.lookahead) <= 0
            or self.hip_position[0] >= self.hip_position[1]
            or min(
                *self.friction,
                self.minimum_normal,
                self.gap_gain,
                self.normal_speed_gain,
            )
            < 0
            or type(self.facets) is not int
            or self.facets < 3
        ):
            raise ValueError("Invalid torque, hip, force or friction limits")

    def rows(self, terms, state):
        n = len(terms.mass)
        size = n + 4 + 6
        dynamics = np.column_stack(
            (terms.mass, -terms.actuation, -terms.jacobians.reshape(6, n).T)
        )
        yield Rows.equality(dynamics, -terms.bias, "dynamics")
        lower, upper = np.full(size, -np.inf), np.full(size, np.inf)
        lower[n : n + 4], upper[n : n + 4] = -np.asarray(self.torque), self.torque
        lower[6:8], upper[6:8] = self._hip_acceleration_bounds(state)
        angles = 2 * np.pi * (np.arange(self.facets) + 0.5) / self.facets
        normals = np.column_stack((np.cos(angles), np.sin(angles)))
        for i, (rolling, mu) in enumerate(
            zip(state.rolling, self.friction, strict=True)
        ):
            index = n + 4 + 3 * i
            if not rolling:
                lower[index : index + 3] = upper[index : index + 3] = 0
                continue
            lower[index + 2] = self.minimum_normal
            J = np.zeros((3, size))
            J[:, :n] = terms.jacobians[i]
            target = -terms.contact_biases[i].copy()
            target[2] -= (
                self.gap_gain * terms.gaps[i]
                + self.normal_speed_gain * terms.contact_velocities[i, 2]
            )
            yield Rows.equality(J, target, "contact")

            pyramid = np.zeros((self.facets, size))
            pyramid[:, index : index + 2] = normals
            pyramid[:, index + 2] = -mu * np.cos(np.pi / self.facets)
            yield Rows(
                pyramid,
                np.full(self.facets, -np.inf),
                np.zeros(self.facets),
                "friction",
            )
        yield Rows(np.eye(size), lower, upper, "bounds")

    def _hip_acceleration_bounds(self, state):
        q, v = state.q[7:9], state.v[6:8]
        lo, hi = self.hip_position
        horizon = self.lookahead
        low = np.maximum(
            2 * (lo - q - horizon * v) / horizon**2, (-self.hip_speed - v) / horizon
        )
        high = np.minimum(
            2 * (hi - q - horizon * v) / horizon**2, (self.hip_speed - v) / horizon
        )
        # Enforce travel at any interior extremum of the constant-acceleration path.
        for i, (position, speed) in enumerate(zip(q, v)):
            if not lo <= position <= hi or abs(speed) > self.hip_speed:
                low[i], high[i] = np.inf, -np.inf
            elif speed > 0 and 2 * (hi - position) < speed * horizon:
                high[i] = (
                    min(high[i], -(speed**2) / (2 * (hi - position)))
                    if position < hi
                    else -np.inf
                )
            elif speed < 0 and 2 * (position - lo) < -speed * horizon:
                low[i] = (
                    max(low[i], speed**2 / (2 * (position - lo)))
                    if position > lo
                    else np.inf
                )
        return low, high
