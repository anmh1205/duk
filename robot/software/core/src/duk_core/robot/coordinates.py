"""Analytic closed-chain configuration lift and its velocity derivatives."""

from dataclasses import dataclass

import numpy as np

from .duk import DukModel
from .fourbar import passive_angle_kinematics, solve_leg_pose
from .parameters import SIDES


@dataclass(frozen=True, slots=True)
class ReducedState:
    """Observed reduced configuration, tangent and per-wheel rolling belief."""

    q: np.ndarray
    v: np.ndarray
    rolling: tuple[bool, bool]


@dataclass(frozen=True, slots=True)
class CoordinateLift:
    q: np.ndarray
    T: np.ndarray
    convective: np.ndarray


@dataclass(frozen=True, slots=True)
class ReducedCoordinates:
    """Use y = [p, xyzw, hip L/R, relative spin L/R].

    The tangent is [local base linear, local base angular, hip L/R rates,
    spin L/R rates]. The base and actuated rows of T are constant identities.
    """

    duk: DukModel
    nq = 11
    nv = 10

    def integrate(self, y, velocity, dt=1.0):
        base = self.duk.model.bodies[0].joint
        return np.r_[
            base.integrate(y[:7], velocity[:6], dt),
            np.asarray(y[7:]) + dt * np.asarray(velocity[6:]),
        ]

    def difference(self, y0, y1):
        base = self.duk.model.bodies[0].joint
        return np.r_[base.difference(y0[:7], y1[:7]), np.subtract(y1[7:], y0[7:])]

    def evaluate(self, y, velocity=None):
        """Return Φ(y), T(y) and Tdot(y) velocity for the configured branch."""
        y = np.asarray(y, dtype=float)
        velocity = np.zeros(self.nv) if velocity is None else np.asarray(velocity)
        if (
            y.shape != (self.nq,)
            or velocity.shape != (self.nv,)
            or not np.isfinite(y).all()
            or not np.isfinite(velocity).all()
        ):
            raise ValueError(
                "Expected finite reduced configuration and tangent vectors"
            )
        duk = self.duk
        q = np.empty(duk.model.nq)
        tangent = np.zeros((duk.model.nv, self.nv))
        bias = np.zeros(duk.model.nv)
        q[duk.q_slices["torso"]] = y[:7]
        tangent[duk.v_slices["torso"], :6] = np.eye(6)
        for i, side in enumerate(SIDES):
            hip = y[7 + i]
            pose = solve_leg_pose(duk.geometry, hip)
            carrier, rocker = passive_angle_kinematics(duk.geometry, pose)
            q[duk.q_slices[f"AB_{side}"]] = hip
            q[duk.q_slices[f"BCO_{side}"]] = carrier.angle - (
                duk.geometry.da_angle_rad - hip
            )
            q[duk.q_slices[f"CD_{side}"]] = rocker.angle
            q[duk.q_slices[f"wheel_{side}"]] = y[9 + i]
            tangent[duk.v_slices[f"AB_{side}"], 6 + i] = 1
            tangent[duk.v_slices[f"BCO_{side}"], 6 + i] = carrier.first + 1
            tangent[duk.v_slices[f"CD_{side}"], 6 + i] = rocker.first
            tangent[duk.v_slices[f"wheel_{side}"], 8 + i] = 1
            bias[duk.v_slices[f"BCO_{side}"]] = carrier.second * velocity[6 + i] ** 2
            bias[duk.v_slices[f"CD_{side}"]] = rocker.second * velocity[6 + i] ** 2
        return CoordinateLift(q, tangent, bias)

    def phi(self, y):
        """Full tree configuration at a reduced configuration y."""
        return self.evaluate(y).q

    def tangent(self, y):
        """Map reduced velocities to full tree velocities."""
        return self.evaluate(y).T

    def convective(self, y, velocity):
        """Acceleration contribution Tdot times the reduced velocity."""
        return self.evaluate(y, velocity).convective
