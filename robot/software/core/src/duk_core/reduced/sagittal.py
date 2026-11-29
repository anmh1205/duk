"""Symmetric sagittal restriction of the reduced DUK dynamics."""

from dataclasses import dataclass

import numpy as np

from ..dynamics.plant import DukPlant
from ..robot.fourbar import passive_angle_kinematics, solve_leg_pose
from ..spatial.so3 import skew


@dataclass(frozen=True, slots=True)
class SagittalLift:
    q: np.ndarray
    v: np.ndarray
    tangent: np.ndarray
    convective: np.ndarray


@dataclass(frozen=True, slots=True)
class SagittalTerms:
    mass: np.ndarray
    bias: np.ndarray
    actuation: np.ndarray
    gaps: np.ndarray
    rolling_jacobian: np.ndarray
    rolling_bias: np.ndarray


class SagittalPlant:
    """Coordinates are torso x, z, CCW pitch, common hip, absolute CCW spin.

    Positive CCW pitch and spin rotate about world −y. Inputs retain the four
    individual DUK actuator signs. Rolling rows are [normal L/R, heading L/R].
    """

    def __init__(self, plant: DukPlant):
        if plant.formulation != "reduced":
            raise ValueError("Sagittal restriction requires the reduced DUK plant")
        self.plant = plant

    def lift(self, position: np.ndarray, velocity: np.ndarray) -> SagittalLift:
        x, z, pitch, hip, spin = position
        carrier, _ = passive_angle_kinematics(
            self.plant.duk.geometry, solve_leg_pose(self.plant.duk.geometry, hip)
        )
        q = np.r_[
            x,
            0,
            z,
            0,
            -np.sin(pitch / 2),
            0,
            np.cos(pitch / 2),
            hip,
            hip,
            spin - pitch - carrier.angle,
            spin - pitch - carrier.angle,
        ]
        rotation = self.plant.duk.model.bodies[0].joint.transform(q[:7]).R
        tangent = np.zeros((self.plant.coordinates.nv, 5))
        tangent[:3, :2] = rotation.T[:, [0, 2]]
        tangent[4, 2] = -1
        tangent[6:8, 3] = 1
        tangent[8:, 2:] = [-1, -carrier.first, 1]
        v = tangent @ velocity
        convective = np.zeros_like(v)
        convective[:3] = -skew(v[3:6]) @ v[:3]
        convective[8:] = -carrier.second * velocity[3] ** 2
        return SagittalLift(q, v, tangent, convective)

    def terms(self, position: np.ndarray, velocity: np.ndarray) -> SagittalTerms:
        lift = self.lift(position, velocity)
        terms = self.plant.terms(lift.q, lift.v)
        tangent, convective = lift.tangent, lift.convective
        J = np.concatenate((terms.jacobians[:, 2], terms.jacobians[:, 0]))
        bias = np.r_[terms.contact_biases[:, 2], terms.contact_biases[:, 0]]
        return SagittalTerms(
            tangent.T @ terms.mass @ tangent,
            tangent.T @ (terms.bias + terms.mass @ convective),
            tangent.T @ terms.actuation,
            terms.gaps,
            J @ tangent,
            bias + J @ convective,
        )
