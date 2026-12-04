"""Acceleration tasks evaluated from reduced state and tree kinematics."""

from dataclasses import dataclass

import numpy as np

from ...multibody.algorithms import (
    forward_kinematics,
    frame_classical_acceleration_bias,
    frame_jacobian,
)
from ...spatial.so3 import skew


@dataclass(frozen=True, slots=True)
class TaskTerms:
    jacobian: np.ndarray
    bias: np.ndarray
    desired: np.ndarray
    weight: float = 1.0
    hard: bool = False


@dataclass(frozen=True, slots=True)
class Task:
    kind: str
    reference: float | tuple[float, ...]
    kp: float = 0.0
    kd: float = 0.0
    reference_rate: float = 0.0
    feedforward: float = 0.0
    weight: float = 1.0
    hard: bool = False

    def __post_init__(self):
        if self.kind not in {
            "pitch",
            "roll",
            "height",
            "yaw_rate",
            "forward_velocity",
            "hip_posture",
            "hip_symmetry",
            "regularization",
        }:
            raise ValueError(f"Unknown whole-body task {self.kind!r}")
        size = {"hip_posture": 2, "regularization": 10}.get(self.kind)
        ref = np.asarray(self.reference)
        if (
            ref.shape not in ((), (size,))
            or ref.dtype.kind not in "iuf"
            or not np.isfinite(ref).all()
            or not np.isfinite(
                [self.kp, self.kd, self.reference_rate, self.feedforward, self.weight]
            ).all()
            or min(self.kp, self.kd) < 0
            or self.weight <= 0
        ):
            raise ValueError(f"Invalid settings for {self.kind} task")

    def evaluate(self, context):
        value, jacobian, bias = context.feature(self.kind)
        if self.kind == "regularization":
            desired = self.reference
        elif self.kind in ("yaw_rate", "forward_velocity"):
            desired = self.feedforward + self.kd * (np.asarray(self.reference) - value)
        else:
            error = np.asarray(self.reference) - value
            if self.kind in ("pitch", "roll"):
                error = (error + np.pi) % (2 * np.pi) - np.pi
            desired = (
                self.feedforward
                + self.kp * error
                + self.kd * (self.reference_rate - jacobian @ context.v)
            )
        return TaskTerms(
            np.atleast_2d(jacobian),
            np.atleast_1d(bias),
            np.broadcast_to(desired, (np.atleast_2d(jacobian).shape[0],)),
            self.weight,
            self.hard,
        )


class TaskContext:
    """Reuse torso FK and its reduced, world-aligned derivatives across tasks."""

    def __init__(self, plant, q, v):
        model = plant.duk.model
        lift = plant.coordinates.evaluate(q, v)
        fk = forward_kinematics(model, lift.q, lift.T @ v)
        J = frame_jacobian(model, fk, "torso", "local_world_aligned")
        self.J = J @ lift.T
        self.bias = (
            frame_classical_acceleration_bias(model, fk, "torso") + J @ lift.convective
        )
        self.pose = fk.world_transforms[0]
        self.q, self.v = q, v
        self.twist = self.J @ v

    def _axes(self):
        omega = skew(self.twist[3:])
        R = self.pose.R
        J = np.stack([-skew(R[:, i]) @ self.J[3:] for i in range(3)], axis=2)
        bias = (skew(self.bias[3:]) + omega @ omega) @ R
        return J, omega @ R, bias

    def feature(self, kind):
        if kind == "height":
            return self.pose.p[2], self.J[2], self.bias[2]
        if kind == "yaw_rate":
            return self.twist[5], self.J[5], self.bias[5]
        if kind == "hip_posture":
            return self.q[7:9], np.eye(len(self.v))[6:8], np.zeros(2)
        if kind == "hip_symmetry":
            return (
                self.q[7] - self.q[8],
                np.eye(len(self.v))[6] - np.eye(len(self.v))[7],
                0.0,
            )
        if kind == "regularization":
            return None, np.eye(len(self.v)), np.zeros(len(self.v))

        J, rate, bias = self._axes()
        R = self.pose.R
        if kind == "roll":
            x, y = R[2, 2], R[2, 1]
            dx, dy = rate[2, 2], rate[2, 1]
            denominator = x * x + y * y
            if denominator < 1e-12:
                raise ValueError("Roll is undefined at vertical torso heading")
            jacobian = (x * J[2, :, 1] - y * J[2, :, 2]) / denominator
            acceleration = (x * bias[2, 1] - y * bias[2, 2]) / denominator - 2 * (
                x * dx + y * dy
            ) * (x * dy - y * dx) / denominator**2
            return np.arctan2(y, x), jacobian, acceleration

        horizontal = np.linalg.norm(R[:2, 0])
        if horizontal < 1e-6:
            raise ValueError(f"{kind} is undefined at vertical torso heading")
        heading = R[:2, 0] / horizontal
        if kind == "pitch":
            dz = rate[2, 0]
            return (
                np.arctan2(-R[2, 0], horizontal),
                -J[2, :, 0] / horizontal,
                -bias[2, 0] / horizontal - R[2, 0] * dz**2 / horizontal**3,
            )
        heading_rate = (
            (np.eye(2) - np.outer(heading, heading)) @ rate[:2, 0] / horizontal
        )
        return (
            heading @ self.twist[:2],
            heading @ self.J[:2],
            heading @ self.bias[:2] + heading_rate @ self.twist[:2],
        )
