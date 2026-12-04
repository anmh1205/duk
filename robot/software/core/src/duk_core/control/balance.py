"""Fixed-hip sagittal LQR and independent hip posture control."""

from dataclasses import dataclass

import numpy as np

from ..dynamics.inverse import static_equilibrium
from ..multibody.algorithms import forward_kinematics, frame_jacobian
from ..reduced.pendulum import LockedHipPendulum
from .lqr import bryson_weights, discrete_lqr


@dataclass(frozen=True, slots=True)
class BalanceReport:
    mode: str
    status: str
    saturated: bool
    requested: np.ndarray
    applied: np.ndarray
    detail: str | None = None


class BalanceLQR:
    """Track a forward speed, optionally with a position anchor on flat terrain.

    The symmetric WIP uses the mean observed hip angle. A gain table, when
    supplied, clamps to its endpoints and linearly interpolates in between.
    Hip gravity feedforward is the static inverse solution at the held posture.
    """

    def __init__(
        self,
        plant,
        *,
        period,
        hip_reference,
        hip_kp,
        hip_kd,
        torque_limits,
        state_scales,
        effort_scale,
        target_speed=0.0,
        hold_position=True,
        schedule_angles=(),
    ):
        self.plant = plant
        self.period = period
        self.hip_reference = hip_reference
        self.hip_kp, self.hip_kd = hip_kp, hip_kd
        self.torque_limits = np.asarray(torque_limits, dtype=float)
        self.target_speed = target_speed
        self.anchor = None
        self.hold_position = hold_position
        self.cost, self.effort_cost = bryson_weights(state_scales, effort_scale)
        self.angles = np.asarray(schedule_angles, dtype=float)
        if (
            plant.formulation != "reduced"
            or self.cost.shape != (4, 4)
            or self.torque_limits.shape != (4,)
            or not np.isfinite(self.torque_limits).all()
            or np.any(self.torque_limits <= 0)
            or not np.isfinite(
                [hip_reference, hip_kp, hip_kd, period, target_speed]
            ).all()
            or min(hip_kp, hip_kd) < 0
            or period <= 0
            or self.angles.ndim != 1
            or not np.isfinite(self.angles).all()
            or np.any(np.diff(self.angles) <= 0)
        ):
            raise ValueError("Invalid reduced balance model or LQR settings")
        self.feedforward = static_equilibrium(plant, hip_reference).tau[:2]
        self.table = np.array([self._design(angle) for angle in self.angles])
        self.last_report: BalanceReport | None = None

    def _design(self, angle):
        pendulum = LockedHipPendulum(self.plant, angle)
        a, b = pendulum.aggregate.linearize()
        start = 0 if self.hold_position else 1
        gain = discrete_lqr(
            a[start:, start:],
            b[start:],
            self.cost[start:, start:],
            self.effort_cost,
            self.period,
        ).gain.ravel()
        return np.r_[pendulum.upright_pitch, gain]

    def _feedback(self, state):
        q, v = state.q, state.v
        plant = self.plant
        model = plant.duk.model
        full_q, full_v = plant.to_full(q, v)
        fk = forward_kinematics(model, full_q, full_v)
        torso = fk.world_transforms[0].R
        horizontal = np.linalg.norm(torso[:2, 0])
        if horizontal < 1e-6:
            raise ValueError("Balance LQR requires a nonvertical torso heading")
        heading = torso[:2, 0] / horizontal
        wheels = [model.bodies[wheel.body].name for wheel in plant.duk.wheels]
        axle_position = np.mean(
            [fk.world_transforms[w.body].p for w in plant.duk.wheels], axis=0
        )
        axle_speed = np.mean(
            [
                (frame_jacobian(model, fk, wheel, "local_world_aligned") @ full_v)[:2]
                @ heading
                for wheel in wheels
            ]
        )
        angle = float(np.mean(q[7:9]))
        coefficients = (
            np.array(
                [np.interp(angle, self.angles, component) for component in self.table.T]
            )
            if self.angles.size
            else self._design(angle)
        )
        upright, gain = coefficients[0], coefficients[1:]
        pitch = np.arctan2(-torso[2, 0], np.linalg.norm(torso[:2, 0]))
        lateral = np.r_[-heading[1], heading[0], 0]
        pitch_rate = lateral @ torso @ v[3:6]
        if self.anchor is None:
            self.anchor = axle_position
        error = [axle_speed - self.target_speed, pitch + upright, pitch_rate]
        if self.hold_position:
            error.insert(0, (axle_position - self.anchor)[:2] @ heading)
        wheel = gain @ error / 2  # Relative spin axis is canonical CCW.
        hips = (
            self.feedforward
            + self.hip_kp * (self.hip_reference - q[7:9])
            - self.hip_kd * v[6:8]
        )
        return np.r_[hips, wheel, wheel]

    def step(self, t, observation):
        state = observation.state
        status = "solved"
        detail = None
        requested = np.zeros(4)
        if state is None:
            status = "missing_state"
        else:
            try:
                requested = self._feedback(state)
            except ValueError as exc:
                status, detail = "invalid_state", str(exc)
        applied = np.clip(requested, -self.torque_limits, self.torque_limits)
        self.last_report = BalanceReport(
            "balance",
            status,
            bool(np.any(applied != requested)),
            requested,
            applied,
            detail,
        )
        return applied
