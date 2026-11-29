"""Time steppers in a recentered exponential chart of SE(3) × Rⁿ."""

from dataclasses import dataclass
from typing import Protocol

import numpy as np

from ..spatial.motion import crm


class IntegrationPlant(Protocol):
    lie_algebra_size: int

    def integrate(self, q: np.ndarray, v: np.ndarray, dt: float) -> np.ndarray: ...

    def difference(self, q0: np.ndarray, q1: np.ndarray) -> np.ndarray: ...

    def acceleration(self, t: float, q: np.ndarray, v: np.ndarray, tau: np.ndarray): ...


class Command(Protocol):
    def __call__(self, t: float, q: np.ndarray, v: np.ndarray) -> np.ndarray: ...


@dataclass(frozen=True, slots=True)
class StepResult:
    q: np.ndarray
    v: np.ndarray
    h: float
    next_h: float
    command: np.ndarray
    error_norm: float | None = None
    rejections: int = 0


class Integrator(Protocol):
    adaptive: bool

    def step(
        self,
        plant: IntegrationPlant,
        t: float,
        q: np.ndarray,
        v: np.ndarray,
        tau_fn: Command,
        h: float,
    ) -> StepResult: ...


def _check_step(t, h):
    if not np.isfinite(t + h) or h <= 0 or t + h <= t:
        raise ValueError("Step must advance to a finite time")


def _chart_rate(plant, delta, velocity):
    # The O(delta^8) truncation contributes beyond the order of both schemes.
    if getattr(plant, "lie_algebra_size", 0) == 0:
        return velocity
    ad = crm(delta[:6])
    square = ad @ ad
    fourth = square @ square
    inverse = np.eye(6) + ad / 2 + square / 12 - fourth / 720 + fourth @ square / 30240
    return np.r_[inverse @ velocity[:6], velocity[6:]]


def _stages(plant, t, q, v, tau, h, nodes, rows):
    position_rates = []
    acceleration = []
    for node, row in zip(nodes, rows):
        delta = h * (np.asarray(row) @ position_rates) if row else np.zeros_like(v)
        velocity = v + h * (np.asarray(row) @ acceleration) if row else v
        configuration = plant.integrate(q, delta, 1.0)
        position_rates.append(_chart_rate(plant, delta, velocity))
        acceleration.append(
            plant.acceleration(t + node * h, configuration, velocity, tau).a
        )
    return np.asarray(position_rates), np.asarray(acceleration)


class SemiImplicitEuler:
    adaptive = False

    def step(
        self,
        plant: IntegrationPlant,
        t: float,
        q: np.ndarray,
        v: np.ndarray,
        tau_fn: Command,
        h: float,
    ) -> StepResult:
        _check_step(t, h)
        tau = np.array(tau_fn(t, q, v), dtype=float)
        velocity = v + h * plant.acceleration(t, q, v, tau).a
        return StepResult(plant.integrate(q, velocity, h), velocity, h, h, tau)


class ExplicitRK4:
    adaptive = False

    def step(
        self,
        plant: IntegrationPlant,
        t: float,
        q: np.ndarray,
        v: np.ndarray,
        tau_fn: Command,
        h: float,
    ) -> StepResult:
        _check_step(t, h)
        tau = np.array(tau_fn(t, q, v), dtype=float)
        dq, dv = _stages(
            plant,
            t,
            q,
            v,
            tau,
            h,
            (0, 0.5, 0.5, 1),
            ((), (0.5,), (0, 0.5), (0, 0, 1)),
        )
        weights = np.array([1, 2, 2, 1]) / 6
        return StepResult(
            plant.integrate(q, weights @ dq, h), v + h * (weights @ dv), h, h, tau
        )


_DP_NODES = (0, 1 / 5, 3 / 10, 4 / 5, 8 / 9, 1, 1)
_DP_ROWS = (
    (),
    (1 / 5,),
    (3 / 40, 9 / 40),
    (44 / 45, -56 / 15, 32 / 9),
    (19372 / 6561, -25360 / 2187, 64448 / 6561, -212 / 729),
    (9017 / 3168, -355 / 33, 46732 / 5247, 49 / 176, -5103 / 18656),
    (35 / 384, 0, 500 / 1113, 125 / 192, -2187 / 6784, 11 / 84),
)
_DP_HIGH = np.array((*_DP_ROWS[-1], 0))
_DP_LOW = np.array(
    [5179 / 57600, 0, 7571 / 16695, 393 / 640, -92097 / 339200, 187 / 2100, 1 / 40]
)


@dataclass(frozen=True, slots=True)
class DormandPrince45:
    """Embedded 5(4) scheme. Each call returns one accepted step and a proposal.

    Configuration errors are tangent differences. Their relative scale uses
    the accepted local displacement. Velocity scales use both endpoint rates.
    Each component must meet its scaled tolerance.
    """

    rtol: float = 1e-6
    atol: float = 1e-9
    max_step: float = np.inf
    adaptive = True

    def __post_init__(self):
        if (
            not np.isfinite([self.rtol, self.atol]).all()
            or self.rtol < 0
            or self.atol <= 0
            or not self.max_step > 0
        ):
            raise ValueError(
                "Use finite nonnegative rtol, positive atol and positive max_step"
            )

    def step(
        self,
        plant: IntegrationPlant,
        t: float,
        q: np.ndarray,
        v: np.ndarray,
        tau_fn: Command,
        h: float,
    ) -> StepResult:
        _check_step(t, h)
        h = min(h, self.max_step)
        tau = np.array(tau_fn(t, q, v), dtype=float)
        for rejections in range(50):
            _check_step(t, h)
            dq, dv = _stages(plant, t, q, v, tau, h, _DP_NODES, _DP_ROWS)
            q5 = plant.integrate(q, _DP_HIGH @ dq, h)
            q4 = plant.integrate(q, _DP_LOW @ dq, h)
            v5 = v + h * (_DP_HIGH @ dv)
            v4 = v + h * (_DP_LOW @ dv)
            q_scale = self.atol + self.rtol * np.abs(plant.difference(q, q5))
            v_scale = self.atol + self.rtol * np.maximum(np.abs(v), np.abs(v5))
            error = float(
                max(
                    np.max(np.abs(plant.difference(q4, q5)) / q_scale),
                    np.max(np.abs(v5 - v4) / v_scale),
                )
            )
            if not np.isfinite(error):
                raise RuntimeError("Nonfinite embedded integration error")
            factor = 5.0 if error == 0 else float(np.clip(0.9 * error**-0.2, 0.2, 5.0))
            if error <= 1:
                return StepResult(
                    q5, v5, h, min(h * factor, self.max_step), tau, error, rejections
                )
            h *= factor
        raise RuntimeError("Dormand–Prince failed to satisfy the local tolerance")
