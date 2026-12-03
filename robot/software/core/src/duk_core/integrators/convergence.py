"""Comparable endpoint and event metrics for a step refinement study."""

from collections.abc import Callable, Sequence
from dataclasses import dataclass

import numpy as np

from .schemes import _chart_rate


@dataclass(frozen=True, slots=True)
class RefinementSample:
    q: np.ndarray
    v: np.ndarray
    energy: float
    peak_slip: float | None = None
    event_time: float | None = None
    time: np.ndarray | None = None


@dataclass(frozen=True, slots=True)
class RefinementMetric:
    errors: tuple[float | None, ...]
    orders: tuple[float | None, ...]


def adjacent_orders(errors):
    """Adjacent error ratios for step sizes related by successive halvings."""
    return tuple(
        float(np.log2(left / right)) if left and right else None
        for left, right in zip(errors, errors[1:])
    )


@dataclass(frozen=True, slots=True)
class RefinementStudy:
    steps: tuple[float, ...]
    metrics: dict[str, RefinementMetric]
    damped_mode_gains: tuple[float | None, ...] = ()


def local_dynamics_modes(plant, t, q, v, tau, *, epsilon=1e-7):
    """Eigenvalues of the frozen, held-command flow in the local state chart."""

    def rate(delta, velocity):
        configuration = plant.integrate(q, delta, 1.0)
        return np.r_[
            _chart_rate(plant, delta, velocity),
            plant.acceleration(t, configuration, velocity, tau).a,
        ]

    jacobian = np.column_stack(
        [
            (rate(dq, v + dv) - rate(-dq, v - dv)) / (2 * epsilon)
            for dq, dv in (np.split(d, 2) for d in epsilon * np.eye(2 * len(v)))
        ]
    )
    return np.linalg.eigvals(jacobian)


def _state_errors(finest, sample, difference, stride):
    if sample.time is None:
        return (
            float(np.linalg.norm(difference(finest.q, sample.q))),
            float(np.linalg.norm(sample.v - finest.v)),
        )
    reference_time = finest.time[::stride]
    if reference_time.shape != sample.time.shape or not np.allclose(
        reference_time, sample.time, atol=0, rtol=8 * np.finfo(float).eps
    ):
        return None, None
    if sample is finest:
        return 0.0, 0.0
    pose = max(
        np.linalg.norm(difference(q, p))
        for q, p in zip(finest.q[::stride], sample.q, strict=True)
    )
    velocity = np.linalg.norm(sample.v - finest.v[::stride], axis=-1).max()
    return float(pose), float(velocity)


def refinement_study(
    run_fn: Callable[[float], RefinementSample],
    steps: Sequence[float],
    *,
    difference: Callable[[np.ndarray, np.ndarray], np.ndarray],
) -> RefinementStudy:
    """Reference each run to the finest, using states and scalar metrics.

    With sampled time arrays, compare states on the common nested grid and
    report the largest error, otherwise compare the endpoints.

    Missing events/peaks have missing errors. Pairwise orders with zero
    error or a missing value are undefined, including the reference pair.
    """
    steps = tuple(float(h) for h in steps)
    if (
        len(steps) < 2
        or not np.isfinite(steps).all()
        or min(steps) <= 0
        or not np.allclose(steps[1:], np.array(steps[:-1]) / 2, rtol=1e-12, atol=0)
    ):
        raise ValueError("Supply a positive step and successive halvings")
    samples = [run_fn(h) for h in steps]
    finest = samples[-1]
    state_errors = [
        _state_errors(finest, sample, difference, round(step / steps[-1]))
        for step, sample in zip(steps, samples, strict=True)
    ]
    pose, velocity = zip(*state_errors, strict=True)
    errors = {"pose": pose, "velocity": velocity}
    for name in ("energy", "event_time", "peak_slip"):
        reference = getattr(finest, name)
        values = [getattr(sample, name) for sample in samples]
        errors[name] = [
            abs(value - reference)
            if reference is not None and value is not None
            else None
            for value in values
        ]
    return RefinementStudy(
        steps,
        {
            name: RefinementMetric(
                tuple(values),
                adjacent_orders(values),
            )
            for name, values in errors.items()
        },
    )
