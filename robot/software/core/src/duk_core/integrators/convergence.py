"""Comparable endpoint and event metrics for a step refinement study."""

from collections.abc import Callable, Sequence
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True, slots=True)
class RefinementSample:
    q: np.ndarray
    v: np.ndarray
    energy: float
    peak_slip: float | None = None
    event_time: float | None = None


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


def refinement_study(
    run_fn: Callable[[float], RefinementSample],
    steps: Sequence[float],
    *,
    difference: Callable[[np.ndarray, np.ndarray], np.ndarray],
) -> RefinementStudy:
    """Reference each run to the finest, using endpoint states and scalar metrics.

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
    errors = {
        "pose": [
            float(np.linalg.norm(difference(finest.q, sample.q))) for sample in samples
        ],
        "velocity": [float(np.linalg.norm(sample.v - finest.v)) for sample in samples],
    }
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
