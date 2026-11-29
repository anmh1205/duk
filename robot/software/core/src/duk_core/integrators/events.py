"""Scalar event detection on accepted steps and bisection in time."""

from collections.abc import Callable, Iterable
from dataclasses import dataclass

import numpy as np

from .schemes import IntegrationPlant, Integrator, StepResult

ScalarEvent = Callable[[float, np.ndarray, np.ndarray], float]


@dataclass(frozen=True, slots=True)
class Event:
    name: str
    function: ScalarEvent
    direction: int = 0
    terminal: bool = True

    def __post_init__(self):
        if not self.name or self.direction not in (-1, 0, 1):
            raise ValueError("Provide an event name and direction in {-1, 0, 1}")

    def evaluate(self, t: float, q: np.ndarray, v: np.ndarray) -> float:
        value = float(self.function(t, q, v))
        if not np.isfinite(value):
            raise ValueError(f"Nonfinite value for event {self.name}")
        return value

    def crossed(self, before: float, after: float) -> bool:
        return (self.direction >= 0 and before < 0 <= after) or (
            self.direction <= 0 and before > 0 >= after
        )


@dataclass(frozen=True, slots=True)
class EventOccurrence:
    event: Event
    time: float
    q: np.ndarray
    v: np.ndarray


def gap_event(
    plant, wheel: int, *, terminal: bool = True, direction: int = -1
) -> Event:
    return Event(
        f"gap_{wheel}", lambda t, q, v: plant.gaps(q)[wheel], direction, terminal
    )


def lean_event(lean: ScalarEvent, threshold: float, *, terminal: bool = True) -> Event:
    """Build a departure event from a caller-supplied signed lean in radians."""
    if not np.isfinite(threshold) or threshold <= 0:
        raise ValueError("Lean threshold must be positive and finite")
    return Event("lean", lambda t, q, v: abs(lean(t, q, v)) - threshold, 1, terminal)


def locate_events(
    events: Iterable[Event],
    plant: IntegrationPlant,
    integrator: Integrator,
    t: float,
    q: np.ndarray,
    v: np.ndarray,
    end: StepResult,
    *,
    tolerance: float = 1e-8,
) -> tuple[EventOccurrence, ...]:
    """Locate endpoint-bracketed events by re-stepping with the held command.

    Localization uses the accepted scheme, including adaptive retries on
    subdivision. A step that starts exactly on a root does not repeat it.
    """
    if not np.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("Event time tolerance must be finite and positive")

    def command(_t, _q, _v):
        return end.command

    found = []
    for event in events:
        before = event.evaluate(t, q, v)
        after = event.evaluate(t + end.h, end.q, end.v)
        if not event.crossed(before, after):
            continue
        lo, hi = t, t + end.h
        state = end
        while hi - lo > tolerance and after != 0:
            middle = lo + (hi - lo) / 2
            if middle in (lo, hi):
                break
            elapsed = t
            qm, vm = q, v
            while elapsed < middle:
                partial = integrator.step(
                    plant, elapsed, qm, vm, command, middle - elapsed
                )
                elapsed += partial.h
                qm, vm = partial.q, partial.v
            value = event.evaluate(middle, qm, vm)
            if event.crossed(before, value):
                hi, state, after = middle, partial, value
            else:
                lo = middle
        found.append(EventOccurrence(event, hi, state.q, state.v))
    return tuple(sorted(found, key=lambda hit: hit.time))
