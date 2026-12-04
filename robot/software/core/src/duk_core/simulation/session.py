"""Cooperative control of a sampled run, independent of any UI or registry."""

from dataclasses import dataclass
from threading import Event

import numpy as np

from .trace import Trace


@dataclass(frozen=True, slots=True)
class SessionSnapshot:
    time: float
    trace: Trace
    q: np.ndarray
    v: np.ndarray
    status: str


class SimulationSession:
    """Advance one scenario on an owning thread.

    Only pause and cancel may be called from another thread. A step advances
    one control interval. A target between ticks stops at the next boundary.
    Schedule edits become eligible at the first *unprocessed* control tick
    at or after their requested time.
    """

    def __init__(self, *, prepare=None, cancellation=None):
        self._prepare = prepare
        self._cancel = cancellation if cancellation is not None else Event()
        self._pause = Event()
        self._run = None
        self._bundle = None
        self._edits = []

    @property
    def status(self):
        if self._run is None:
            return "idle"
        if self._run.done:
            return (
                "cancelled"
                if self._run.trace.terminal_reason == "cancelled"
                else "finished"
            )
        return "paused" if self._pause.is_set() else "running"

    @property
    def time(self) -> float:
        return self._started_run().time

    def _started_run(self):
        if self._run is None:
            raise RuntimeError("Start the session before advancing or reading it")
        return self._run

    def start(self, spec) -> "SimulationSession":
        if self._run is not None:
            raise RuntimeError("A session can start only once")
        cancelled = self._cancel.is_set
        prepared = (
            spec.prepare_session(cancelled)
            if self._prepare is None
            else self._prepare(spec, cancelled)
        )
        self._run, self._compile, self._make_bundle = prepared
        self._run.advance()
        return self

    def step(self, n_ticks: int = 1) -> float:
        if type(n_ticks) is not int or n_ticks < 1:
            raise ValueError("Provide a positive integer tick count")
        run = self._started_run()
        self._pause.clear()
        for _ in range(n_ticks):
            if run.done or self._pause.is_set():
                break
            run.advance()
        return self.time

    def run_until(self, t: float) -> float:
        if not np.isfinite(t) or t < 0:
            raise ValueError("Provide a finite nonnegative target time")
        run = self._started_run()
        self._pause.clear()
        while not run.done and not self._pause.is_set() and run.time < t:
            run.advance()
        if self._cancel.is_set() and not run.done:
            run.advance()
        return self.time

    def pause(self) -> None:
        self._pause.set()

    def cancel(self) -> None:
        self._cancel.set()

    def add_schedule(self, requested_time: float, field: str, value: object) -> None:
        if self.status != "paused" or self._cancel.is_set():
            raise RuntimeError("Pause the session before editing its schedule")
        entry, compiled = self._compile(requested_time, field, value)
        self._run.add_schedule(requested_time, field, compiled)
        self._edits.append(entry)

    def snapshot(self) -> SessionSnapshot:
        trace = self._started_run().trace.snapshot()
        channels = trace.channels
        return SessionSnapshot(
            self.time,
            trace,
            channels["q"].values[-1],
            channels["v"].values[-1],
            self.status,
        )

    def finish(self):
        run = self._started_run()
        if self._bundle is None:
            self._pause.clear()
            while not run.done:
                run.advance()
            self._bundle = self._make_bundle(run.trace, self._edits)
        return self._bundle
