"""Sampled sensing and control with commands held between ticks."""

from collections import deque
from collections.abc import Sequence
from dataclasses import dataclass, replace
from decimal import Decimal
from typing import Protocol

import numpy as np

from ..dynamics.plant import DukPlant, PlantOutput
from ..integrators.events import Event, locate_events
from ..integrators.schemes import InfeasibleContactStep, Integrator
from ..robot.coordinates import ReducedState
from .sensors import SyntheticSensors
from .trace import Trace, json_value


@dataclass(frozen=True, slots=True)
class Observation:
    time: float
    measurement: object = None
    estimate: object = None
    state: ReducedState | None = None


class Controller(Protocol):
    def step(self, t: float, observation: Observation) -> np.ndarray: ...


class Sensors(Protocol):
    def sample(
        self,
        t: float,
        plant: DukPlant,
        q: np.ndarray,
        v: np.ndarray,
        output: PlantOutput,
    ) -> object: ...


class Estimator(Protocol):
    def step(self, t: float, measurement: object) -> object: ...


@dataclass(frozen=True, slots=True)
class TruthSample:
    time: float
    q: np.ndarray
    v: np.ndarray
    state: ReducedState | None = None


class TruthObserver:
    """Explicitly expose the chosen formulation's state to the controller."""

    def sample(
        self,
        t: float,
        plant: DukPlant,
        q: np.ndarray,
        v: np.ndarray,
        output: PlantOutput,
    ) -> TruthSample:
        q, v = q.copy(), v.copy()
        state = None
        if plant.formulation == "reduced":
            state = ReducedState(q, v, tuple(output.contact_forces[:, 2] > 0))
        return TruthSample(t, q, v, state)


def _apply_schedule(pending, t, targets):
    applied = []
    while pending and pending[0][0] <= t:
        requested, field, value, origin = pending.popleft()
        root, separator, attribute = field.partition(".")
        if not separator:
            root, attribute = "plant", field
        target = targets.get(root)
        if (
            target is None
            or attribute.startswith("_")
            or not hasattr(target, attribute)
        ):
            raise ValueError(f"Unknown schedule field {field!r}")
        setattr(target, attribute, value)
        applied.append(
            {
                "field": field,
                "value": json_value(value),
                "requested_time": requested,
                "effective_time": t,
            }
        )
        if origin == "user":
            applied[-1]["source"] = origin
    return applied


def last_control_time(t_final, control_period):
    """Last controller tick strictly before the end, including startup."""
    period = Decimal(str(control_period))
    last_tick = int(Decimal(str(t_final)) / period)
    if last_tick and float(last_tick * period) >= t_final:
        last_tick -= 1
    return float(last_tick * period)


def sampled_run(
    plant: DukPlant,
    integrator: Integrator,
    controller: Controller,
    sensors: Sensors | None = None,
    estimator: Estimator | None = None,
    *,
    t_final: float,
    control_period: float,
    initial_state: tuple[np.ndarray, np.ndarray],
    substeps: int | None = None,
    initial_command: np.ndarray | None = None,
    adaptive: bool | None = None,
    schedule: Sequence[tuple[float, str, object]] | None = None,
    events: Sequence[Event] | None = None,
    event_tolerance: float = 1e-8,
    cancelled=lambda: False,
):
    """Run from t=0. Schedule attributes apply in place before sensing at ticks.

    Unqualified schedule fields belong to the plant. Qualified fields may use
    plant, controller, sensors or estimator. Sensors at a tick use the command
    held immediately before that tick (zero at startup unless initial_command is supplied). The controller sees
    the returned measurement and estimate. Event detection brackets accepted
    step endpoints. The final sample carries the command active at termination.
    Control ticks after initialization occur only before t_final.
    """
    if (
        not np.isfinite([t_final, control_period]).all()
        or t_final < 0
        or control_period <= 0
    ):
        raise ValueError(
            "Provide a finite nonnegative final time and a positive control period"
        )
    if adaptive is None:
        adaptive = integrator.adaptive
    if adaptive != integrator.adaptive or (adaptive and substeps is not None):
        raise ValueError("Choose either an adaptive integrator or fixed substeps")
    if substeps is None:
        substeps = 1
    if not isinstance(substeps, int) or substeps <= 0:
        raise ValueError("Substeps must be a positive integer")
    pending = deque()
    for requested, field, value in sorted(schedule or (), key=lambda entry: entry[0]):
        if not np.isfinite(requested) or requested < 0 or not field:
            raise ValueError(
                "Schedule needs a nonnegative finite time and a field name"
            )
        json_value(value)
        pending.append((requested, field, value, "spec"))
    targets = {
        "plant": plant,
        "controller": controller,
        "sensors": sensors,
        "estimator": estimator,
    }
    q, v = (np.array(item, dtype=float) for item in initial_state)
    source = (
        "truth"
        if isinstance(sensors, TruthObserver)
        else "sensors"
        if sensors is not None
        else "none"
    )
    specs = {
        "q": ("mixed", plant.formulation, "sampled_state"),
        "v": ("mixed", plant.formulation, "sampled_state"),
        "tau": ("N m", "actuators", "held_command"),
        "contact_forces": ("N", "wheel contact", "sampled_state"),
        "gaps": ("m", "terrain normal", "sampled_state"),
        "slip_velocities": ("m/s", "wheel contact tangents", "sampled_state"),
        "contact_geometry_valid": ("", "wheel contact", "sampled_state"),
        "contact_feasibility": ("", "", "event"),
        "energy": ("J", "", "sampled_state"),
        "schedule": ("", "", "event"),
        "events": ("", "", "event"),
    }
    report_control = hasattr(controller, "last_report")
    if report_control:
        specs["control"] = ("", "", "event")
    if estimator is not None:
        specs["estimate"] = ("", "", "event")
    if plant.formulation == "cut_joint":
        specs["loop_residual"] = ("m", "torso x/z at C", "sampled_state")
    trace = Trace(
        specs,
        metadata={
            "observation_source": source,
            "parameter_status": plant.duk.parameters.status,
        },
    )
    t, tick, proposal = 0.0, 0, control_period
    # Multiply on the decimal control clock before mapping each tick to a float.
    period = Decimal(str(control_period))
    n_actuators = plant.duk.S.shape[1]
    tau = (
        np.zeros(n_actuators)
        if initial_command is None
        else np.array(initial_command, dtype=float)
    )
    if tau.shape != (n_actuators,) or not np.isfinite(tau).all():
        raise ValueError("Initial command must contain a finite torque per actuator")
    applied, hits = [], []
    control_report, estimate = None, None
    reason = "t_final"

    def command(_t, _q, _v):
        return tau

    def record(output=None):
        if output is None:
            output = plant.acceleration(t, q, v, tau)
        gaps, slip, valid = output.contact_observables
        sample = dict(
            q=q,
            v=v,
            tau=tau,
            contact_forces=output.contact_forces,
            gaps=gaps,
            slip_velocities=slip,
            contact_geometry_valid=valid,
            contact_feasibility=output.feasibility,
            energy=plant.energy(q, v),
            schedule=applied,
            events=hits,
        )
        if report_control:
            sample["control"] = control_report
        if estimator is not None:
            sample["estimate"] = estimate if hasattr(estimate, "state") else None
        if "loop_residual" in specs:
            sample["loop_residual"] = output.loop_residual
        trace.append(t, **sample)

    def reject(time, report):
        trace.append_event(
            "events",
            {
                "name": "contact_infeasible",
                "time": time,
                "terminal": True,
                "feasibility": report,
            },
        )
        return "contact_infeasible"

    def ticks():
        nonlocal t, q, v, tau, tick, proposal, reason
        nonlocal applied, hits, control_report, estimate
        interval_start = None
        while True:
            if cancelled():
                record()
                return "cancelled"
            interval_imu = None
            if interval_start is not None and isinstance(sensors, SyntheticSensors):
                interval_imu = sensors.sample_interval(t, plant, interval_start, q, v)
            applied = _apply_schedule(pending, t, targets)
            measurement = None
            if sensors is not None:
                measurement = sensors.sample(
                    t, plant, q, v, plant.acceleration(t, q, v, tau)
                )
                if interval_imu is not None:
                    measurement = replace(measurement, interval_imu=interval_imu)
            estimate = estimator.step(t, measurement) if estimator is not None else None
            state = (
                measurement.state
                if isinstance(sensors, TruthObserver)
                else getattr(estimate, "state", None)
            )
            tau = np.array(
                controller.step(t, Observation(t, measurement, estimate, state)),
                dtype=float,
            )
            if tau.shape != (plant.duk.S.shape[1],) or not np.isfinite(tau).all():
                raise ValueError("Controller must return a finite torque per actuator")
            control_report = controller.last_report if report_control else None
            output = plant.acceleration(t, q, v, tau)
            record(output)
            if output.feasibility is not None and not output.feasibility.feasible:
                return reject(t, output.feasibility)
            estimate = None
            if t == t_final:
                break
            yield t
            if cancelled():
                return "cancelled"
            interval_start = t, q, v
            tick += 1
            boundary = min(float(tick * period), t_final)
            start = t
            span = boundary - start
            applied, hits = [], []
            index = 0
            terminal = False
            while t < boundary:
                index += 1
                target = (
                    boundary
                    if adaptive or index == substeps
                    else start + span * index / substeps
                )
                h = min(proposal, target - t) if adaptive else target - t
                try:
                    result = integrator.step(plant, t, q, v, command, h)
                    occurrences = (
                        locate_events(
                            events,
                            plant,
                            integrator,
                            t,
                            q,
                            v,
                            result,
                            tolerance=event_tolerance,
                        )
                        if events
                        else ()
                    )
                except InfeasibleContactStep as exc:
                    return reject(exc.time, exc.feasibility)
                next_time = target if result.h == target - t else t + result.h
                next_q, next_v = result.q, result.v
                hits = []
                for occurrence in occurrences:
                    hits.append(
                        {
                            "name": occurrence.event.name,
                            "time": occurrence.time,
                            "terminal": occurrence.event.terminal,
                        }
                    )
                    if occurrence.event.terminal:
                        next_time, next_q, next_v = (
                            occurrence.time,
                            occurrence.q,
                            occurrence.v,
                        )
                        reason, terminal = occurrence.event.name, True
                        break
                record_endpoint = (
                    terminal or next_time < boundary or next_time == t_final
                )
                endpoint = None if terminal else result.contact_endpoint
                if endpoint is None and (
                    record_endpoint or output.feasibility is not None
                ):
                    endpoint = plant.acceleration(next_time, next_q, next_v, tau)
                if endpoint is not None:
                    report = endpoint.feasibility
                    if report is not None and not report.feasible:
                        return reject(next_time, report)
                t, q, v, proposal = next_time, next_q, next_v, result.next_h
                if record_endpoint:
                    record(endpoint)
                if terminal:
                    break
            if terminal or t == t_final:
                break
        return reason

    return SampledRun(
        trace, pending, ticks(), last_control_time(t_final, control_period)
    )


class SampledRun:
    """A sampled loop suspended after each recorded control tick."""

    def __init__(self, trace, pending, ticks, last_control_time):
        self.trace, self._pending, self._ticks = trace, pending, ticks
        self._last_control_time = last_control_time
        self.time = 0.0
        self.done = False

    def advance(self):
        if self.done:
            return
        try:
            self.time = next(self._ticks)
        except StopIteration as end:
            self.done = True
            self.trace.freeze(terminal_reason=end.value)
            self.time = float(self.trace.time[-1])

    def add_schedule(self, requested, field, value):
        if self.time >= self._last_control_time or requested > self._last_control_time:
            raise ValueError(
                "scenario.schedule[0].time: no eligible control tick remains"
            )
        self._pending.append((requested, field, value, "user"))
        ordered = sorted(self._pending, key=lambda entry: entry[0])
        self._pending.clear()
        self._pending.extend(ordered)


def run_sampled(plant, integrator, controller, sensors=None, estimator=None, **options):
    """Run the sampled loop to completion using the same ticks as a session."""
    run = sampled_run(plant, integrator, controller, sensors, estimator, **options)
    while not run.done:
        run.advance()
    return run.trace
