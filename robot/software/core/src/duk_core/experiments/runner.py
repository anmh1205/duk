"""Construct each run afresh and evaluate explicitly registered metrics."""

from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from ..contact.rigid import RigidContact
from ..dynamics.inverse import static_equilibrium
from ..dynamics.plant import WorldWrench
from ..integrators.convergence import (
    RefinementSample,
    local_dynamics_modes,
    refinement_study,
)
from ..integrators.events import gap_event, lean_event
from ..robot.duk import build_duk_tree
from ..robot.geometry import load_leg_geometry_json
from ..robot.parameters import load_synthetic
from ..simulation.loop import sampled_run
from ..simulation.sensors import sample_initial_error
from ..simulation.session import SimulationSession
from .bundle import RunBundle, hashes_for, input_hashes, provenance, read_inputs
from .registry import settings, standard_registry
from .schema import ScenarioSpec, _freeze


@dataclass(frozen=True, slots=True)
class MetricInput:
    trace: object
    channels: object
    plant: object
    spec: ScenarioSpec
    reference: object = None
    refinement: object = None
    settings: object = None


@dataclass(frozen=True, slots=True)
class Evaluation:
    name: str
    bundle: RunBundle
    acceptance: dict[str, bool]

    @property
    def passed(self):
        return self.bundle.terminal_reason != "contact_infeasible" and all(
            self.acceptance.values()
        )


def _factory(registry, name, path):
    try:
        return registry[name]
    except KeyError as exc:
        raise ValueError(f"{path}: unknown name {name!r}") from exc


def _initial_state(plant, spec):
    if spec["name"] == "explicit":
        return np.asarray(spec["q"]), np.asarray(spec["v"])
    stance = static_equilibrium(plant, spec["hip_angle"])
    # Build the perturbed state in reduced coordinates and lift it if required.
    q = np.r_[stance.q[:7], spec["hip_angle"], spec["hip_angle"], 0.0, 0.0]
    v = np.array(spec.get("velocity", [0.0] * 10))
    q = plant.coordinates.integrate(
        q, np.r_[0.0, 0.0, 0.0, 0.0, spec.get("lean", 0.0), 0.0, 0.0, 0.0, 0.0, 0.0]
    )
    if plant.formulation == "cut_joint":
        lift = plant.coordinates.evaluate(q, v)
        q, v = lift.q, lift.T @ v
    q[2] += spec.get("height_offset", 0.0) - np.mean(plant.gaps(q))
    if spec.get("preload"):
        normal = np.mean(stance.inverse.contact_forces[:, 2])
        q[2] -= (normal / plant.contact.stiffness) ** (
            1 / plant.contact.spring_exponent
        )
    return q, v


def _load_input(loader, path, field):
    try:
        return loader(Path(path))
    except (OSError, ValueError, KeyError) as exc:
        raise ValueError(f"scenario.{field}: {exc}") from exc


def build_plant(spec, registry=None):
    registry = standard_registry() if registry is None else registry
    data = spec.data
    parameters = _load_input(load_synthetic, data["parameter_path"], "parameter_path")
    geometry = _load_input(
        load_leg_geometry_json, data["geometry_path"], "geometry_path"
    )
    model = build_duk_tree(geometry, parameters)
    return _factory(registry.plants, data["model"], "scenario.model")(model, data)


def _schedule_value(entry, plant, path):
    value, field = entry["value"], entry["field"]
    if field == "plant.disturbance" and value is not None:
        if value["frame"] not in plant.duk.model.frames:
            raise ValueError(f"{path}.value.frame: unknown model frame")
        return WorldWrench(value["frame"], np.asarray(value["wrench"]))
    if field == "plant.contact":
        return RigidContact(value, tolerance=plant.contact.tolerance)
    return value


def _prepare_loop(spec, registry, cancelled, *, step=None):
    data = spec.data
    plant = build_plant(spec, registry)
    model = plant.duk
    plant_factory = registry.plants[data["model"]]
    controller_spec, estimator_spec, sensor_spec, scheme = (
        data[name] for name in ("controller", "estimator", "sensors", "integrator")
    )
    # The controller and estimator have their own nominal model. Plant faults
    # and disturbances never mutate their contact law or terrain assumptions.
    nominal = plant_factory(model, data)
    period = data["control_period"]
    controller = _factory(
        registry.controllers, controller_spec["name"], "scenario.controller.name"
    )(nominal, period, **controller_spec.get("settings", {}))
    estimator_settings = dict(estimator_spec.get("settings", {}))
    if estimator_spec.get("sample_initial_error"):
        estimator_settings["initial_error"] = sample_initial_error(
            data["seed"], estimator_settings["initial_std"]
        )
    estimator = _factory(
        registry.estimators, estimator_spec["name"], "scenario.estimator.name"
    )(nominal, **estimator_settings)
    sensors = _factory(registry.sensors, sensor_spec["name"], "scenario.sensors.name")(
        data.get("seed", 0), **sensor_spec.get("settings", {})
    )
    options = settings(scheme)
    substeps = options.pop("substeps", None)
    integrator = _factory(
        registry.integrators, scheme["name"], "scenario.integrator.name"
    )(**options)
    if step is not None:
        if integrator.adaptive:
            raise ValueError(
                "scenario.integrator.name: convergence requires a fixed-step scheme"
            )
        ratio = period / step
        substeps = round(ratio)
        if not np.isclose(ratio, substeps, rtol=1e-12, atol=0) or substeps < 1:
            raise ValueError(
                "scenario.control_period: convergence steps must divide the control period"
            )
    schedule = [
        (
            entry["time"],
            entry["field"],
            _schedule_value(entry, plant, f"scenario.schedule[{i}]"),
        )
        for i, entry in enumerate(data.get("schedule", ()))
    ]
    events = []
    for event in data.get("stop_conditions", ()):
        terminal = event.get("terminal", True)
        if event["name"] == "touchdown":
            events.append(gap_event(plant, event["wheel"], terminal=terminal))
        else:

            def lean(t, q, v):
                direction = model.model.bodies[0].joint.transform(q[:7]).R[:, 0]
                return np.arctan2(-direction[2], np.linalg.norm(direction[:2]))

            events.append(lean_event(lean, event["threshold"], terminal=terminal))
    run = sampled_run(
        plant,
        integrator,
        controller,
        sensors,
        estimator,
        t_final=data["duration"],
        control_period=period,
        initial_state=_initial_state(plant, data["initial_state"]),
        substeps=substeps,
        initial_command=data.get("initial_command"),
        schedule=schedule,
        events=events,
        cancelled=cancelled,
    )
    return run, plant


def _refinement_steps(steps, spec):
    steps = np.asarray(steps, dtype=float)
    if (
        steps.ndim != 1
        or steps.size < 3
        or not np.isfinite(steps).all()
        or np.any(steps <= 0)
    ):
        raise ValueError("Supply at least three finite positive refinement steps")
    if not np.allclose(steps[:-1], 2 * steps[1:], rtol=1e-12, atol=0):
        raise ValueError("Refinement steps must be successive halvings")
    # A truncated last interval would change the fixed step being compared.
    duration_ratio = spec.data["duration"] / steps
    if not np.allclose(duration_ratio, np.round(duration_ratio), rtol=1e-12, atol=0):
        raise ValueError("scenario.duration: refinement steps must divide duration")


class RunCancelled(Exception):
    """A benchmark study was cancelled before all its runs completed."""


def _refinement(
    spec,
    steps,
    registry,
    cancellation,
    inputs,
    run_provenance,
    on_refinement,
    metric_settings,
    *,
    check_stability,
):
    runs = {}
    mode_gains = ()
    trajectory = metric_settings.get("refinement_state_error") == "trajectory_max"
    for step in reversed(steps):
        if cancellation is not None and cancellation.is_set():
            raise RunCancelled
        data = spec.to_dict()
        data["integrator"]["substeps"] = round(data["control_period"] / step)
        step_spec = ScenarioSpec.from_dict(data)
        cancelled = cancellation.is_set if cancellation is not None else lambda: False
        run, plant = _prepare_loop(step_spec, registry, cancelled, step=step)
        run.advance()
        if check_stability and step == steps[-1] and not run.done:
            scheme = step_spec.data["integrator"]["name"]
            gain = getattr(registry.integrators[scheme], "damped_mode_gain", None)
            if gain is not None:
                initial = run.trace.channels
                modes = local_dynamics_modes(
                    plant, 0, *(initial[name].values[0] for name in ("q", "v", "tau"))
                )
                mode_gains = tuple(gain(modes, h) for h in steps)
        while not run.done:
            run.advance()
        if run.trace.terminal_reason == "cancelled" or cancelled():
            raise RunCancelled
        trace = run.trace
        origin = _freeze(
            run_provenance | {"parameter_status": plant.duk.parameters.status}
        )
        if on_refinement is not None:
            if input_hashes(step_spec) != hashes_for(inputs):
                raise ValueError("Input files changed during the run")
            on_refinement(
                float(step),
                RunBundle(
                    step_spec,
                    origin,
                    trace,
                    _freeze({}),
                    metric_settings=metric_settings,
                    _inputs=inputs,
                ),
            )
        if trace.terminal_reason == "contact_infeasible":
            return step_spec, trace, plant, None
        channels = trace.channels
        events = [event["time"] for row in channels["events"].values for event in row]
        valid = channels["contact_geometry_valid"].values
        slip = channels["slip_velocities"].values[valid]
        sample = RefinementSample(
            channels["q"].values if trajectory else channels["q"].values[-1],
            channels["v"].values if trajectory else channels["v"].values[-1],
            channels["energy"].values[-1],
            float(np.linalg.norm(slip, axis=-1).max()) if len(slip) else None,
            events[0] if events else None,
            trace.time if trajectory else None,
        )
        runs[step] = (step_spec, trace, plant, sample)

    resolved, trace, plant, _ = runs[steps[-1]]
    study = refinement_study(
        lambda step: runs[step][3], steps, difference=plant.difference
    )
    return resolved, trace, plant, replace(study, damped_mode_gains=mode_gains)


def _resolve(spec):
    data = spec.to_dict()
    data.setdefault("seed", 0)
    if data["integrator"]["name"] != "dopri45":
        data["integrator"].setdefault("substeps", 1)
    return ScenarioSpec.from_dict(data)


def _evaluators(registry, metrics):
    return {
        name: _factory(registry.metrics, name, f"experiment.metrics[{i}]")
        for i, name in enumerate(metrics)
    }


def _resolve_settings(evaluators, supplied, *, refinement=False):
    resolved = dict(supplied or {})
    if "tracking_rms" in evaluators:
        resolved.setdefault("tracking_target", 0)
    if refinement:
        resolved.setdefault("refinement_state_error", "endpoint")
    return _freeze(resolved)


def prepare_session(
    spec, cancelled, *, registry=None, metrics=(), reference=None, metric_settings=None
):
    registry = standard_registry() if registry is None else registry
    resolved = _resolve(spec)
    evaluators = _evaluators(registry, metrics)
    inputs = _freeze(read_inputs(resolved))
    run_provenance = provenance(resolved, hashes=hashes_for(inputs))
    run, plant = _prepare_loop(resolved, registry, cancelled)
    metric_settings = _resolve_settings(evaluators, metric_settings)

    def compile_edit(time, field, value):
        entry = {"time": time, "field": field, "value": value}
        data = resolved.to_dict()
        data["schedule"] = [entry]
        validated = ScenarioSpec.from_dict(data).to_dict()["schedule"][0]
        path = "scenario.schedule[0]"
        return validated, _schedule_value(validated, plant, path)

    def make_bundle(trace, edits):
        if edits:
            run_provenance["user_schedule"] = edits
        return _make_bundle(
            resolved,
            trace,
            plant,
            inputs,
            run_provenance,
            evaluators,
            reference,
            None,
            metric_settings,
        )

    return run, compile_edit, make_bundle


def _make_bundle(
    resolved,
    trace,
    plant,
    inputs,
    run_provenance,
    evaluators,
    reference,
    refinement,
    metric_settings,
):
    if input_hashes(resolved) != hashes_for(inputs):
        raise ValueError("Input files changed during the run")
    run_provenance["parameter_status"] = plant.duk.parameters.status
    context = MetricInput(
        trace,
        trace.channels,
        plant,
        resolved,
        reference,
        refinement,
        metric_settings,
    )
    results = (
        {}
        if trace.terminal_reason == "cancelled"
        else dict.fromkeys(evaluators)
        if trace.terminal_reason == "contact_infeasible"
        else {name: evaluate(context) for name, evaluate in evaluators.items()}
    )
    return RunBundle(
        resolved,
        _freeze(run_provenance),
        trace,
        _freeze(results),
        metric_settings=metric_settings,
        _inputs=inputs,
    )


def run_scenario(
    spec,
    *,
    registry=None,
    metrics=(),
    reference=None,
    steps=(),
    metric_settings=None,
    cancellation=None,
    on_refinement=None,
):
    registry = standard_registry() if registry is None else registry
    if not len(steps):

        def prepare(scenario, cancelled):
            return prepare_session(
                scenario,
                cancelled,
                registry=registry,
                metrics=metrics,
                reference=reference,
                metric_settings=metric_settings,
            )

        return (
            SimulationSession(prepare=prepare, cancellation=cancellation)
            .start(spec)
            .finish()
        )
    resolved = _resolve(spec)
    evaluators = _evaluators(registry, metrics)
    metric_settings = _resolve_settings(evaluators, metric_settings, refinement=True)
    inputs = _freeze(read_inputs(resolved))
    run_provenance = provenance(resolved, hashes=hashes_for(inputs))
    _refinement_steps(steps, resolved)
    resolved, trace, plant, study = _refinement(
        resolved,
        steps,
        registry,
        cancellation,
        inputs,
        run_provenance,
        on_refinement,
        metric_settings,
        check_stability=any(
            name.endswith("_order")
            or name in ("max_damped_mode_gain", "damped_mode_gains")
            for name in evaluators
        ),
    )
    run_provenance["refinement_steps"] = tuple(float(step) for step in steps)
    return _make_bundle(
        resolved,
        trace,
        plant,
        inputs,
        run_provenance,
        evaluators,
        reference,
        study,
        metric_settings,
    )


def _evaluate(name, bundle, bounds):
    accepted = {}
    for metric, limit in bounds.items():
        value = bundle.metrics[metric]
        accepted[metric] = type(value) in (float, int) and limit.get(
            "min", -np.inf
        ) <= value <= limit.get("max", np.inf)
    bundle = replace(
        bundle, acceptance_bounds=_freeze(bounds), acceptance=_freeze(accepted)
    )
    return Evaluation(name, bundle, accepted)


def _ensemble_results(pending, means, seeds):
    by_case = {}
    for case, _, bundle in pending:
        by_case.setdefault(case, []).append(bundle.metrics)
    summaries = {}
    for case, runs in by_case.items():
        summary = {}
        for name, source in means.items():
            values = [run[source] for run in runs]
            summary[name] = (
                float(np.mean(values))
                if all(
                    type(value) in (int, float) and np.isfinite(value)
                    for value in values
                )
                else None
            )
        summaries[case] = summary
    for case, name, bundle in pending:
        yield (
            case,
            name,
            replace(
                bundle,
                metrics=_freeze(dict(bundle.metrics) | summaries[case]),
                metric_settings=_freeze(
                    dict(bundle.metric_settings)
                    | {"ensemble_means": means, "ensemble_seeds": seeds}
                ),
            ),
        )


def run_experiment(
    spec,
    *,
    registry,
    sweep=True,
    steps=None,
    additional_metrics=(),
    cancellation=None,
    on_refinement=None,
):
    """Run each seed's cases, deferring ensemble verdicts until all seeds finish."""
    data = spec.data
    metrics = tuple(dict.fromkeys((*data["metrics"], *additional_metrics)))
    means = data.get("ensemble_means", {})
    pending = []
    for seed in data["seeds"]:
        reference = None
        for name, case in spec.cases(sweep=sweep):
            scenario = case.to_dict()
            scenario["seed"] = seed
            resolved = ScenarioSpec.from_dict(scenario)
            if cancellation is not None and cancellation.is_set():
                raise RunCancelled
            run_name = f"{name}--seed-{seed}"

            def retain(step, bundle):
                on_refinement(run_name, step, bundle)

            bundle = run_scenario(
                resolved,
                registry=registry,
                metrics=metrics,
                reference=reference,
                steps=data.get("refinement_steps", ()) if steps is None else steps,
                metric_settings=data.get("metric_settings"),
                cancellation=cancellation,
                on_refinement=retain if on_refinement is not None else None,
            )
            if bundle.terminal_reason == "cancelled":
                raise RunCancelled
            if reference is None:
                reference = bundle
            if means:
                pending.append((name, run_name, bundle))
            else:
                yield _evaluate(run_name, bundle, spec.acceptance_for(name))
    for case, name, bundle in _ensemble_results(pending, means, data["seeds"]):
        yield _evaluate(name, bundle, spec.acceptance_for(case))
