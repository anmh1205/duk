"""Compose post-run metric factories with the experiment registry."""

import numpy as np

from ..dynamics.inverse import static_equilibrium
from ..experiments.registry import standard_registry
from ..spatial import so3
from . import control, convergence, estimation, mechanics


def _channel(context, name):
    channel = context.channels.get(name)
    return channel.values if channel is not None else None


def _angles(context):
    base = context.plant.duk.model.bodies[0].joint
    values = np.array(
        [control.pose_angles(base.transform(q[:7]).R) for q in _channel(context, "q")]
    )
    initial = context.spec.data["initial_state"]
    if initial["name"] == "stance":
        q = static_equilibrium(context.plant, initial["hip_angle"]).q
        values[:, 0] -= control.pose_angles(base.transform(q[:7]).R)[0]
    return values.T


def _speed(context):
    base = context.plant.duk.model.bodies[0].joint
    values = []
    for q, v in zip(_channel(context, "q"), _channel(context, "v"), strict=True):
        R = base.transform(q[:7]).R
        values.append(R[:2, 0] @ (R @ v[:3])[:2] / np.linalg.norm(R[:2, 0]))
    return np.asarray(values)


def _control(context, measure):
    reports = _channel(context, "control")
    return measure(context.trace.time, reports) if reports is not None else 0


def _samples(context):
    estimates = _channel(context, "estimate")
    if estimates is None:
        return ()
    return [(i, sample) for i, sample in enumerate(estimates) if sample is not None]


def _estimator_count(context, predicate):
    return sum(predicate(sample) for _, sample in _samples(context))


def _estimate_error(context, measure):
    base = context.plant.duk.model.bodies[0].joint
    q, v = _channel(context, "q"), _channel(context, "v")
    errors = []
    for i, sample in _samples(context):
        R = base.transform(q[i, :7]).R
        rotation = so3.log(np.asarray(sample["orientation"]).T @ R)
        velocity = R @ v[i, :3] - sample["velocity_world"]
        if measure == "orientation":
            errors.append(rotation)
        elif measure == "velocity":
            errors.append(velocity)
        elif sample["covariance"] is not None:
            sensor = context.spec.data["sensors"]["settings"]["imu"]
            error = np.r_[
                rotation,
                velocity,
                sensor["gyro_bias"] - np.asarray(sample["gyro_bias"]),
                sensor["acceleration_bias"] - np.asarray(sample["acceleration_bias"]),
            ]
            errors.append(estimation.nees(error, sample["covariance"]))
    if not errors:
        return None
    return float(np.mean(errors)) if measure == "nees" else estimation.rmse(errors)


def _qp_priority(context):
    values = []
    reports = _channel(context, "control")
    for report in reports if reports is not None else ():
        if not report:
            continue
        qp = report.get("primary", report).get("qp")
        if qp and qp["status"] == "solved":
            values.append(qp["priority_violation"])
    return max(values, default=None)


def benchmark_registry():
    registry = standard_registry()
    registry.metrics.update(
        {
            "energy_drift": lambda c: mechanics.energy_drift(_channel(c, "energy")),
            "penetration": lambda c: mechanics.penetration(_channel(c, "gaps")),
            "peak_slip": lambda c: mechanics.peak_slip(_channel(c, "slip_velocities")),
            "constraint_residual": lambda c: (
                mechanics.constraint_residual(_channel(c, "loop_residual"))
                if _channel(c, "loop_residual") is not None
                else 0.0
            ),
            "touchdown_time": lambda c: next(
                (
                    event["time"]
                    for row in _channel(c, "events")
                    for event in row
                    if event["name"].startswith("gap_")
                ),
                None,
            ),
            "peak_lean": lambda c: control.peak_angles(*_angles(c))[0],
            "peak_roll": lambda c: control.peak_angles(*_angles(c))[1],
            "final_lean": lambda c: float(abs(_angles(c)[0][-1])),
            "settling_time": lambda c: control.settling_time(
                c.trace.time, _angles(c)[0], c.settings["lean_threshold"]
            ),
            "tracking_rms": lambda c: control.tracking_rms(
                c.trace.time, _speed(c) - c.settings.get("tracking_target", 0)
            ),
            "effort_rms": lambda c: control.effort_rms(
                c.trace.time, _channel(c, "tau")
            ),
            "effort_peak": lambda c: control.effort_peak(_channel(c, "tau")),
            "saturation_time": lambda c: _control(c, control.saturation_time),
            "fallback_time": lambda c: _control(c, control.fallback_time),
            "qp_failures": lambda c: _control(
                c,
                lambda t, r: control.qp_failure_count(
                    t, r, c.spec.data["control_period"]
                ),
            ),
            "priority_violation": _qp_priority,
            "orientation_rmse": lambda c: _estimate_error(c, "orientation"),
            "velocity_rmse": lambda c: _estimate_error(c, "velocity"),
            "mean_nees": lambda c: _estimate_error(c, "nees"),
            "slip_rejections": lambda c: _estimator_count(
                c, lambda sample: any(sample["slip"])
            ),
            "dropout_ticks": lambda c: _estimator_count(
                c,
                lambda sample: (
                    not (sample["imu_available"] and sample["encoders_available"])
                ),
            ),
        }
    )
    for quantity in ("normal_min", "normal_max", "tangent_peak"):
        registry.metrics[quantity] = lambda c, key=quantity: (
            mechanics.contact_force_extrema(_channel(c, "contact_forces"))[key]
        )
    for quantity in ("pose", "velocity"):
        registry.metrics[f"formulation_{quantity}_error"] = lambda c, key=quantity: (
            mechanics.formulation_agreement(
                c.plant, c.trace, c.reference.trace if c.reference is not None else None
            )[key]
        )
    for quantity in ("pose", "velocity", "energy", "peak_slip", "event_time"):
        registry.metrics[f"{quantity}_errors"] = lambda c, key=quantity: (
            list(convergence.errors_at_steps(c.refinement, key).items())
            if c.refinement is not None
            else None
        )
        registry.metrics[f"{quantity}_order"] = lambda c, key=quantity: (
            convergence.observed_order(c.refinement, key)
            if c.refinement is not None
            else None
        )
    return registry
