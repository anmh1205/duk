"""Mechanics metrics over a run trace."""

import numpy as np


def energy_drift(energy):
    energy = np.asarray(energy)
    return float(np.max(np.abs(energy - energy[0])))


def constraint_residual(residual):
    return float(np.max(np.abs(residual), initial=0))


def penetration(gaps):
    return float(np.max(-np.asarray(gaps), initial=0))


def peak_slip(slip):
    return float(np.max(np.linalg.norm(slip, axis=-1), initial=0))


def contact_force_extrema(forces):
    forces = np.asarray(forces)
    return {
        "normal_min": float(np.min(forces[..., 2])),
        "normal_max": float(np.max(forces[..., 2])),
        "tangent_peak": float(np.max(np.linalg.norm(forces[..., :2], axis=-1))),
    }


def formulation_agreement(plant, trace, reference):
    """Compare full lifted states on matching clocks, including passive joints."""
    if reference is None:
        return {"pose": 0.0, "velocity": 0.0}
    if trace.time.shape != reference.time.shape or not np.allclose(
        trace.time,
        reference.time,
        atol=1e-12,
        rtol=0,
    ):
        raise ValueError("Formulation agreement requires matching sample times")

    def states(source):
        q = source.channels["q"].values
        v = source.channels["v"].values
        if source.channels["q"].frame == "reduced":
            for qi, vi in zip(q, v, strict=True):
                lift = plant.coordinates.evaluate(qi, vi)
                yield lift.q, lift.T @ vi
        else:
            yield from zip(q, v, strict=True)

    error = [
        [np.linalg.norm(plant.duk.model.difference(p, q)), np.linalg.norm(u - v)]
        for (p, u), (q, v) in zip(states(reference), states(trace), strict=True)
    ]
    pose, velocity = np.max(error, axis=0)
    return {"pose": float(pose), "velocity": float(velocity)}
