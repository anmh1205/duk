import numpy as np
import pytest
from numpy.testing import assert_allclose

from duk_core.contact.rigid import RigidContact
from duk_core.contact.terrain import FlatTerrain
from duk_core.dynamics.plant import DukPlant
from duk_core.integrators.convergence import RefinementSample, refinement_study
from duk_core.integrators.events import gap_event, locate_events
from duk_core.integrators.schemes import DormandPrince45, ExplicitRK4, SemiImplicitEuler


@pytest.fixture
def free_plant(duk):
    return DukPlant(
        duk,
        contact=RigidContact(("inactive", "inactive")),
        terrain=FlatTerrain(),
        friction=(0, 0),
    )


def test_free_flight_refinement_orders_and_adaptive_error(free_plant, stance):
    plant = free_plant
    q0 = stance.q.copy()
    q0[2] += 1
    # Test rates excite coupled joint and SE(3) motion.
    v0 = np.array([0.4, -0.3, 0.2, 0.9, -0.7, 0.5, 0.5, -0.3, 0.4, -0.8])
    duration = 0.16
    tau = np.zeros(4)

    def command(t, q, v):
        return tau

    def run(integrator, h):
        t, q, v = 0.0, q0, v0
        rejected, accepted = 0, 0
        while duration - t > 1e-14:
            result = integrator.step(plant, t, q, v, command, min(h, duration - t))
            t, q, v, h = t + result.h, result.q, result.v, result.next_h
            if integrator.adaptive:
                assert result.error_norm <= 1
                assert result.h <= integrator.max_step
                rejected += result.rejections
            accepted += 1
        return RefinementSample(q, v, plant.energy(q, v)), accepted, rejected

    steps = [0.02 / 2**i for i in range(6)]
    for scheme, expected in ((SemiImplicitEuler(), 1), (ExplicitRK4(), 4)):
        study = refinement_study(
            lambda h: run(scheme, h)[0], steps, difference=plant.difference
        )
        for name in ("pose", "velocity"):
            metric = study.metrics[name]
            print(
                f"Free flight {type(scheme).__name__} {name}: first errors {metric.errors[:2]}, first order {metric.orders[0]:.6g}"
            )
            assert abs(metric.orders[0] - expected) < 0.22
        for name in ("peak_slip", "event_time"):
            assert all(value is None for value in study.metrics[name].errors)

    adaptive, accepted, rejected = run(
        DormandPrince45(rtol=1e-7, atol=1e-9, max_step=0.04), duration
    )
    reference, _, _ = run(ExplicitRK4(), steps[-1])
    pose_error = np.max(np.abs(plant.difference(reference.q, adaptive.q)))
    velocity_error = np.max(np.abs(reference.v - adaptive.v))
    print(
        f"Free flight DP45: {accepted} accepted, {rejected} rejected; pose {pose_error:.6g}, velocity {velocity_error:.6g}"
    )
    assert rejected > 0
    assert pose_error < 1e-7
    assert velocity_error < 1e-7


@pytest.mark.parametrize("integrator", [ExplicitRK4(), DormandPrince45(rtol=1e-9)])
def test_ballistic_gap_event_localization(free_plant, stance, integrator):
    plant = free_plant
    q = stance.q.copy()
    q[2] += 0.025
    v = stance.v
    gravity = -plant.duk.model.gravity[2]
    analytic = np.sqrt(2 * plant.gaps(q)[0] / gravity)
    event = gap_event(plant, 0)
    tolerance = 2e-8
    calls = []

    def command(t, q, v):
        calls.append(t)
        return np.zeros(4)

    result = integrator.step(plant, 0, q, v, command, 0.12)
    assert calls == [0]
    hits = locate_events(
        (event,), plant, integrator, 0, q, v, result, tolerance=tolerance
    )
    assert calls == [0]
    assert len(hits) == 1
    error = abs(hits[0].time - analytic)
    print(f"{type(integrator).__name__} drop event error: {error:.6g} s")
    assert error < tolerance
    assert abs(plant.gaps(hits[0].q)[0]) < tolerance


def test_refinement_reports_scalar_metrics_and_undefined_reference_order():
    def run(h):
        return RefinementSample(np.array([h]), np.array([2 * h]), h, 2 * h, 3 * h)

    result = refinement_study(run, (0.2, 0.1, 0.05), difference=lambda a, b: b - a)
    for name, factor in (("energy", 1), ("peak_slip", 2), ("event_time", 3)):
        assert_allclose(result.metrics[name].errors, factor * np.array([0.15, 0.05, 0]))
        assert_allclose(result.metrics[name].orders[0], np.log2(3))
        assert result.metrics[name].orders[1] is None
