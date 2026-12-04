"""Regressions for the floating-base core audit."""

import json
import shutil
from types import SimpleNamespace

import numpy as np
import pytest
from conftest import _REPO, _SYNTHETIC
from numpy.testing import assert_allclose
from scipy.stats import chi2

from duk_core.contact.rigid import RigidContact
from duk_core.control.wbc.constraints import Rows
from duk_core.control.wbc.controller import Supervisor
from duk_core.control.wbc.qp import QPSolver
from duk_core.control.wbc.tasks import TaskTerms
from duk_core.dynamics.inverse import static_equilibrium
from duk_core.dynamics.plant import WorldWrench
from duk_core.experiments.bundle import RunBundle
from duk_core.experiments.cli import main
from duk_core.experiments.runner import build_plant, run_experiment, run_scenario
from duk_core.experiments.schema import ExperimentSpec, ScenarioSpec, load_spec
from duk_core.integrators.schemes import DormandPrince45, ExplicitRK4, SemiImplicitEuler
from duk_core.metrics.convergence import observed_order_from_errors
from duk_core.metrics.estimation import nees
from duk_core.metrics.registry import benchmark_registry
from duk_core.robot.coordinates import ReducedState
from duk_core.robot.parameters import load_synthetic
from duk_core.simulation.loop import Observation, run_sampled
from duk_core.spatial import so3

_BENCHMARKS = _REPO / "research/benchmarks"
_FREE = _BENCHMARKS / "dynamics/free_flight_conservation.json"
_LEAN = _BENCHMARKS / "balancing/lean_recovery_lqr_vs_wbc.json"
_ROLLING = _BENCHMARKS / "contact/rolling_refinement.json"
_SLIP = _BENCHMARKS / "estimation/slip_and_dropout.json"
_HIP = 1.6580627893946132


def test_lift_off_terminates_and_fails_benchmark():
    data = load_spec(_FREE).baseline.to_dict()
    data["contact"]["active_set"] = ["rolling", "rolling"]
    data["initial_state"].pop("height_offset", None)
    data["initial_state"].pop("velocity", None)
    plant = build_plant(ScenarioSpec.from_dict(data))
    stance = static_equilibrium(plant, _HIP)
    data["controller"]["settings"]["torque"] = stance.tau.tolist()
    data["initial_command"] = stance.tau.tolist()
    data["schedule"] = [
        {
            "time": 0.005,
            "field": "plant.disturbance",
            "value": {"frame": "wheel_L", "wrench": [0, 0, 100, 0, 0, 0]},
        }
    ]
    spec = ExperimentSpec.from_dict(
        {
            "schema_version": 1,
            "research_question": "Lift-off reproduction",
            "baseline": data,
            "metrics": ["energy_drift"],
            "acceptance": {"energy_drift": {"max": 1e-6}},
            "seeds": [0],
        }
    )
    (result,) = run_experiment(spec, registry=benchmark_registry())
    assert result.bundle.terminal_reason == "contact_infeasible"
    assert result.bundle.trace.time[-1] == 0.005
    (event,) = [
        event
        for event in result.bundle.events
        if event.get("name") == "contact_infeasible"
    ]
    assert event["feasibility"]["normal_margin"][0] == pytest.approx(-79.8895)
    assert result.bundle.metrics["energy_drift"] is None
    assert result.acceptance == {"energy_drift": False}


@pytest.mark.parametrize(
    "integrator", [SemiImplicitEuler(), ExplicitRK4(), DormandPrince45()]
)
def test_integrators_reject_a_rigid_step_before_using_its_acceleration(
    integrator, rolling_plant
):
    stance = static_equilibrium(rolling_plant, _HIP)
    rolling_plant.disturbance = WorldWrench("wheel_L", np.array([0, 0, 100, 0, 0, 0]))
    with pytest.raises(RuntimeError, match="Infeasible rigid contact") as failure:
        integrator.step(
            rolling_plant, 0, stance.q, stance.v, lambda *_: stance.tau, 0.005
        )
    assert failure.value.feasibility.normal_margin[0] < -79


def test_world_translated_yaw_preserves_balance_position_hold(rolling_plant, stance):
    registry = benchmark_registry()
    spec = load_spec(_LEAN).baseline.data
    settings = dict(spec["controller"]["settings"]) | {"hold_position": True}
    commands = []
    for offset in (np.zeros(3), np.array([0, 2, 0])):
        ctl = registry.controllers["balance_lqr"](
            rolling_plant, spec["control_period"], **settings
        )
        q = stance.q.copy()
        q[:3] += offset
        ctl.step(0, Observation(0, state=ReducedState(q, stance.v, (True, True))))
        # Yaw about the torso origin in world axes.
        rotation = rolling_plant.duk.model.bodies[0].joint.transform(q[:7]).R
        turned = q.copy()
        turned[3:7] = rolling_plant.integrate(
            q, np.r_[np.zeros(3), rotation.T @ [0, 0, 0.4], np.zeros(4)]
        )[3:7]
        commands.append(
            ctl.step(
                0.01,
                Observation(0.01, state=ReducedState(turned, stance.v, (True, True))),
            )
        )
    assert_allclose(commands[0], commands[1], atol=1e-12)


def test_inactive_vertical_axles_allow_free_flight(rolling_plant, stance):
    rolling_plant.contact = RigidContact(("inactive", "inactive"))
    q = stance.q.copy()
    # Replace orientation so both axles are exactly vertical.
    q[3:7] = [2**-0.5, 0, 0, 2**-0.5]
    output = rolling_plant.acceleration(0, q, stance.v, np.zeros(4))
    assert np.isfinite(output.a).all()
    assert_allclose(output.contact_forces, 0)
    controller = benchmark_registry().controllers["constant"](
        rolling_plant, 0.005, torque=(0, 0, 0, 0)
    )
    trace = run_sampled(
        rolling_plant,
        ExplicitRK4(),
        controller,
        initial_state=(q, stance.v),
        t_final=0.005,
        control_period=0.005,
    )
    assert trace.terminal_reason == "t_final"
    assert not trace.channels["contact_geometry_valid"].values[0].any()


def test_rigid_solver_redistributes_redundant_reactions(
    rolling_plant, synthetic_contact
):
    stance = static_equilibrium(rolling_plant, _HIP)
    applied = WorldWrench("torso", np.array([0, 30, 0, 0, 0, 0]))
    reference = rolling_plant.acceleration(0, stance.q, stance.v, stance.tau, applied)
    assert reference.feasibility.feasible
    rolling_plant.friction = (
        synthetic_contact[0]["low_friction"],
        rolling_plant.friction[1],
    )
    output = rolling_plant.acceleration(0, stance.q, stance.v, stance.tau, applied)
    assert output.feasibility.feasible
    assert (
        np.min(output.feasibility.friction_margin) >= -rolling_plant.contact.tolerance
    )
    assert_allclose(output.feasibility.dynamics_residual, 0, atol=1e-9)
    assert_allclose(output.a, reference.a, atol=1e-12)


def test_convergence_requires_two_consistent_positive_orders():
    assert observed_order_from_errors([(8, 1), (4, 0.001), (2, 0)]) is None
    assert (
        observed_order_from_errors([(16, 1), (8, 0.001), (4, 0.00025), (2, 0)]) is None
    )
    assert observed_order_from_errors([(16, 1), (8, 0.25), (4, 0.0625), (2, 0)]) == 2


def test_hqp_is_invariant_to_scaling_a_priority_level():
    pytest.importorskip("osqp")
    a, b = [
        TaskTerms(np.eye(1), np.zeros(1), np.array([goal]), weight=weight)
        for goal, weight in ((0.25, 1e-12), (-0.25, 1))
    ]
    bounds = Rows(np.eye(1), np.array([-1.0]), np.array([1.0]), "bounds")
    solution = QPSolver().solve(1, [bounds], [[a], [b]])
    assert solution.report.success
    assert_allclose(solution.x, [0.25], atol=1e-7)


def test_hqp_rejects_a_primal_feasible_nonstationary_candidate(monkeypatch):
    osqp = pytest.importorskip("osqp")

    class Solver:
        def setup(self, **options):
            pass

        def solve(self):
            return SimpleNamespace(
                x=np.zeros(1),
                y=np.empty(0),
                info=SimpleNamespace(status="solved", status_val=1),
            )

    monkeypatch.setattr(osqp, "OSQP", Solver)
    task = TaskTerms(np.eye(1), np.zeros(1), np.ones(1))
    solution = QPSolver().solve(1, [], [[task]])
    assert solution.report.status == "optimality_failure"
    assert solution.x is None


def test_osqp_construction_failure_reaches_supervisor(
    monkeypatch, rolling_plant, stance
):
    osqp = pytest.importorskip("osqp")
    spec = load_spec(_LEAN)
    registry = benchmark_registry()
    period = spec.baseline.data["control_period"]
    fallback = registry.controllers["balance_lqr"](
        rolling_plant, period, **spec.baseline.data["controller"]["settings"]
    )
    primary = registry.controllers["whole_body"](
        rolling_plant,
        period,
        **spec.data["variants"][0]["overrides"]["controller"]["settings"],
    )
    supervisor = Supervisor(primary, fallback, fallback_after=1, recover_after=1)

    def failed_constructor():
        raise RuntimeError("constructor failure")

    monkeypatch.setattr(osqp, "OSQP", failed_constructor)
    state = ReducedState(stance.q, stance.v, (True, True))
    assert np.isfinite(supervisor.step(0, Observation(0, state=state))).all()
    assert supervisor.last_report.mode == "fallback"
    assert supervisor.last_report.primary.qp.status == "solver_error"


def test_bundle_reopens_resolved_metric_settings_and_acceptance(tmp_path, capsys):
    original = load_spec(_FREE)
    data = {
        "schema_version": 1,
        "research_question": "Tracking target provenance",
        "baseline": original.baseline.to_dict(),
        "metrics": ["tracking_rms"],
        "acceptance": {"tracking_rms": {"max": 0.3}},
        "metric_settings": {"tracking_target": 0.2},
        "seeds": [0],
    }
    # Fixture declares the parameter status. This experiment omits its optional label.
    (result,) = run_experiment(
        ExperimentSpec.from_dict(data), registry=benchmark_registry()
    )
    result.bundle.save(tmp_path)
    loaded = RunBundle.load(tmp_path)
    assert loaded.provenance["parameter_status"] == "synthetic_research_only"
    assert loaded.metric_settings == {"tracking_target": 0.2}
    assert loaded.acceptance_bounds == data["acceptance"]
    assert loaded.acceptance == result.acceptance == {"tracking_rms": True}
    assert main(benchmark_registry(), ["report", str(tmp_path)]) == 0
    assert "pass" in capsys.readouterr().out


def test_moved_bundle_rebuilds_and_verifies_embedded_inputs(tmp_path):
    data = load_spec(_FREE).baseline.to_dict()
    original = tmp_path / "original"
    original.mkdir()
    for name in ("geometry_path", "parameter_path"):
        data[name] = str(shutil.copyfile(data[name], original / f"{name}.json"))
    bundle = run_scenario(ScenarioSpec.from_dict(data))
    saved = tmp_path / "saved"
    bundle.save(saved)
    moved = saved.rename(tmp_path / "moved")
    shutil.rmtree(original)
    loaded = RunBundle.load(moved)
    plant = loaded.rebuild_plant()
    assert plant.duk.parameters.status == "synthetic_research_only"
    q = loaded.trace.channels["q"].values[-1]
    v = loaded.trace.channels["v"].values[-1]
    assert np.isfinite(plant.gaps(q)).all()
    assert plant.energy(q, v) == pytest.approx(
        loaded.trace.channels["energy"].values[-1]
    )
    path = loaded.resolved_input_paths["geometry_path"]
    path.write_bytes(path.read_bytes() + b" ")
    with pytest.raises(ValueError, match="geometry_sha256"):
        loaded.rebuild_plant()


def test_spec_schedule_rejects_a_first_eligible_tick_at_run_end():
    data = load_spec(_FREE).baseline.to_dict()
    data.update(duration=0.03, control_period=0.005)
    data["schedule"] = [
        {"time": 0.02875, "field": "controller.torque", "value": [0, 0, 0, 0]}
    ]
    with pytest.raises(
        ValueError, match=r"scenario.schedule\[0\].time: no eligible control tick"
    ):
        ScenarioSpec.from_dict(data)
    data["schedule"][0]["time"] = 0.025
    ScenarioSpec.from_dict(data)


def test_nees_is_undefined_for_singular_prior():
    assert np.isnan(nees(np.zeros(12), np.zeros((12, 12))))
    assert_allclose(nees(np.ones(12), np.eye(12)), 12)
    scenario = load_spec(_SLIP).baseline.to_dict()
    scenario["estimator"]["settings"]["initial_std"] = [0] * 12
    scenario.pop("schedule")
    scenario["duration"] = 0.02
    bundle = run_scenario(
        ScenarioSpec.from_dict(scenario),
        registry=benchmark_registry(),
        metrics=("mean_nees",),
    )
    assert bundle.metrics["mean_nees"] is None


def test_fixture_friction_is_optional_and_scenario_owned(tmp_path):
    data = json.loads(_SYNTHETIC.read_text())
    for side in ("L", "R"):
        data["planar"].pop(f"mu_{side}")
    path = tmp_path / "fixture.json"
    path.write_text(json.dumps(data))
    parameters = load_synthetic(path)
    spec = load_spec(_SLIP).baseline.to_dict()
    spec["parameter_path"] = str(path)
    plant = build_plant(ScenarioSpec.from_dict(spec))
    assert parameters.status == plant.duk.parameters.status
    assert_allclose(plant.friction, spec["friction"])


def test_drive_slip_consistency_and_rejection_timing(slip_benchmark):
    spec, runs = slip_benchmark
    assert len(runs) == 9
    for run in runs:
        assert all(run.acceptance.values()), dict(run.bundle.metrics)
        if not run.name.startswith("physical_slip"):
            continue
        metrics = run.bundle.metrics
        assert (
            metrics["drive_onset_rejection_delay"]
            <= spec.baseline.data["control_period"]
        )
        assert metrics["drive_slip_updates"] == 0
        trace = run.bundle.trace
        at_onset = np.flatnonzero(trace.time == 0.04)[0]
        after_dropout = np.flatnonzero(trace.time == 0.15)[0]
        channels = trace.channels
        reports = channels["estimate"].values
        assert reports[after_dropout]["slip"] == [True, True]
        base = run.bundle.rebuild_plant().duk.model.bodies[0].joint
        orientation = base.transform(channels["q"].values[at_onset, :7]).R
        velocity = orientation @ channels["v"].values[at_onset, :3]
        assert abs(velocity[2] - reports[at_onset]["velocity_world"][2]) < 0.003


def test_drive_slip_ensemble_nees_is_two_sided(slip_benchmark):
    spec, runs = slip_benchmark
    values = []
    drive_runs = [run for run in runs if run.name.startswith("physical_slip--")]
    checkpoint = 0.15
    for run in drive_runs:
        bundle = run.bundle
        trace = bundle.trace
        i = np.flatnonzero(trace.time == checkpoint)[0]
        estimate = trace.channels["estimate"].values[i]
        q = trace.channels["q"].values[i]
        v = trace.channels["v"].values[i]
        R = bundle.rebuild_plant().duk.model.bodies[0].joint.transform(q[:7]).R
        imu = bundle.spec.data["sensors"]["settings"]["imu"]
        error = np.r_[
            so3.log(np.asarray(estimate["orientation"]).T @ R),
            R @ v[:3] - estimate["velocity_world"],
            np.asarray(imu["gyro_bias"]) - estimate["gyro_bias"],
            np.asarray(imu["acceleration_bias"]) - estimate["acceleration_bias"],
        ]
        values.append(nees(error, estimate["covariance"]))
    assert len(values) == len(spec.data["seeds"]) == 3
    lo, hi = chi2.ppf([0.025, 0.975], 12 * len(values)) / len(values)
    average = np.mean(values)
    assert lo <= average <= hi, values
    for run, value in zip(drive_runs, values, strict=True):
        bundle = run.bundle
        assert bundle.metrics["nees_at_time"] == pytest.approx(value)
        assert bundle.metrics["ensemble_nees"] == pytest.approx(average)
        assert bundle.metric_settings["nees_sample_time"] == checkpoint
        assert bundle.metric_settings["ensemble_seeds"] == spec.data["seeds"]
        assert dict(bundle.acceptance_bounds["ensemble_nees"]) == pytest.approx(
            {"min": lo, "max": hi}
        )
        assert run.acceptance["ensemble_nees"]


@pytest.mark.parametrize(
    "filename, count",
    [
        ("drop_touchdown", 1),
        pytest.param("rolling_refinement", 3, marks=pytest.mark.slow),
    ],
)
def test_checked_in_contact_benchmarks_meet_every_bound(filename, count):
    path = _BENCHMARKS / "contact" / f"{filename}.json"
    spec = load_spec(path)
    results = list(run_experiment(spec, registry=benchmark_registry()))
    assert len(results) == count
    for result in results:
        assert result.acceptance
        assert all(result.acceptance.values()), dict(result.bundle.metrics)
        # Confirm the saved verdict covers the exact case's bounds.
        assert result.bundle.acceptance_bounds
    if path == _ROLLING:
        for result in results:
            metrics = result.bundle.metrics
            assert metrics["max_damped_mode_gain"] <= 1
            assert len(metrics["velocity_errors"]) >= 4


def test_rolling_local_stability_catches_the_audited_coarse_step():
    experiment = load_spec(_ROLLING)
    data = experiment.baseline.to_dict()
    data["duration"] = data["control_period"] = 0.0005
    data["contact"]["slip_scale"] = 0.01
    spec = ScenarioSpec.from_dict(data)
    run = run_scenario(
        spec,
        registry=benchmark_registry(),
        metrics=("max_damped_mode_gain",),
        steps=(0.0005, 0.00025, 0.000125),
    )
    assert run.metrics["max_damped_mode_gain"] == pytest.approx(16.9, rel=0.01)
