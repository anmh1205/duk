from importlib.util import find_spec

import numpy as np
import pytest
from conftest import _REPO
from numpy.testing import assert_allclose

from duk_core.control.wbc.constraints import Limits, Rows
from duk_core.control.wbc.controller import Supervisor, WholeBodyController
from duk_core.control.wbc.qp import QPSolver
from duk_core.control.wbc.tasks import Task, TaskContext, TaskTerms
from duk_core.experiments.runner import run_experiment
from duk_core.experiments.schema import load_spec
from duk_core.metrics.registry import benchmark_registry
from duk_core.robot.coordinates import ReducedState
from duk_core.simulation.loop import Observation

# A skip mark, not module-level importorskip: ROS launch_testing imports every
# test module during collection and would abort the whole session.
pytestmark = pytest.mark.skipif(find_spec("osqp") is None, reason="requires osqp")

_RECOVERY = _REPO / "research/benchmarks/balancing/lean_recovery_lqr_vs_wbc.json"


def _settings():
    spec = load_spec(_RECOVERY)
    return spec.data["variants"][0]["overrides"]["controller"]["settings"]


def test_static_qp_reproduces_inverse_stance_and_respects_friction(
    rolling_plant, stance
):
    limits = Limits(**_settings()["limits"])
    controller = WholeBodyController(
        rolling_plant,
        limits=limits,
        solver=QPSolver(),
        levels=[[Task("regularization", 0, hard=True)]],
    )
    state = ReducedState(stance.q, stance.v, (True, True))
    tau = controller.step(0, Observation(0, state=state))
    report = controller.last_report
    assert report.qp.success
    assert_allclose(tau, stance.tau, atol=1e-7)
    assert max(report.qp.residuals.values()) < 1e-7
    assert set(report.qp.residuals) >= {"contact", "dynamics", "bounds", "friction"}

    # Demand a rolling maneuver far beyond available friction. The soft task
    # must miss its target, while the hard dynamic and cone rows still hold.
    tuning = _settings()["levels"][1]
    controller.levels = (
        (
            Task("forward_velocity", 4, kd=tuning[3]["kd"]),
            Task(**tuning[-1]),
        ),
    )
    controller.step(0, Observation(0, state=state))
    report = controller.last_report
    assert report.qp.success
    assert report.qp.level_residuals[0] > 0
    forces = report.contact_forces
    assert np.all(forces[:, 2] >= limits.minimum_normal - 1e-6)
    assert np.all(
        np.linalg.norm(forces[:, :2], axis=1) <= limits.friction * forces[:, 2] + 1e-6
    )
    assert report.qp.residuals["friction"] < 1e-6
    assert_allclose(
        np.linalg.norm(forces[:, :2], axis=1), limits.friction * forces[:, 2], atol=1e-6
    )


def test_weighted_compromise_and_hqp_lock_under_a_constructed_conflict():
    J = np.array([[2.0]])
    high = TaskTerms(J, np.zeros(1), np.array([2.0]), weight=3)
    low = TaskTerms(J, np.zeros(1), np.array([-2.0]), weight=3)
    bounds = [Rows(np.eye(1), np.array([-0.4]), np.array([0.4]), "bounds")]
    solver = QPSolver(tolerance=1e-7)
    weighted = solver.solve(1, bounds, [[high, low]])
    hierarchical = solver.solve(1, bounds, [[high], [low]])
    assert weighted.report.success and hierarchical.report.success
    assert_allclose(weighted.x, [0], atol=1e-7)
    assert_allclose(hierarchical.x, [0.4], atol=1e-7)
    assert hierarchical.report.priority_violation < 1e-7


def test_infeasible_hard_tasks_produce_a_failure_report_and_no_candidate():
    tasks = [
        TaskTerms(np.eye(1), np.zeros(1), np.array([value]), hard=True)
        for value in (0.0, 1.0)
    ]
    result = QPSolver().solve(1, [], [tasks])
    assert not result.report.success
    assert result.report.status == "infeasible"
    assert result.report.solver_statuses and result.x is None


def test_task_bias_matches_frame_rate_difference(rolling_plant, stance):
    q = rolling_plant.integrate(
        stance.q, [0.1, 0.2, 0, 0.13, -0.09, 0.23, 0.1, -0.05, 0, 0]
    )
    v = np.array([0.1, -0.1, 0.1, 0.1, 0.3, -0.2, 0.5, -0.4, 1.0, -1])
    m = TaskContext(rolling_plant, q, v)
    epsilon = 1e-5
    before, after = [
        TaskContext(rolling_plant, rolling_plant.integrate(q, v, dt), v)
        for dt in (-epsilon, epsilon)
    ]
    for name in (
        "pitch",
        "roll",
        "height",
        "yaw_rate",
        "forward_velocity",
        "hip_posture",
        "hip_symmetry",
    ):
        expected = ((after.feature(name)[1] - before.feature(name)[1]) @ v) / (
            2 * epsilon
        )
        assert_allclose(m.feature(name)[2], expected, atol=1e-8)


def test_supervisor_holds_switches_and_recovers_on_consecutive_results(
    rolling_plant, stance
):
    registry = benchmark_registry()
    baseline = load_spec(_RECOVERY).baseline.data
    fallback = registry.controllers["balance_lqr"](
        rolling_plant, baseline["control_period"], **baseline["controller"]["settings"]
    )
    primary = registry.controllers["whole_body"](
        rolling_plant, baseline["control_period"], **_settings()
    )
    supervisor = Supervisor(primary, fallback, fallback_after=2, recover_after=3)
    modes = []
    command = None
    for tick, bad in enumerate([False, True, True, False, True, False, False, False]):
        supervisor.fail_requested = bad
        tau = supervisor.step(
            tick,
            Observation(tick, state=ReducedState(stance.q, stance.v, (True, True))),
        )
        modes.append(supervisor.last_report.mode)
        if tick == 1:
            assert_allclose(tau, command)
        command = tau
    assert modes == [
        "whole_body",
        "hold",
        "fallback",
        "fallback",
        "fallback",
        "fallback",
        "fallback",
        "whole_body",
    ]


def test_both_controllers_recover_from_lean_on_the_compliant_plant():
    spec = load_spec(_RECOVERY)
    runs = list(run_experiment(spec, registry=benchmark_registry()))
    assert len(runs) == 2
    for run in runs:
        bundle = run.bundle
        assert bundle.terminal_reason == "t_final"
        assert bundle.trace.time[-1] <= 1.5
        assert bundle.trace.metadata["observation_source"] == "truth"
        assert (
            bundle.metrics["peak_lean"] > spec.data["metric_settings"]["lean_threshold"]
        )
        assert all(run.acceptance.values()), dict(bundle.metrics)
