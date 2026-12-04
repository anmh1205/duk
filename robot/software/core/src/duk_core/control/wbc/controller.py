"""Sampled torque control and explicit failure-mode selection."""

from dataclasses import dataclass

import numpy as np

from .qp import SolveReport
from .tasks import TaskContext


@dataclass(frozen=True, slots=True)
class WholeBodyReport:
    mode: str
    status: str
    saturated: bool
    qp: SolveReport | None
    contact_forces: np.ndarray | None = None
    detail: str | None = None


class WholeBodyController:
    """Use observed reduced states. A reported failure applies zero torque."""

    def __init__(self, plant, *, limits, levels, solver, hierarchical=False):
        if plant.formulation != "reduced":
            raise ValueError("Whole-body control requires the reduced formulation")
        self.plant, self.limits, self.solver = plant, limits, solver
        self.levels = tuple(tuple(level) for level in levels)
        self.hierarchical = hierarchical
        self.fail_requested = False
        self.last_report: WholeBodyReport | None = None

    def step(self, t, observation):
        state = observation.state
        if state is None or self.fail_requested:
            status = "missing_state" if state is None else "injected_failure"
            self.last_report = WholeBodyReport("whole_body", status, False, None)
            return np.zeros(4)
        try:
            terms = self.plant.terms(state.q, state.v)
            context = TaskContext(self.plant, state.q, state.v)
            levels = [
                [task.evaluate(context) for task in level] for level in self.levels
            ]
        except ValueError as exc:
            self.last_report = WholeBodyReport(
                "whole_body", "invalid_state", False, None, detail=str(exc)
            )
            return np.zeros(4)
        if not self.hierarchical:
            levels = [[task for level in levels for task in level]]
        result = self.solver.solve(20, self.limits.rows(terms, state), levels)
        tau = np.zeros(4) if result.x is None else result.x[10:14]
        saturated = result.report.success and bool(
            np.any(
                np.abs(tau) >= np.asarray(self.limits.torque) - self.solver.tolerance
            )
        )
        self.last_report = WholeBodyReport(
            "whole_body",
            result.report.status,
            saturated,
            result.report,
            None if result.x is None else result.x[14:].reshape(2, 3),
        )
        return tau


@dataclass(frozen=True, slots=True)
class SupervisorReport:
    mode: str
    status: str
    saturated: bool
    primary: WholeBodyReport


class Supervisor:
    """Hold the last successful torque through brief failures, then use LQR.

    Evaluate the primary controller at every tick, including during fallback,
    so recovery requires consecutive valid QP results.
    """

    def __init__(self, primary, fallback, *, fallback_after, recover_after):
        if any(type(n) is not int or n < 1 for n in (fallback_after, recover_after)):
            raise ValueError("Supervisor counts must be positive integers")
        self.primary, self.fallback = primary, fallback
        self.fallback_after, self.recover_after = fallback_after, recover_after
        self._bad, self._good = 0, 0
        self._in_fallback = False
        self._last_good = np.zeros(4)
        self._last_saturated = False
        self.fail_requested = False
        self.last_report: SupervisorReport | None = None

    def step(self, t, observation):
        self.primary.fail_requested = self.fail_requested
        tau = self.primary.step(t, observation)
        report = self.primary.last_report
        success = report.status == "solved"
        self._good = self._good + 1 if success else 0
        self._bad = 0 if success else self._bad + 1
        if success:
            self._last_good = tau.copy()
            self._last_saturated = report.saturated
        if self._bad >= self.fallback_after:
            self._in_fallback = True
        elif self._good >= self.recover_after:
            self._in_fallback = False
        if self._in_fallback:
            tau = self.fallback.step(t, observation)
            applied = self.fallback.last_report
            mode, status, saturated = "fallback", applied.status, applied.saturated
        elif success:
            mode, status, saturated = "whole_body", report.status, report.saturated
        else:
            tau = self._last_good.copy()
            mode, status, saturated = "hold", report.status, self._last_saturated
        self.last_report = SupervisorReport(mode, status, saturated, report)
        return tau
