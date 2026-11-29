"""Weighted and lexicographic acceleration least squares with hard constraints."""

from dataclasses import dataclass
from time import perf_counter

import numpy as np
from scipy import sparse

from .constraints import Rows


@dataclass(frozen=True, slots=True)
class SolveReport:
    status: str
    solver_statuses: tuple[str, ...]
    seconds: float
    residuals: dict[str, float]
    level_residuals: tuple[float, ...]
    priority_violation: float

    @property
    def success(self):
        return self.status == "solved"


@dataclass(frozen=True, slots=True)
class Solution:
    x: np.ndarray | None
    report: SolveReport


class QPSolver:
    """One OSQP solve per level; lock each optimized task output at later levels.

    The locks are componentwise. A zero lock tolerance uses equalities.
    Warm starts reuse the preceding level or the last accepted control tick.
    """

    def __init__(self, *, tolerance=1e-6, lock_tolerance=0.0, max_iterations=10000):
        if (
            not np.isfinite([tolerance, lock_tolerance]).all()
            or tolerance <= 0
            or lock_tolerance < 0
            or type(max_iterations) is not int
            or max_iterations <= 0
        ):
            raise ValueError("Invalid solver tolerance or iteration limit")
        self.tolerance = tolerance
        self.lock_tolerance = lock_tolerance
        self.max_iterations = max_iterations
        self._previous = None

    def solve(self, size, rows, levels):
        start = perf_counter()
        try:
            import osqp
        except ImportError:
            return Solution(
                None,
                SolveReport(
                    "solver_unavailable",
                    ("Install the duk-core research extra",),
                    perf_counter() - start,
                    {},
                    (),
                    0.0,
                ),
            )
        hard = list(rows)
        objectives = []
        for level in levels:
            blocks, targets, scales = [], [], []
            for task in level:
                J = np.atleast_2d(task.jacobian)
                fixed = np.pad(J, ((0, 0), (0, size - J.shape[1])))
                target = np.asarray(task.desired) - task.bias
                if task.hard:
                    hard.append(Rows.equality(fixed, target, "hard_task"))
                else:
                    scale = np.sqrt(task.weight)
                    blocks.append(fixed * scale)
                    targets.append(target * scale)
                    scales.extend([scale] * len(target))
            if blocks:
                objectives.append(
                    (
                        np.concatenate(blocks),
                        np.concatenate(targets),
                        np.asarray(scales),
                    )
                )
        if not objectives:
            objectives = [(np.zeros((0, size)), np.zeros(0), np.ones(0))]

        statuses, locks, attained = [], [], []
        x = None
        residuals, priority = {}, 0.0
        status = "solved"
        guess = self._previous
        if guess is not None and guess.shape != (size,):
            guess = None
        for index, (J, target, scales) in enumerate(objectives):
            constraints = hard + locks
            A = (
                np.concatenate([rows.matrix for rows in constraints])
                if constraints
                else np.empty((0, size))
            )
            low = (
                np.concatenate([rows.lower for rows in constraints])
                if constraints
                else np.empty(0)
            )
            high = (
                np.concatenate([rows.upper for rows in constraints])
                if constraints
                else np.empty(0)
            )
            if (
                np.any(low > high)
                or np.any(np.isposinf(low))
                or np.any(np.isneginf(high))
            ):
                status = "infeasible_bounds"
                break
            hessian, linear = J.T @ J, -J.T @ target
            objective_scale = max(1.0, np.max(np.abs(hessian)), np.max(np.abs(linear)))
            solver = osqp.OSQP()
            try:
                solver.setup(
                    P=sparse.csc_matrix(np.triu(hessian / objective_scale)),
                    q=linear / objective_scale,
                    A=sparse.csc_matrix(A),
                    l=low,
                    u=high,
                    verbose=False,
                    eps_abs=self.tolerance / 10,
                    eps_rel=0.0,
                    max_iter=self.max_iterations,
                    polish=True,
                )
                if guess is not None:
                    solver.warm_start(x=guess)
                result = solver.solve()
            except (ValueError, RuntimeError) as exc:
                statuses.append(str(exc))
                status = "solver_error"
                break
            statuses.append(result.info.status)
            if result.info.status_val not in (1, 2):
                status = (
                    "infeasible"
                    if result.info.status_val in (-3, 3, -4, 4)
                    else "solver_error"
                )
                break
            x = result.x
            if x is None or not np.isfinite(x).all():
                status = "nonfinite_solution"
                break
            for category in {row.category for row in hard}:
                residuals[category] = max(
                    row.violation(x) for row in hard if row.category == category
                )
            priority = max((lock.violation(x) for lock in locks), default=0.0)
            if max(priority, *residuals.values(), 0.0) > self.tolerance:
                status = "residual_failure"
                break
            guess = x
            achieved = J @ x
            attained.append(float(np.linalg.norm(achieved - target)))
            if index + 1 < len(objectives):
                # Normalize away the cost scale so the lock tolerance uses task units.
                keep = np.any(J != 0, axis=1)
                normalized = J[keep] / scales[keep, None]
                output = normalized @ x
                locks.append(
                    Rows(
                        normalized,
                        output - self.lock_tolerance,
                        output + self.lock_tolerance,
                        "priority",
                    )
                )
        priority = (
            max(
                (
                    float(
                        np.max(
                            np.abs(lock.matrix @ x - (lock.lower + lock.upper) / 2),
                            initial=0,
                        )
                    )
                    for lock in locks
                ),
                default=0.0,
            )
            if status == "solved"
            else priority
        )
        if status == "solved":
            self._previous = x.copy()
        return Solution(
            x if status == "solved" else None,
            SolveReport(
                status,
                tuple(statuses),
                perf_counter() - start,
                residuals,
                tuple(attained),
                priority,
            ),
        )
