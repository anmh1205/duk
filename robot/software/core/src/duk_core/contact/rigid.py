"""Acceleration-level rigid contact with a caller-declared active set."""

from dataclasses import dataclass
from typing import Literal

import numpy as np

ContactMode = Literal["inactive", "rolling", "sliding"]


@dataclass(frozen=True, slots=True)
class ContactFeasibility:
    feasible: bool
    constraint_rank: int
    constraint_rows: int
    system_rank: int
    normal_margin: np.ndarray
    friction_margin: np.ndarray
    dynamics_residual: np.ndarray
    constraint_residual: np.ndarray


@dataclass(frozen=True, slots=True)
class RigidSolution:
    acceleration: np.ndarray
    contact_forces: np.ndarray
    loop_forces: np.ndarray
    feasibility: ContactFeasibility


@dataclass(frozen=True, slots=True)
class RigidContact:
    """Per-wheel modes in left/right order.

    Rolling constrains three acceleration rows. Sliding constrains only the
    normal row and requires a slip direction when friction is positive. Start
    in a kinematically consistent state for rolling or sustained normal contact.
    """

    active_set: tuple[ContactMode, ContactMode]
    tolerance: float = 1e-9

    def __post_init__(self):
        modes = tuple(self.active_set)
        if len(modes) != 2 or any(
            mode not in ("inactive", "rolling", "sliding") for mode in modes
        ):
            raise ValueError("Declare inactive, rolling or sliding for each wheel")
        if not np.isfinite(self.tolerance) or self.tolerance < 0:
            raise ValueError("Tolerance must be finite and nonnegative")
        object.__setattr__(self, "active_set", modes)

    def solve(
        self,
        mass: np.ndarray,
        rhs: np.ndarray,
        jacobians: np.ndarray,
        biases: np.ndarray,
        velocities: np.ndarray,
        friction: np.ndarray,
        loop_jacobian: np.ndarray,
        loop_target: np.ndarray,
    ) -> RigidSolution:
        """Solve dynamics and loop/contact accelerations in one KKT system."""
        rows, loads, targets = [loop_jacobian], [loop_jacobian.T], [loop_target]
        bases = []
        for mode, J, bias, velocity, mu in zip(
            self.active_set, jacobians, biases, velocities, friction
        ):
            if mode == "rolling":
                rows.append(J)
                targets.append(-bias)
                basis = np.eye(3)
            elif mode == "sliding":
                rows.append(J[2:])
                targets.append(-bias[2:])
                direction = np.zeros(2)
                if mu > 0:
                    speed = np.linalg.norm(velocity[:2])
                    if speed == 0:
                        raise ValueError(
                            "Sliding friction requires nonzero tangential speed"
                        )
                    direction = -mu * velocity[:2] / speed
                basis = np.r_[direction, 1.0][:, None]
            else:
                basis = np.empty((3, 0))
            bases.append(basis)
            loads.append(J.T @ basis)

        constraint = np.concatenate(rows)
        load = np.concatenate(loads, axis=1)
        target = np.concatenate(targets)
        count = len(target)
        system = np.block([[mass, -load], [constraint, np.zeros((count, count))]])
        solution, _, rank, _ = np.linalg.lstsq(system, np.r_[rhs, target], rcond=None)
        a, multipliers = np.split(solution, [len(mass)])
        loop, left, right = np.split(
            multipliers, [len(loop_target), len(loop_target) + bases[0].shape[1]]
        )
        forces = np.stack((bases[0] @ left, bases[1] @ right))
        normal = forces[:, 2]
        margin = friction * normal - np.linalg.norm(forces[:, :2], axis=1)
        dyn_residual = mass @ a - load @ multipliers - rhs
        constraint_residual = constraint @ a - target
        tol = self.tolerance
        report = ContactFeasibility(
            bool(
                np.all(normal >= -tol)
                and np.all(margin >= -tol)
                and np.all(np.abs(dyn_residual) <= tol)
                and np.all(np.abs(constraint_residual) <= tol)
            ),
            int(np.linalg.matrix_rank(constraint)) if count else 0,
            count,
            int(rank),
            normal,
            margin,
            dyn_residual,
            constraint_residual,
        )
        return RigidSolution(a, forces, loop, report)
