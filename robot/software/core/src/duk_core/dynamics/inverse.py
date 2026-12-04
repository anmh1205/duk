"""Friction-constrained inverse dynamics and flat-ground stance."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize

from ..contact.rigid import RigidContact
from ..contact.terrain import FlatTerrain
from ..multibody.algorithms import center_of_mass, forward_kinematics
from .plant import DukPlant, WorldWrench


@dataclass(frozen=True, slots=True)
class InverseSolution:
    tau: np.ndarray
    contact_forces: np.ndarray
    loop_forces: np.ndarray | None
    residual: np.ndarray
    success: bool


def inverse_dynamics(
    plant: DukPlant,
    q: np.ndarray,
    v: np.ndarray,
    a: np.ndarray,
    *,
    active: tuple[bool, bool] | None = None,
    actuated: tuple[int, ...] = (0, 1, 2, 3),
    f_ext: WorldWrench | None = None,
) -> InverseSolution:
    """Fit generalized effort subject to circular Coulomb cones.

    A declared active contact admits any force in its cone. For a compliant
    plant the default selects closed gaps, while a rigid plant uses its active
    set. The caller supplies an acceleration compatible with the desired task.
    """
    terms = plant.terms(q, v, f_ext)
    a = np.asarray(a, dtype=float)
    if a.shape != (plant.manifold.nv,) or not np.isfinite(a).all():
        raise ValueError("Provide a finite desired acceleration in plant coordinates")
    if len(set(actuated)) != len(actuated) or any(i not in range(4) for i in actuated):
        raise ValueError("Provide distinct actuator indices from 0 to 3")
    if active is None:
        active = (
            tuple(mode != "inactive" for mode in plant.contact.active_set)
            if isinstance(plant.contact, RigidContact)
            else tuple(terms.gaps <= 0)
        )
    if len(active) != len(plant.friction):
        raise ValueError("Provide an activity flag per wheel")
    loop_matrix = terms.loops.G.T if terms.loops is not None else np.empty((len(v), 0))
    columns = [terms.actuation[:, list(actuated)], loop_matrix]
    bounds = [(None, None)] * (len(actuated) + loop_matrix.shape[1])
    contact_slices = []
    cones = []
    for is_active, mu, J in zip(active, plant.friction, terms.jacobians):
        if is_active:
            start = len(bounds)
            contact_slices.append(slice(start, start + 3))
            columns.append(J.T)
            bounds.extend([(0, 0) if mu == 0 else (None, None)] * 2 + [(0, None)])
            if mu > 0:
                cones.append((start, mu))
        else:
            contact_slices.append(None)
    matrix = np.concatenate(columns, axis=1)
    target = terms.mass @ a + terms.bias - terms.external
    # The unconstrained solution is already optimal if it lies in the cones.
    available = np.array([bound != (0, 0) for bound in bounds], dtype=bool)
    x = np.zeros(len(bounds))
    x[available] = np.linalg.lstsq(matrix[:, available], target, rcond=None)[0]

    def inequalities(effort):
        return np.array(
            [mu * effort[i + 2] - np.linalg.norm(effort[i : i + 2]) for i, mu in cones]
        )

    def cone_jacobian(effort):
        jacobian = np.zeros((len(cones), len(effort)))
        for row, (i, mu) in enumerate(cones):
            tangent = effort[i : i + 2]
            speed = np.linalg.norm(tangent)
            if speed > 0:
                jacobian[row, i : i + 2] = -tangent / speed
            jacobian[row, i + 2] = mu
        return jacobian

    def clip_cones(effort):
        for contact_slice, mu in zip(contact_slices, plant.friction):
            if contact_slice is not None:
                force = effort[contact_slice]
                force[2] = max(force[2], 0)
                tangent_norm = np.linalg.norm(force[:2])
                if tangent_norm > mu * force[2]:
                    force[:2] *= mu * force[2] / tangent_norm

    success = True
    if any(x[s.stop - 1] < 0 for s in contact_slices if s is not None) or np.any(
        inequalities(x) < 0
    ):
        clip_cones(x)

        def objective(effort):
            residual = matrix @ effort - target
            return 0.5 * (residual @ residual), matrix.T @ residual

        constraints = (
            [{"type": "ineq", "fun": inequalities, "jac": cone_jacobian}]
            if cones
            else []
        )
        result = minimize(
            objective,
            x,
            jac=True,
            method="SLSQP",
            bounds=bounds,
            constraints=constraints,
            # Keep the termination target compatible with the checked cone
            # tolerance when SLSQP stops on a numerically active facet.
            options={"ftol": 1e-9, "maxiter": 300},
        )
        x, success = (
            result.x,
            bool(result.success and np.all(inequalities(result.x) >= -1e-8)),
        )
        clip_cones(x)

    tau = np.zeros(4)
    tau[list(actuated)] = x[: len(actuated)]
    forces = np.stack([x[s] if s is not None else np.zeros(3) for s in contact_slices])
    loop = (
        x[len(actuated) : len(actuated) + loop_matrix.shape[1]]
        if terms.loops is not None
        else None
    )
    return InverseSolution(tau, forces, loop, matrix @ x - target, success)


@dataclass(frozen=True, slots=True)
class StaticStance:
    q: np.ndarray
    v: np.ndarray
    inverse: InverseSolution

    @property
    def tau(self) -> np.ndarray:
        return self.inverse.tau


def static_equilibrium(plant: DukPlant, hip_angle: float) -> StaticStance:
    """Place both wheels on flat ground with the CoM vertically above the axle.

    Uses equal hip angles and a common sagittal axle. Only hip actuators
    supply torque. The configuration is suitable for rigid rolling contact.
    """
    if not isinstance(plant.terrain, FlatTerrain):
        raise ValueError("Static equilibrium requires flat terrain")
    model = plant.duk.model
    q = np.r_[model.neutral()[:7], hip_angle, hip_angle, 0.0, 0.0]
    v = np.zeros(plant.coordinates.nv)
    full = plant.coordinates.phi(q)
    fk = forward_kinematics(model, full)
    axle = np.stack([fk.world_transforms[wheel.body].p for wheel in plant.duk.wheels])
    relative = center_of_mass(model, full).position - axle.mean(axis=0)
    if not np.allclose(axle[0, [0, 2]], axle[1, [0, 2]], atol=1e-12, rtol=0):
        raise ValueError("Static stance requires a common sagittal axle")
    q = plant.coordinates.integrate(
        q, np.r_[0, 0, 0, 0, -np.arctan2(relative[0], relative[2]), 0, 0, 0, 0, 0]
    )
    if plant.formulation == "cut_joint":
        lift = plant.coordinates.evaluate(q, v)
        q, v = lift.q, lift.T @ v
    q[2] -= plant.gaps(q).mean()
    solution = inverse_dynamics(plant, q, v, v, active=(True, True), actuated=(0, 1))
    if not solution.success or np.linalg.norm(solution.residual, ord=np.inf) > 1e-8:
        raise ValueError(
            "This configuration has no feasible hip-only static equilibrium"
        )
    return StaticStance(q, v, solution)
