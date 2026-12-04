"""DUK forward dynamics in reduced and cut-joint coordinates."""

from collections.abc import Callable
from dataclasses import dataclass, field
from functools import cached_property, partial
from typing import Literal

import numpy as np

from ..constraints.baumgarte import solve as solve_loops
from ..constraints.loop import LoopTerms, loop_terms
from ..constraints.reduction import reduce_terms
from ..contact.laws import CompliantContact
from ..contact.rigid import ContactFeasibility, RigidContact
from ..contact.terrain import Terrain
from ..contact.wheel import UndefinedWheelContact, wheel_contact
from ..multibody.algorithms import (
    crba,
    forward_kinematics,
    frame_jacobian,
    nonlinear_effects,
)
from ..robot.coordinates import ReducedCoordinates
from ..robot.duk import DukModel


@dataclass(frozen=True, slots=True)
class WorldWrench:
    """Force and moment in world axes, both applied at the named frame origin."""

    frame: str
    wrench: np.ndarray


@dataclass(frozen=True, slots=True)
class PlantTerms:
    mass: np.ndarray
    bias: np.ndarray
    actuation: np.ndarray
    external: np.ndarray
    jacobians: np.ndarray
    contact_biases: np.ndarray
    gaps: np.ndarray
    contact_velocities: np.ndarray
    loops: LoopTerms | None
    joint_dissipation: float


@dataclass(frozen=True, slots=True)
class PowerTerms:
    """Power in watts. Positive dissipation removes mechanical energy."""

    actuator: float
    external: float
    joint_dissipation: float
    contact_dissipation: np.ndarray
    loop: float


@dataclass(frozen=True)
class PlantOutput:
    a: np.ndarray
    contact_forces: np.ndarray
    loop_forces: np.ndarray | None
    power: PowerTerms
    feasibility: ContactFeasibility | None
    loop_residual: np.ndarray | None
    _observe: Callable = field(repr=False, compare=False)

    @cached_property
    def contact_observables(self):
        """The gap, tangential speed and validity arrays in left/right order."""
        return self._observe()

    @property
    def gaps(self):
        return self.contact_observables[0]

    @property
    def slip_velocities(self):
        return self.contact_observables[1]


class DukPlant:
    """Open tree with loop closure or its reduced lift, on horizontal patches.

    Wheel arrays use left/right order and contact force components use
    [longitudinal, lateral, normal]. Loop multipliers are torso x/z forces at
    C on BCO, paired with their negatives on CD on the loop surface.
    """

    lie_algebra_size = 6

    def __init__(
        self,
        duk_model: DukModel,
        formulation: Literal["reduced", "cut_joint"] = "reduced",
        *,
        contact: CompliantContact | RigidContact,
        terrain: Terrain,
        friction: tuple[float, float],
        baumgarte: tuple[float, float] = (0.0, 0.0),
    ):
        if formulation not in ("reduced", "cut_joint"):
            raise ValueError("Expected reduced or cut_joint formulation")
        if not isinstance(contact, (CompliantContact, RigidContact)):
            raise TypeError("Expected a compliant or rigid contact law")
        self.duk = duk_model
        self.formulation = formulation
        self.coordinates = ReducedCoordinates(duk_model)
        self.manifold = (
            self.coordinates if formulation == "reduced" else duk_model.model
        )
        self.contact = contact
        self.disturbance: WorldWrench | None = None
        self.terrain = terrain
        self.friction = friction
        gains = np.asarray(baumgarte, dtype=float)
        if gains.shape != (2,) or not np.isfinite(gains).all() or np.any(gains < 0):
            raise ValueError("Provide two finite, nonnegative Baumgarte gains")
        self.baumgarte = tuple(gains)

    @property
    def friction(self) -> np.ndarray:
        return self._friction

    @friction.setter
    def friction(self, value):
        values = np.array(value, dtype=float)
        if values.shape != (2,) or not np.isfinite(values).all() or np.any(values < 0):
            raise ValueError("Provide two finite, nonnegative friction coefficients")
        values.setflags(write=False)
        self._friction = values

    def integrate(self, q: np.ndarray, v: np.ndarray, dt: float = 1.0) -> np.ndarray:
        return self.manifold.integrate(q, v, dt)

    def difference(self, q0: np.ndarray, q1: np.ndarray) -> np.ndarray:
        return self.manifold.difference(q0, q1)

    def to_full(self, q: np.ndarray, v: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        if self.formulation == "cut_joint":
            return np.asarray(q), np.asarray(v)
        lift = self.coordinates.evaluate(q, v)
        return lift.q, lift.T @ v

    def gaps(self, q: np.ndarray) -> np.ndarray:
        full_q, _ = self.to_full(q, np.zeros(self.manifold.nv))
        model = self.duk.model
        fk = forward_kinematics(model, full_q)
        return np.array(
            [
                wheel_contact(model, fk, wheel, terrain=self.terrain).gap
                for wheel in self.duk.wheels
            ]
        )

    def terms(
        self,
        q: np.ndarray,
        v: np.ndarray,
        f_ext: WorldWrench | None = None,
        *,
        observe_inactive: bool = True,
    ) -> PlantTerms:
        """Evaluate dynamics, contact kinematics and external generalized load."""
        model = self.duk.model
        lift = (
            self.coordinates.evaluate(q, v) if self.formulation == "reduced" else None
        )
        full_q, full_v = (lift.q, lift.T @ v) if lift is not None else (q, v)
        mass = crba(model, full_q)
        bias = nonlinear_effects(model, full_q, full_v)
        actuation = self.duk.S
        active = self._active_wheels()
        fk = (
            forward_kinematics(model, full_q, full_v)
            if observe_inactive or any(active) or f_ext is not None
            else None
        )
        J = np.zeros((2, 3, model.nv))
        jdot = np.zeros((2, 3))
        gaps, speeds = np.zeros(2), np.zeros((2, 3))
        for i, required in enumerate(active):
            if not (required or observe_inactive):
                continue
            geometry = wheel_contact(
                model, fk, self.duk.wheels[i], terrain=self.terrain
            )
            J[i], jdot[i] = geometry.contact_jacobian, geometry.contact_bias
            gaps[i], speeds[i] = geometry.gap, geometry.velocity
        external = np.zeros(model.nv)
        if f_ext is not None:
            wrench = np.asarray(f_ext.wrench, dtype=float)
            if wrench.shape != (6,) or not np.isfinite(wrench).all():
                raise ValueError("Expected a finite world [force, moment] wrench")
            external = (
                frame_jacobian(model, fk, f_ext.frame, "local_world_aligned").T @ wrench
            )
        loops = None
        if lift is None:
            loops = loop_terms(model, full_q, self.duk.loops, full_v)
        else:
            reduced = reduce_terms(mass, bias, actuation, lift.T, lift.convective)
            mass, bias, actuation = reduced.mass, reduced.bias, reduced.actuation
            external = lift.T.T @ external
            jdot += J @ lift.convective
            J = J @ lift.T
        return PlantTerms(
            mass,
            bias,
            actuation,
            external,
            J,
            jdot,
            gaps,
            speeds,
            loops,
            float(model.damping @ full_v**2),
        )

    def acceleration(
        self,
        t: float,
        q: np.ndarray,
        v: np.ndarray,
        tau: np.ndarray,
        f_ext: WorldWrench | None = None,
    ) -> PlantOutput:
        terms = self.terms(
            q,
            v,
            self.disturbance if f_ext is None else f_ext,
            observe_inactive=False,
        )
        tau = np.asarray(tau, dtype=float)
        if tau.shape != (terms.actuation.shape[1],) or not np.isfinite(tau).all():
            raise ValueError("Expected finite hip L/R and wheel L/R torques")
        applied = terms.actuation @ tau
        force = applied + terms.external
        J, speed = terms.jacobians, terms.contact_velocities
        alpha, beta = self.baumgarte
        loops = terms.loops
        loop_force, report = None, None
        if isinstance(self.contact, RigidContact):
            G = loops.G if loops is not None else np.empty((0, len(v)))
            target = (
                loops.gamma - 2 * alpha * (G @ v) - beta**2 * loops.g
                if loops is not None
                else np.empty(0)
            )
            solved = self.contact.solve(
                terms.mass,
                force - terms.bias,
                J,
                terms.contact_biases,
                speed,
                self.friction,
                G,
                target,
            )
            a, forces, report = (
                solved.acceleration,
                solved.contact_forces,
                solved.feasibility,
            )
            loop_force = solved.loop_forces if loops is not None else None
            dissipation = -np.sum(forces * speed, axis=1)
        else:
            contact = self.contact.forces(
                terms.gaps, speed[:, 2], speed[:, :2], self.friction
            )
            forces = np.column_stack((contact.tangent, contact.normal))
            dissipation = contact.dissipated_power
            force += np.einsum("wji,wj->i", J, forces)
            if loops is None:
                a = np.linalg.solve(terms.mass, force - terms.bias)
            else:
                solved = solve_loops(
                    terms.mass, terms.bias, force, v, loops, alpha=alpha, beta=beta
                )
                a, loop_force = solved.acceleration, solved.multipliers
        power = PowerTerms(
            float(v @ applied),
            float(v @ terms.external),
            terms.joint_dissipation,
            dissipation,
            float(loop_force @ (loops.G @ v)) if loops is not None else 0.0,
        )
        gaps, slip = terms.gaps, speed[:, :2]
        active = self._active_wheels()
        q_obs, v_obs = (
            (None, None)
            if all(active)
            else (np.array(q, copy=True), np.array(v, copy=True))
        )
        return PlantOutput(
            a,
            forces,
            loop_force,
            power,
            report,
            loops.g if loops is not None else None,
            partial(
                self._complete_observables,
                q_obs,
                v_obs,
                gaps,
                slip,
                active,
                self.terrain,
            ),
        )

    def _active_wheels(self):
        if isinstance(self.contact, RigidContact):
            return tuple(mode != "inactive" for mode in self.contact.active_set)
        return True, True

    def _complete_observables(self, q, v, gaps, slip, active, terrain):
        valid = np.ones(2, dtype=bool)
        if all(active):
            return gaps, slip, valid
        fk = forward_kinematics(self.duk.model, *self.to_full(q, v))
        for i, required in enumerate(active):
            if not required:
                try:
                    wheel = wheel_contact(
                        self.duk.model, fk, self.duk.wheels[i], terrain=terrain
                    )
                except UndefinedWheelContact:
                    valid[i] = False
                else:
                    gaps[i], slip[i] = wheel.gap, wheel.velocity[:2]
        return gaps, slip, valid

    def energy(self, q: np.ndarray, v: np.ndarray) -> float:
        """Total kinetic, gravitational and compliant spring energy in joules."""
        full_q, full_v = self.to_full(q, v)
        model = self.duk.model
        fk = forward_kinematics(model, full_q, full_v)
        energy = sum(
            0.5 * velocity @ body.inertia.matrix() @ velocity
            - body.inertia.mass * (model.gravity @ pose.act(body.inertia.com))
            for body, pose, velocity in zip(
                model.bodies, fk.world_transforms, fk.velocities
            )
        )
        if isinstance(self.contact, CompliantContact):
            gaps = [
                wheel_contact(model, fk, wheel, terrain=self.terrain).gap
                for wheel in self.duk.wheels
            ]
            energy += self.contact.potential(gaps).sum()
        return float(energy)
