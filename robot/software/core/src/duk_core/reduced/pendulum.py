"""Wheeled inverted pendulum from locked hips and symmetric sagittal rolling."""

from dataclasses import dataclass

import numpy as np

from ..contact.terrain import FlatTerrain
from ..dynamics.plant import DukPlant
from ..multibody.algorithms import forward_kinematics
from .sagittal import SagittalPlant


@dataclass(frozen=True, slots=True)
class WheeledPendulum:
    """Aggregate properties and the closed-form upright model.

    State is [axle x, axle velocity, lean, lean rate]. Lean is zero with
    the upper CoM over the axle, positive forward (+y rotation). Input is
    total forward wheel torque (+y); each tree wheel receives −torque/2.
    """

    wheel_mass: float
    wheel_inertia: float
    upper_mass: float
    length: float
    pitch_inertia_about_axle: float
    radius: float
    gravity: float
    wheel_damping: float

    def linearize(self) -> tuple[np.ndarray, np.ndarray]:
        coupling = self.upper_mass * self.length
        mass = np.array(
            [
                [
                    self.upper_mass
                    + self.wheel_mass
                    + self.wheel_inertia / self.radius**2,
                    coupling,
                ],
                [coupling, self.pitch_inertia_about_axle],
            ]
        )
        motor = np.array([1 / self.radius, -1])
        a = np.zeros((4, 4))
        a[0, 1] = a[2, 3] = 1
        a[[1, 3], 2] = np.linalg.solve(mass, [0, coupling * self.gravity])
        a[np.ix_([1, 3], [1, 3])] = np.linalg.solve(
            mass, -self.wheel_damping * np.outer(motor, motor)
        )
        b = np.zeros((4, 1))
        b[[1, 3], 0] = np.linalg.solve(mass, motor)
        return a, b


class LockedHipPendulum:
    """Project the full reduced equations onto fixed hips and rolling motion.

    The two coaxial wheels have equal radii. Constraints fix the wheel
    center height and absolute spin as a function of axle position. Hips
    are held by ideal constraint reactions, so they do no virtual work.
    """

    def __init__(self, plant: DukPlant, hip_angle: float):
        if not isinstance(plant.terrain, FlatTerrain):
            raise ValueError("The pendulum view requires flat terrain")
        self.sagittal = SagittalPlant(plant)
        self.hip_angle = hip_angle
        model = plant.duk.model
        lift = self.sagittal.lift(np.array([0, 0, 0, hip_angle, 0]), np.zeros(5))
        full_q, _ = plant.to_full(lift.q, lift.v)
        fk = forward_kinematics(model, full_q)
        wheels = plant.duk.wheels
        indices = {wheel.body for wheel in wheels}
        self.axle_offset = fk.world_transforms[wheels[0].body].p[[0, 2]]
        if (
            not np.allclose(
                self.axle_offset,
                fk.world_transforms[wheels[1].body].p[[0, 2]],
                atol=1e-12,
                rtol=0,
            )
            or wheels[0].radius != wheels[1].radius
        ):
            raise ValueError("Locked hips require a common sagittal axle and radius")
        mass_wheel = inertia_wheel = mass_upper = inertia_upper = wheel_damping = 0.0
        moment = np.zeros(2)
        for i, (body, pose) in enumerate(zip(model.bodies, fk.world_transforms)):
            inertia = body.inertia
            I_y = pose.R[1] @ inertia.I_com @ pose.R[1]
            if i in indices:
                mass_wheel += inertia.mass
                inertia_wheel += I_y
                wheel_damping += model.damping[body.v_slice][0]
            else:
                offset = pose.act(inertia.com)[[0, 2]] - self.axle_offset
                mass_upper += inertia.mass
                moment += inertia.mass * offset
                inertia_upper += I_y + inertia.mass * (offset @ offset)
        self.upright_pitch = float(np.arctan2(*moment))
        self.aggregate = WheeledPendulum(
            mass_wheel,
            inertia_wheel,
            mass_upper,
            float(np.linalg.norm(moment) / mass_upper),
            inertia_upper,
            wheels[0].radius,
            -model.gravity[2],
            wheel_damping,
        )
        if self.aggregate.length <= np.finfo(float).eps:
            raise ValueError("The upper assembly must have a CoM offset from the axle")
        self.axle_height = plant.terrain.z0 + self.aggregate.radius

    def derivative(self, state: np.ndarray, torque: float) -> np.ndarray:
        """Evaluate [axle velocity, axle acceleration, lean rate, lean acceleration]."""
        x, xd, lean, leand = state
        pitch = self.upright_pitch - lean
        sine, cosine = np.sin(pitch), np.cos(pitch)
        offset = np.array([[cosine, -sine], [sine, cosine]]) @ self.axle_offset
        radius = self.aggregate.radius
        torso = np.array([x, self.axle_height]) - offset
        position = np.r_[torso, pitch, self.hip_angle, -x / radius]
        tangent = np.array(
            [[1, -offset[1]], [0, offset[0]], [0, -1], [0, 0], [-1 / radius, 0]]
        )
        velocity = tangent @ [xd, leand]
        convective = np.r_[offset * leand**2, 0, 0, 0]
        terms = self.sagittal.terms(position, velocity)
        command = np.array([0, 0, -torque / 2, -torque / 2])
        mass = tangent.T @ terms.mass @ tangent
        rhs = tangent.T @ (
            terms.actuation @ command - terms.bias - terms.mass @ convective
        )
        xdd, leandd = np.linalg.solve(mass, rhs)
        return np.array([xd, xdd, leand, leandd])

    def linearize(self, epsilon: float = 1e-5) -> tuple[np.ndarray, np.ndarray]:
        """Central differences of the projected nonlinear dynamics at upright."""
        if not np.isfinite(epsilon) or epsilon <= 0:
            raise ValueError("Use a finite positive perturbation")
        # Axle x is cyclic on flat ground: it translates the assembly and
        # rotates the axisymmetric wheels without changing the dynamics.
        a = np.zeros((4, 4))
        for i, delta in enumerate(epsilon * np.eye(4)[1:], start=1):
            a[:, i] = (self.derivative(delta, 0) - self.derivative(-delta, 0)) / (
                2 * epsilon
            )
        zero = np.zeros(4)
        b = (self.derivative(zero, epsilon) - self.derivative(zero, -epsilon)) / (
            2 * epsilon
        )
        return a, b[:, None]
