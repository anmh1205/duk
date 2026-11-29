from dataclasses import replace

import numpy as np
import pytest
from numpy.testing import assert_allclose

from duk_core.contact.laws import CompliantContact
from duk_core.contact.rigid import RigidContact
from duk_core.contact.terrain import FlatTerrain, StepTerrain
from duk_core.contact.wheel import wheel_contact
from duk_core.dynamics.inverse import inverse_dynamics, static_equilibrium
from duk_core.dynamics.plant import DukPlant, WorldWrench
from duk_core.integrators.schemes import ExplicitRK4
from duk_core.multibody.algorithms import (
    forward_kinematics,
    frame_classical_acceleration,
    frame_placement,
)
from duk_core.spatial.so3 import log


def test_compliant_laws_are_unilateral_isotropic_and_dissipative(synthetic_contact):
    planar, compliant = synthetic_contact
    mu = planar["high_friction"]
    gap = np.array([-0.002, -0.001, 0.001, -0.003])  # Test contact measurements.
    vn = np.array([-0.1, 2.0, -1.0, 0.0])
    vt = np.array([[0.03, -0.04], [0.02, 0.0], [0.04, 0.0], [0.0, 0.0]])
    output = compliant.forces(gap, vn, vt, mu)
    assert_allclose(
        output.normal,
        [
            compliant.stiffness * 0.002 + compliant.damping * 0.1,
            0,
            0,
            compliant.stiffness * 0.003,
        ],
    )
    assert_allclose(
        np.linalg.norm(output.tangent[0]),
        mu * output.normal[0] * np.tanh(0.05 / compliant.slip_scale),
    )
    assert_allclose(output.tangent[0] @ [0.04, 0.03], 0, atol=3e-16)
    assert np.all(output.dissipated_power >= 0)
    assert_allclose(output.tangent[-1], 0)
    eps = 1e-9
    near_zero = compliant.forces(gap[-1], 0, [eps], mu)
    assert_allclose(
        near_zero.tangent / eps, [-mu * output.normal[-1] / compliant.slip_scale]
    )
    # The Hunt–Crossley test uses c in s/m and a dimensionless p.
    hunt = CompliantContact(
        compliant.stiffness, 2.0, compliant.slip_scale, "hunt_crossley", 1.5
    )
    response = hunt.forces(-0.002, -0.1, [0.0], 0)
    assert_allclose(response.normal, hunt.stiffness * 0.002**1.5 * 1.2)
    assert_allclose(hunt.potential(-0.002), hunt.stiffness * 0.002**2.5 / 2.5)
    assert_allclose(hunt.forces(-0.002, 1.0, [0.0], 0).normal, 0)
    with pytest.raises(ValueError):
        compliant.forces(0, 0, [0, 0, 0], mu)
    with pytest.raises(ValueError):
        compliant.forces(0, 0, [0], -mu)
    with pytest.raises(ValueError):
        replace(compliant, slip_scale=0)


def test_contact_frame_velocity_bias_and_step_patch(rolling_plant, stance):
    plant = rolling_plant
    v = np.random.default_rng(19).normal(size=plant.manifold.nv)
    q = plant.integrate(stance.q, v, 0.04)
    eps = 1e-6
    wheel = plant.duk.wheels[0]

    def contact(q, terrain):
        full_q, full_v = plant.to_full(q, v)
        model = plant.duk.model
        return wheel_contact(
            model, forward_kinematics(model, full_q, full_v), wheel, terrain
        )

    current = contact(q, FlatTerrain())
    plus, minus = [
        contact(plant.integrate(q, v, sign * eps), FlatTerrain()) for sign in (1, -1)
    ]
    _, full_v = plant.to_full(q, v)
    assert_allclose(current.velocity, current.contact_jacobian @ full_v, atol=1e-14)
    assert_allclose(
        current.contact_bias,
        (plus.contact_jacobian - minus.contact_jacobian) @ full_v / (2 * eps),
        atol=2e-10,
    )
    # Step heights and position are test terrain values.
    step = StepTerrain(current.point[0], 0, 0.04)
    assert_allclose(contact(q, step).gap, current.gap - 0.04)
    assert step.height(step.x_s - 0.01, 0) == 0


def _run(plant, q, v, tau, duration, step, visit):
    rk = ExplicitRK4()

    def command(t, q, v):
        return tau

    for index in range(round(duration / step)):
        t = index * step
        result = rk.step(plant, t, q, v, command, step)
        q, v = result.q, result.v
        visit(t + step, q, v)
    return q, v


def test_synthetic_drop_energy_convergence_and_damping(duk, stance, synthetic_contact):
    _, compliant = synthetic_contact
    q = stance.q.copy()
    q[2] += 0.025  # Release height for the verification drop.
    tau = np.zeros(4)

    def drop(law, h):
        stage_power = []

        class PowerPlant(DukPlant):
            def acceleration(self, t, q, v, tau, f_ext=None):
                result = super().acceleration(t, q, v, tau, f_ext)
                stage_power.append(result.power.contact_dissipation.sum())
                return result

        plant = PowerPlant(duk, contact=law, terrain=FlatTerrain(), friction=(0, 0))
        energy, loss = [plant.energy(q, stance.v)], [0.0]

        def sample(t, q, v):
            energy.append(plant.energy(q, v))
            # Integrate the independent work observable with the RK4 weights.
            loss.append(loss[-1] + h * (np.array([1, 2, 2, 1]) @ stage_power) / 6)
            stage_power.clear()

        _run(plant, q, stance.v, tau, 0.2, h, sample)
        return np.asarray(energy), np.asarray(loss)

    errors = []
    for h in (0.001, 0.0005):
        energy, loss = drop(replace(compliant, damping=0), h)
        assert_allclose(loss, 0)
        errors.append(np.max(np.abs(energy - energy[0])))
    assert errors[0] < 0.001
    assert errors[1] < 0.65 * errors[0]
    h = 0.0005
    energy, dissipated = drop(compliant, h)
    balance = np.max(np.abs(energy[0] - energy - dissipated))
    increase = np.max(np.diff(energy))
    print(
        f"Synthetic drop: RK4 energy deviations {errors[0]:.6g}, {errors[1]:.6g} J; "
        f"damped loss {energy[0] - energy[-1]:.6g} J vs integral {dissipated[-1]:.6g} J; "
        f"max balance error {balance:.6g} J, step increase {increase:.6g} J"
    )
    assert energy[-1] < energy[0] - 0.1
    assert increase < 2e-6
    assert balance < 1e-4


@pytest.mark.parametrize("formulation", ["reduced", "cut_joint"])
def test_synthetic_static_stance_and_rigid_rank(duk, rolling_plant, formulation):
    plant = DukPlant(
        duk,
        formulation,
        contact=rolling_plant.contact,
        terrain=rolling_plant.terrain,
        friction=rolling_plant.friction,
    )
    stance = static_equilibrium(plant, 1.7)
    assert_allclose(stance.tau[2:], 0)
    assert_allclose(stance.inverse.residual, 0, atol=3e-13)
    output = plant.acceleration(0, stance.q, stance.v, stance.tau)
    weight = sum(body.inertia.mass for body in duk.model.bodies) * -duk.model.gravity[2]
    assert_allclose(output.a, 0, atol=2e-10)
    assert_allclose(output.gaps, 0, atol=1e-14)
    assert_allclose(output.contact_forces[:, 2].sum(), weight, atol=2e-11)
    report = output.feasibility
    assert report.feasible
    assert report.constraint_rank < report.constraint_rows
    assert_allclose(report.dynamics_residual, 0, atol=2e-11)
    assert_allclose(report.constraint_residual, 0, atol=2e-11)
    assert (output.loop_forces is not None) == (formulation == "cut_joint")
    print(
        f"Synthetic {formulation} stance: hip torque {stance.tau[:2]} N m, total normal {weight:.6g} N"
    )


def test_synthetic_rigid_sliding_disturbance_and_inverse_cone(rolling_plant, stance):
    plant = rolling_plant
    plant.contact = RigidContact(("sliding", "sliding"))
    v = stance.v.copy()
    v[:3] = plant.duk.model.bodies[0].joint.transform(stance.q[:7]).R.T @ [0.2, 0.1, 0]
    wrench = WorldWrench("C_CD_L", np.array([4, 0, 0, 0, 2, 0]))  # Test disturbance.
    output = plant.acceleration(0, stance.q, v, stance.tau, wrench)
    terms = plant.terms(stance.q, v, wrench)
    assert output.feasibility.feasible
    assert_allclose(
        terms.jacobians[:, 2] @ output.a + terms.contact_biases[:, 2], 0, atol=1e-12
    )
    tangent = output.contact_forces[:, :2]
    assert_allclose(
        tangent,
        -plant.friction[:, None]
        * output.contact_forces[:, 2, None]
        * output.slip_velocities
        / np.linalg.norm(output.slip_velocities, axis=1)[:, None],
        atol=1e-12,
    )
    assert np.all(output.power.contact_dissipation > 0)
    model = plant.duk.model
    full_q, full_v = plant.to_full(stance.q, v)
    fk = forward_kinematics(model, full_q, full_v)
    eps = 1e-6
    moved = forward_kinematics(
        plant.duk.model, plant.to_full(plant.integrate(stance.q, v, eps), v)[0]
    )
    displacement = (
        frame_placement(plant.duk.model, moved, wrench.frame).p
        - frame_placement(plant.duk.model, fk, wrench.frame).p
    ) / eps
    assert_allclose(output.power.external, wrench.wrench[:3] @ displacement, atol=1e-8)
    rotating = v.copy()
    rotating[4] = 0.5
    before = frame_placement(model, fk, wrench.frame)
    after = frame_placement(
        model,
        forward_kinematics(
            model, plant.to_full(plant.integrate(stance.q, rotating, eps), rotating)[0]
        ),
        wrench.frame,
    )
    twist = np.r_[(after.p - before.p) / eps, log(after.R @ before.R.T) / eps]
    assert_allclose(
        plant.terms(stance.q, rotating, wrench).external @ rotating,
        wrench.wrench @ twist,
        atol=1e-7,
    )
    # Large upward/sideways desired acceleration forces the optimum onto the cones.
    desired = np.zeros_like(v)
    desired[1] = 30
    inverse = inverse_dynamics(plant, stance.q, stance.v, desired)
    assert inverse.success
    assert np.all(inverse.contact_forces[:, 2] >= 0)
    assert np.all(
        np.linalg.norm(inverse.contact_forces[:, :2], axis=1)
        <= plant.friction * inverse.contact_forces[:, 2] + 1e-8
    )
    assert np.linalg.norm(inverse.residual) > 1
    plant.contact = RigidContact(("rolling", "rolling"))
    lift_off = WorldWrench("wheel_L", np.array([0, 0, 100, 0, 0, 0]))  # Test load.
    output = plant.acceleration(0, stance.q, stance.v, stance.tau, lift_off)
    assert not output.feasibility.feasible
    assert np.min(output.feasibility.normal_margin) < 0


def test_synthetic_driven_rolling_slip_scales(
    duk, rolling_plant, stance, synthetic_contact
):
    planar, compliant = synthetic_contact
    q = stance.q.copy()
    tau = stance.tau + [0, 0, -0.06, -0.06]  # Constant test wheel torque.
    weight = stance.inverse.contact_forces[:, 2].sum()
    q[2] -= weight / (2 * compliant.stiffness)
    peaks = []
    for scale in (compliant.slip_scale, planar["slip_scale"]):
        plant = DukPlant(
            duk,
            contact=replace(compliant, slip_scale=scale),
            terrain=FlatTerrain(),
            friction=rolling_plant.friction,
        )
        slips = []

        def sample(t, q, v):
            slips.append(np.max(np.abs(plant.terms(q, v).contact_velocities[:, :2])))

        result, _ = _run(plant, q, stance.v, tau, 0.08, 0.0002, sample)
        assert result[0] - q[0] > 0.0003
        peaks.append(max(slips))
    slips = []

    def sample_rigid(t, q, v):
        state = rolling_plant.acceleration(t, q, v, tau)
        slips.append(np.max(np.abs(state.slip_velocities)))
        assert state.feasibility.feasible

    result, _ = _run(rolling_plant, stance.q, stance.v, tau, 0.08, 0.004, sample_rigid)
    assert result[0] - stance.q[0] > 0.0003
    print(
        f"Synthetic peak compliant slips {peaks[0]:.6g}, {peaks[1]:.6g} m/s; rigid {max(slips):.6g} m/s"
    )
    assert peaks[1] < 0.5 * peaks[0] < 0.005
    assert max(slips) < 1e-10


def test_synthetic_contact_formulations_agree_and_cd_moments_balance(
    duk, rolling_plant, stance, synthetic_contact
):
    law = synthetic_contact[1]
    plant = DukPlant(
        duk, contact=law, terrain=FlatTerrain(), friction=rolling_plant.friction
    )
    cut = DukPlant(
        duk,
        "cut_joint",
        contact=law,
        terrain=plant.terrain,
        friction=plant.friction,
        baumgarte=(20, 20),
    )
    q = stance.q.copy()
    q[2] -= stance.inverse.contact_forces[:, 2].sum() / (2 * law.stiffness)
    v = stance.v
    tau = stance.tau + [0.01, -0.01, -0.04, -0.035]  # Asymmetric test inputs.
    model = duk.model
    traces = []
    errors, angular_errors, moments, drift = [], [], [], []
    frames = ["torso", "wheel_L", "wheel_R"]

    def poses(q):
        fk = forward_kinematics(model, q)
        return [frame_placement(model, fk, name) for name in frames]

    def sample_reduced(t, q, v):
        full_q, _ = plant.to_full(q, v)
        traces.append(poses(full_q))

    def sample_cut(t, q, v):
        comparisons = list(zip(traces[len(errors)], poses(q)))
        errors.append(
            max(
                np.linalg.norm(expected.p - actual.p)
                for expected, actual in comparisons
            )
        )
        angular_errors.append(
            max(
                np.linalg.norm(log(expected.R.T @ actual.R))
                for expected, actual in comparisons
            )
        )
        output = cut.acceleration(t, q, v, tau)
        drift.append(np.max(np.abs(output.loop_residual)))
        fk = forward_kinematics(model, q, v, output.a)
        torso = frame_placement(model, fk, "torso")
        for index, side in enumerate(("L", "R")):
            name = f"CD_{side}"
            link = model.bodies[duk.body_indices[name]].inertia
            D = frame_placement(model, fk, name)
            C = frame_placement(model, fk, f"C_CD_{side}")
            r_G = D.R @ link.com
            axis = D.R @ [0, -1, 0]
            omega = D.R @ fk.velocities[duk.body_indices[name], 3:]
            a_D, alpha = frame_classical_acceleration(model, fk, name).reshape(2, 3)
            a_G = a_D + np.cross(alpha, r_G) + np.cross(omega, np.cross(omega, r_G))
            inertia = D.R @ link.I_com @ D.R.T
            lx, lz = output.loop_forces[2 * index : 2 * index + 2]
            reaction = -torso.R @ [lx, 0, lz]
            applied = np.cross(C.p - D.p, reaction) + np.cross(
                r_G, link.mass * model.gravity
            )
            inertial = (
                np.cross(r_G, link.mass * a_G)
                + inertia @ alpha
                + np.cross(omega, inertia @ omega)
            )
            moments.append(axis @ (applied - inertial))

    _run(plant, q, v, tau, 0.3, 0.0015, sample_reduced)
    _run(cut, *plant.to_full(q, v), tau, 0.3, 0.0015, sample_cut)
    print(
        f"Synthetic formulation comparison: trajectory {max(errors):.6g} m, {max(angular_errors):.6g} rad, loop "
        f"drift {max(drift):.6g} m, passive CD moment {np.max(np.abs(moments)):.6g} N m"
    )
    assert max(errors) < 2e-6
    assert max(angular_errors) < 5e-5
    assert max(drift) < 1e-7
    assert_allclose(moments, 0, atol=1e-10)
