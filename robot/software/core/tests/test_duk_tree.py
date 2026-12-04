from dataclasses import replace

import numpy as np
import pytest
from numpy.testing import assert_allclose
from oracles.planar_lagrangian import NumericPlanarBiped, build_planar_biped_model

from duk_core.constraints.baumgarte import forward_dynamics, project, solve
from duk_core.constraints.loop import LoopTerms, loop_terms
from duk_core.constraints.reduction import reduced_dynamics
from duk_core.multibody.algorithms import crba, forward_kinematics, frame_placement
from duk_core.robot.coordinates import ReducedCoordinates
from duk_core.robot.fourbar import passive_angle_kinematics, solve_leg_pose
from duk_core.spatial.so3 import skew


@pytest.fixture(scope="module")
def planar(geometry, parameters):
    pytest.importorskip("sympy")
    return NumericPlanarBiped(build_planar_biped_model(geometry), parameters.planar)


def test_parameter_provenance_and_validation(parameters):
    assert parameters.status == "synthetic_research_only"
    assert parameters.source
    for allowed in ("identified", "measured", "cad"):
        assert replace(parameters, status=allowed).status == allowed
    with pytest.raises(ValueError, match="provenance"):
        replace(parameters, status="unknown")
    with pytest.raises(ValueError, match="positive"):
        replace(parameters, planar={**parameters.planar, "m_body_kg": 0})
    with pytest.raises(ValueError, match="axisymmetric"):
        replace(
            parameters,
            transverse_inertias_kg_m2={
                **parameters.transverse_inertias_kg_m2,
                "wheel_L": (0.001, 0.002),
            },
        )


def test_coordinate_lift_closes_named_points_and_spans_the_null_space(duk):
    rng = np.random.default_rng(328)
    model = duk.model
    coordinates = ReducedCoordinates(duk)
    for _ in range(6):
        y = np.r_[
            model.neutral()[:7], rng.uniform(1.4, 2.2, size=2), rng.normal(size=2)
        ]
        base_delta = np.r_[0.5 * rng.normal(size=6), np.zeros(4)]
        y = coordinates.integrate(y, base_delta)
        yd = rng.normal(size=coordinates.nv)
        lift = coordinates.evaluate(y, yd)
        v = lift.T @ yd
        jac = loop_terms(model, lift.q, duk.loops, v)
        assert_allclose(jac.g, 0, atol=1e-12, rtol=0)
        assert_allclose(jac.G @ lift.T, 0, atol=1e-12, rtol=0)
        assert_allclose(jac.G @ lift.convective, jac.gamma, atol=1e-12, rtol=0)
        assert np.linalg.matrix_rank(jac.G) == 4
        assert np.linalg.matrix_rank(lift.T) == model.nv - 4

        data = forward_kinematics(model, lift.q)
        torso = data.world_transforms[0].inverse()
        for i, side in enumerate(("L", "R")):
            pose = solve_leg_pose(duk.geometry, y[7 + i])
            mount = np.array(
                [
                    duk.parameters.planar[f"a_{side}_x_m"],
                    duk.parameters.lateral_mounts_m[i],
                    duk.parameters.planar[f"a_{side}_z_m"],
                ]
            )
            for name, point in (
                (f"AB_{side}", pose.a),
                (f"BCO_{side}", pose.b),
                (f"CD_{side}", pose.d),
                (f"wheel_{side}", pose.o),
                (f"C_BCO_{side}", pose.c),
                (f"C_CD_{side}", pose.c),
            ):
                world = frame_placement(model, data, name).p
                assert_allclose(
                    torso.act(world), mount + [point[0], 0, point[1]], atol=1e-15
                )

        eps = 1e-6
        plus, minus = [
            coordinates.evaluate(coordinates.integrate(y, yd, sign * eps), yd)
            for sign in (1, -1)
        ]
        assert_allclose(model.difference(minus.q, plus.q) / (2 * eps), v, atol=5e-10)
        assert_allclose(
            (plus.T - minus.T) @ yd / (2 * eps), lift.convective, atol=5e-10
        )


def test_off_manifold_loop_derivatives_and_projection(duk):
    rng = np.random.default_rng(7)
    model = duk.model
    reduced = ReducedCoordinates(duk)
    y = np.r_[model.neutral()[:7], [1.6, 1.8, 0.3, -0.2]]
    q = model.integrate(reduced.phi(y), rng.normal(size=model.nv), 0.12)
    v = rng.normal(size=model.nv)
    terms = loop_terms(model, q, duk.loops, v)
    assert np.linalg.norm(terms.g) > 1e-3
    eps = 1e-6
    plus, minus = [
        loop_terms(model, model.integrate(q, v, sign * eps), duk.loops)
        for sign in (1, -1)
    ]
    assert_allclose(terms.G @ v, (plus.g - minus.g) / (2 * eps), atol=2e-10)
    assert_allclose(terms.gamma, (minus.G - plus.G) @ v / (2 * eps), atol=2e-10)
    alpha, beta = 6.0, 8.0
    result = forward_dynamics(
        model, q, v, duk.S, np.zeros(4), duk.loops, alpha=alpha, beta=beta
    )
    assert_allclose(
        terms.G @ result.acceleration - terms.gamma,
        -2 * alpha * (terms.G @ v) - beta**2 * terms.g,
        atol=2e-14,
    )
    projected_q, projected_v = project(model, q, v, duk.loops)
    projected = loop_terms(model, projected_q, duk.loops)
    assert_allclose(projected.g, 0, atol=1e-12)
    assert_allclose(projected.G @ projected_v, 0, atol=1e-12)


def test_kkt_multiplier_sign_and_rank_deficient_fallback():
    mass = np.diag([3.0, 2.0])
    velocity = np.zeros(2)
    force = np.array([6.0, -8.0])
    terms = LoopTerms(np.zeros(2), np.array([[0.0, 1.0], [0.0, 1.0]]), np.zeros(2))
    with pytest.raises(np.linalg.LinAlgError):
        solve(mass, velocity, force, velocity, terms)
    result = solve(mass, velocity, force, velocity, terms, pseudoinverse=True)
    assert_allclose(
        mass @ result.acceleration, force + terms.G.T @ result.multipliers, atol=1e-13
    )
    assert_allclose(result.acceleration, [2.0, 0.0], atol=1e-13)
    assert_allclose(result.multipliers, [4.0, 4.0], atol=1e-13)


def test_reduced_dynamics_matches_planar_lagrangian(duk, planar):
    coordinates = ReducedCoordinates(duk)
    eta_dot = np.array([0.5, -0.4, 0.7, 0.45, -0.25, -1.3, 0.6])
    zero = np.zeros(coordinates.nv)
    for angle, hip, spins in (
        (0.15, 1.4, (0.9, -0.3)),
        (-0.35, 1.7, (-0.4, 0.8)),
        (0.6, 2.1, (1.2, 0.7)),
    ):
        # eta uses absolute CCW spin φ. In the full configuration the wheel
        # frame's absolute angle is θ + β(q) + ψ, so ψ = φ − θ − β(q).
        eta = np.r_[[0.4, 0.7, angle, hip, hip], spins]
        carrier, _ = passive_angle_kinematics(
            duk.geometry, solve_leg_pose(duk.geometry, hip)
        )
        y = np.r_[
            [eta[0], 0.0, eta[1]],
            [0, -np.sin(angle / 2), 0, np.cos(angle / 2)],
            eta[3:5],
            eta[5:] - angle - carrier.angle,
        ]
        lift = coordinates.evaluate(y, zero)
        rotation = duk.model.bodies[0].joint.transform(y[:7]).R
        sagittal = np.zeros((coordinates.nv, 7))
        sagittal[:3, :2] = rotation.T[:, [0, 2]]
        sagittal[4, 2] = -1
        sagittal[6:, 3:] = np.eye(4)
        sagittal[8:, 2] = -1
        sagittal[8:, 3:5] = -carrier.first * np.eye(2)
        yd = sagittal @ eta_dot
        sagittal_bias = np.zeros(coordinates.nv)
        sagittal_bias[:3] = -skew(yd[3:6]) @ yd[:3]
        sagittal_bias[8:] = -carrier.second * eta_dot[3:5] ** 2

        oracle = planar.evaluate(eta, eta_dot)
        reduced = reduced_dynamics(duk.model, coordinates, y, yd, duk.S)
        static = reduced_dynamics(duk.model, coordinates, y, zero, duk.S)
        assert_allclose(reduced.mass, lift.T.T @ crba(duk.model, lift.q) @ lift.T)
        assert_allclose(
            sagittal.T @ reduced.mass @ sagittal, oracle.mass, rtol=1e-11, atol=1e-13
        )
        assert_allclose(
            sagittal.T @ static.bias, oracle.gravity, rtol=1e-11, atol=1e-13
        )
        assert_allclose(
            sagittal.T @ (reduced.bias + reduced.mass @ sagittal_bias),
            oracle.bias,
            rtol=1e-11,
            atol=1e-13,
        )
        assert_allclose(
            sagittal.T @ reduced.actuation, oracle.input, rtol=1e-11, atol=1e-13
        )


def test_full_and_reduced_accelerations_agree_on_manifold(duk):
    model = duk.model
    coordinates = ReducedCoordinates(duk)
    y = np.r_[model.neutral()[:7], [1.60, 1.81, 0.2, -0.4]]
    yd = np.array([0.3, -0.2, 0.1, 0.7, -0.5, 0.2, 0.6, -0.4, 0.2, 1.1])
    u = np.array([0.4, 0.1, -0.05, 0.12])
    lift = coordinates.evaluate(y, yd)
    dae = forward_dynamics(model, lift.q, lift.T @ yd, duk.S, u, duk.loops)
    reduced = reduced_dynamics(model, coordinates, y, yd, duk.S)
    ydd = np.linalg.solve(reduced.mass, reduced.actuation @ u - reduced.bias)
    assert_allclose(
        dae.acceleration, lift.T @ ydd + lift.convective, atol=7e-13, rtol=1e-11
    )
