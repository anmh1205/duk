import numpy as np
from manifold_rk4 import step
from numpy.testing import assert_allclose

from duk_core.multibody.algorithms import (
    aba,
    center_of_mass,
    centroidal_momentum,
    crba,
    forward_kinematics,
    frame_classical_acceleration,
    frame_classical_acceleration_bias,
    frame_jacobian,
    frame_placement,
    gravity_vector,
    kinetic_energy,
    nonlinear_effects,
    potential_energy,
    rnea,
)
from duk_core.multibody.joints import FreeFlyer, Revolute
from duk_core.multibody.model import Model
from duk_core.spatial.inertia import SpatialInertia
from duk_core.spatial.se3 import Transform
from duk_core.spatial.so3 import exp


def _double_pendulum(floating=False):
    model = Model(gravity=(0, 0, 0 if floating else -9.81))
    axis = Revolute([0, -1, 0])
    parent = -1
    if floating:
        parent = model.add_body(
            "base",
            -1,
            FreeFlyer(),
            Transform(),
            SpatialInertia(2.1, [0.1, 0.2, -0.1], np.diag([0.5, 0.4, 0.3])),
        )
    link1 = model.add_body(
        "link1",
        parent,
        axis,
        Transform(),
        SpatialInertia(1.7, [0.3, 0, 0], np.diag([0.11, 0.16, 0.12])),
    )
    link2 = model.add_body(
        "link2",
        link1,
        axis,
        Transform(p=[0.9, 0, 0]),
        SpatialInertia(1.3, [0.45, 0, 0], np.diag([0.14, 0.18, 0.13])),
    )
    model.add_frame("tip", link2, Transform(exp([0.2, 0.3, -0.1]), [0.8, 0.2, 0.1]))
    return model


def test_single_free_body_newton_euler_with_gravity_and_local_wrench():
    model = Model(gravity=[0.6, 0.1, -9.4])
    mass, com = 3.5, np.array([0.2, -0.3, 0.1])
    tensor = np.diag([0.8, 0.9, 1.2])
    inertia = SpatialInertia(mass, com, tensor)
    model.add_body("base", -1, FreeFlyer(), Transform(), inertia)
    expected_twist = np.array([0.3, -0.7, 0.4, 0.6, 0.2, -0.1])
    q = model.integrate(model.neutral(), expected_twist)
    assert_allclose(model.difference(model.neutral(), q), expected_twist, atol=1e-15)
    v = np.array([0.7, -0.8, 1.1, -1.2, 0.6, 1.4])
    u, omega = np.split(v, 2)
    tau = np.array([2.0, -2.0, 4.0, -0.4, 0.9, -0.2])
    f_ext = np.array([[0.5, 1.1, 0.1, 0.3, 0.2, 0.4]])
    force, moment = np.split(tau + f_ext[0], 2)
    alpha = np.linalg.solve(
        tensor, moment - np.cross(com, force) - np.cross(omega, tensor @ omega)
    )
    g_body = model.bodies[0].joint.transform(q).R.T @ model.gravity
    linear = (
        force / mass
        + g_body
        - np.cross(alpha, com)
        - np.cross(omega, u)
        - np.cross(omega, np.cross(omega, com))
    )
    assert_allclose(crba(model, q), inertia.matrix(), atol=1e-15)
    assert_allclose(aba(model, q, v, tau, f_ext), np.r_[linear, alpha], atol=1e-14)
    assert_allclose(rnea(model, q, v, np.r_[linear, alpha], f_ext), tau, atol=2e-14)


def test_double_pendulum_mass_bias_and_christoffel():
    model = _double_pendulum()
    model.damping[:] = [0.08, 0.04]
    q = np.array([0.3, -0.7])
    v = np.array([1.4, -0.5])
    m1, m2, c1, c2, l1, i1, i2 = 1.7, 1.3, 0.3, 0.45, 0.9, 0.16, 0.18
    coupling = m2 * l1 * c2 * np.cos(q[1])
    d = i2 + m2 * c2**2
    expected = np.array(
        [
            [i1 + m1 * c1**2 + m2 * l1**2 + d + 2 * coupling, d + coupling],
            [d + coupling, d],
        ]
    )
    mass = crba(model, q)
    assert_allclose(mass, expected, atol=2e-15)
    gravity2 = 9.81 * m2 * c2 * np.cos(q.sum())
    gravity = np.array([gravity2 + 9.81 * (m1 * c1 + m2 * l1) * np.cos(q[0]), gravity2])
    centrifugal = (
        m2
        * l1
        * c2
        * np.sin(q[1])
        * np.array([-2 * v[0] * v[1] - v[1] ** 2, v[0] ** 2])
    )
    h = nonlinear_effects(model, q, v)
    assert_allclose(h, centrifugal + gravity + model.damping * v, atol=3e-15)
    assert_allclose(gravity_vector(model, q), gravity, atol=3e-15)

    epsilon = 1e-5
    derivative = np.stack(
        [
            (crba(model, q + epsilon * basis) - crba(model, q - epsilon * basis))
            / (2 * epsilon)
            for basis in np.eye(model.nv)
        ],
        axis=-1,
    )
    christoffel = 0.5 * (
        derivative + derivative.swapaxes(1, 2) - derivative.transpose(2, 0, 1)
    )
    coriolis = christoffel @ v
    assert_allclose(coriolis @ v, h - gravity - model.damping * v, atol=3e-11)
    skew_check = derivative @ v - 2 * coriolis
    assert_allclose(skew_check + skew_check.T, 0, atol=1e-15)


def test_tree_algorithm_identities_and_frame_bias_by_finite_difference():
    rng = np.random.default_rng(441)
    model = _double_pendulum(floating=True)
    model.gravity[:] = [0.2, 0.1, -9.7]
    model.damping[-2:] = [0.3, 0.2]
    for _ in range(5):
        v, a, tau = rng.normal(size=(3, model.nv))
        q = model.integrate(model.neutral(), rng.normal(size=model.nv), 0.7)
        mass = crba(model, q)
        assert_allclose(mass, mass.T, atol=0, rtol=0)
        assert np.linalg.eigvalsh(mass).min() > 0
        assert_allclose(rnea(model, q, v, aba(model, q, v, tau)), tau, atol=3e-14)
        assert_allclose(
            rnea(model, q, v, a), mass @ a + nonlinear_effects(model, q, v), atol=3e-14
        )
        data = forward_kinematics(model, q, v, a)
        np.testing.assert_allclose(
            frame_jacobian(model, data, "tip", "local") @ v,
            model.frames["tip"].placement.inverse().action() @ data.velocities[-1],
            atol=2e-15,
        )
        epsilon = 2e-6
        plus, minus = (model.integrate(q, v, sign * epsilon) for sign in (1, -1))
        neighbors = [forward_kinematics(model, pose) for pose in (plus, minus)]
        j_plus, j_minus = [
            frame_jacobian(model, d, "tip", "local_world_aligned") for d in neighbors
        ]
        bias = frame_classical_acceleration_bias(model, data, "tip")
        assert_allclose(bias, (j_plus - j_minus) @ v / (2 * epsilon), atol=2e-9)
        jacobian = frame_jacobian(model, data, "tip", "local_world_aligned")
        assert_allclose(
            frame_classical_acceleration(model, data, "tip"),
            jacobian @ a + bias,
            atol=5e-15,
        )
        frames = [frame_placement(model, d, "tip") for d in neighbors]
        assert_allclose(
            frame_jacobian(model, data, "tip", "local_world_aligned")[:3] @ v,
            (frames[0].p - frames[1].p) / (2 * epsilon),
            atol=3e-10,
        )
        com = center_of_mass(model, q, v)
        assert_allclose(
            com.velocity,
            (
                center_of_mass(model, plus).position
                - center_of_mass(model, minus).position
            )
            / (2 * epsilon),
            atol=3e-10,
        )
        assert_allclose(
            gravity_vector(model, q) @ v,
            (potential_energy(model, plus) - potential_energy(model, minus))
            / (2 * epsilon),
            atol=3e-9,
        )


def test_free_floating_chain_rk4_conserves_energy_and_momentum():
    model = _double_pendulum(floating=True)
    q = model.integrate(model.neutral(), [0.1, 0.3, 2.0, 0.1, 0.2, -0.3, 0.5, -0.3])
    v = np.array([0.8, 0.4, 0.2, 1.1, -0.9, 0.3, -0.5, 1.0])
    zero = np.zeros(model.nv)
    energy0 = kinetic_energy(model, q, v)
    momentum0 = centroidal_momentum(model, q, v)
    max_energy, max_momentum = 0.0, 0.0

    def acceleration(q, v):
        return aba(model, q, v, zero)

    for i in range(800):
        q, v = step(model.integrate, acceleration, q, v, dt=0.0025)
        if i % 10 == 9:
            energy = kinetic_energy(model, q, v)
            momentum = centroidal_momentum(model, q, v)
            max_energy = max(max_energy, abs(energy / energy0 - 1))
            max_momentum = max(max_momentum, np.linalg.norm(momentum - momentum0))
    assert max_energy < 1e-6
    assert max_momentum / np.linalg.norm(momentum0) < 1e-6
