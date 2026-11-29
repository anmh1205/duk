import numpy as np
from manifold_rk4 import step

from duk_core.constraints.baumgarte import forward_dynamics
from duk_core.constraints.loop import loop_terms
from duk_core.constraints.reduction import reduced_dynamics
from duk_core.robot.coordinates import ReducedCoordinates


def test_unforced_cut_joint_and_reduced_trajectories_with_gravity(duk):
    model = duk.model
    coordinates = ReducedCoordinates(duk)
    y = np.r_[[0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 1.0], np.deg2rad([99, 107]), [0.2, -0.3]]
    yd = np.array([0.3, -0.2, 0.2, 0.3, -0.7, 0.4, 0.8, -0.5, -0.4, 0.7])
    lift = coordinates.evaluate(y, yd)
    q0, v0 = lift.q, lift.T @ yd
    effort = np.zeros(duk.S.shape[1])
    dt = 0.005
    trajectories = []

    def reduced_acceleration(y, v):
        terms = reduced_dynamics(model, coordinates, y, v, duk.S)
        return np.linalg.solve(terms.mass, -terms.bias)

    for _ in range(100):
        y, yd = step(coordinates.integrate, reduced_acceleration, y, yd, dt)
        lift = coordinates.evaluate(y, yd)
        trajectories.append(lift.q)
    assert y[2] < 1.0  # The unconstrained torso is falling under gravity.

    max_drifts = []
    max_errors = []
    for gain in (0.0, 30.0):
        q, v = q0, v0
        drift, joint_error = 0.0, 0.0

        def constrained_acceleration(q, v):
            return forward_dynamics(
                model, q, v, duk.S, effort, duk.loops, alpha=gain, beta=gain
            ).acceleration

        for target in trajectories:
            q, v = step(model.integrate, constrained_acceleration, q, v, dt)
            drift = max(
                drift, np.linalg.norm(loop_terms(model, q, duk.loops).g, ord=np.inf)
            )
            joint_error = max(
                joint_error, np.linalg.norm(q[7:] - target[7:], ord=np.inf)
            )
        max_drifts.append(drift)
        max_errors.append(joint_error)

    print(
        f"Maximum loop drift (m), unstabilized/stabilized: {max_drifts[0]:.3e}/{max_drifts[1]:.3e}"
    )
    print(
        f"Maximum joint error (rad), unstabilized/stabilized: {max_errors[0]:.3e}/{max_errors[1]:.3e}"
    )
    assert max(max_drifts) < 1e-8
    assert max(max_errors) < 1e-7
