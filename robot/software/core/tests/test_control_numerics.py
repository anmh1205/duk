"""Independent checks of generic control numerics."""

import numpy as np
import pytest

from duk_core.control import lqr
from duk_core.control.lqr import (
    bryson_weights,
    discrete_lqr,
    finite_horizon_lqr,
    linearize,
    zoh,
)


def quadratic_minimizer(stages, q, r, terminal, initial):
    """Recover the full quadratic from its values, without a Riccati recursion."""
    count, inputs = len(stages), stages[0][1].shape[1]

    def cost(commands):
        state, value = initial.copy(), 0.0
        for (a, b), effort in zip(stages, commands.reshape(count, inputs)):
            value += state @ q @ state + effort @ r @ effort
            state = a @ state + b @ effort
        return value + state @ terminal @ state

    basis = np.eye(count * inputs)
    zero = cost(np.zeros(count * inputs))
    positive = np.array([cost(unit) for unit in basis])
    negative = np.array([cost(-unit) for unit in basis])
    gradient = (positive - negative) / 2
    hessian = np.empty((count * inputs, count * inputs))
    for i, unit_i in enumerate(basis):
        for j, unit_j in enumerate(basis):
            hessian[i, j] = cost(unit_i + unit_j) - positive[i] - positive[j] + zero
    np.fill_diagonal(hessian, positive + negative - 2 * zero)
    return np.linalg.solve(hessian, -gradient).reshape(count, inputs)


def test_time_varying_multi_input_lqr_matches_the_full_quadratic_minimum():
    stages = [
        (np.array([[1.0, 0.1], [0.0, 0.95]]), np.array([[0.1, 0.0], [0.1, 0.2]])),
        (np.array([[0.9, 0.2], [0.0, 1.1]]), np.array([[0.2, 0.1], [0.0, 0.1]])),
        (np.array([[1.0, 0.3], [-0.1, 0.8]]), np.array([[0.1, 0.0], [0.0, 0.3]])),
    ]
    q, r, terminal = np.diag([2.0, 0.5]), np.diag([0.3, 0.7]), np.diag([3.0, 1.0])
    initial = np.array([0.2, -0.1])
    expected = quadratic_minimizer(stages, q, r, terminal, initial)
    state, commands = initial.copy(), []
    for (a, b), gain in zip(stages, finite_horizon_lqr(stages, q, r, terminal)):
        command = -gain @ state
        commands.append(command)
        state = a @ state + b @ command
    np.testing.assert_allclose(commands, expected, atol=1e-12, rtol=0)


def test_zero_state_cost_on_a_stable_plant_has_a_finite_zero_residual():
    with np.errstate(divide="raise", invalid="raise"):
        design = discrete_lqr([[-1.0]], [[1.0]], [[0.0]], [[1.0]], 0.1)
    assert design.riccati_residual == 0.0
    assert design.gain[0, 0] == 0.0
    assert design.spectral_radius == pytest.approx(np.exp(-0.1))


def test_zero_order_hold_matches_a_double_integrator_with_two_inputs():
    dt = 0.2
    a, b = zoh([[0.0, 1.0], [0.0, 0.0]], np.eye(2), dt)
    np.testing.assert_allclose(a, [[1.0, dt], [0.0, 1.0]])
    np.testing.assert_allclose(b, [[dt, dt**2 / 2], [0.0, dt]])


def test_discrete_lqr_stabilizes_plant_with_an_uncontrollable_stable_mode():
    design = discrete_lqr(np.diag([1.0, -1.0]), [[1.0], [0.0]], np.eye(2), [[1.0]], 0.1)
    closed_loop = design.a - design.b @ design.gain
    assert design.spectral_radius == pytest.approx(
        max(abs(np.linalg.eigvals(closed_loop)))
    )
    assert design.spectral_radius < 1
    assert design.riccati_residual < 1e-12


@pytest.mark.parametrize("rate", [0.0, 1.0])
def test_discrete_lqr_rejects_uncontrollable_marginal_or_unstable_modes(rate):
    with pytest.raises(ValueError, match="not stabilizable.*uncontrollable mode"):
        discrete_lqr(np.diag([-1.0, rate]), [[1.0], [0.0]], np.eye(2), [[1.0]], 0.1)


def test_discrete_lqr_checks_complex_unstable_modes():
    a = [[-1.0, 0.0, 0.0], [0.0, 0.2, -1.0], [0.0, 1.0, 0.2]]
    with pytest.raises(ValueError, match="not stabilizable"):
        discrete_lqr(a, [[1.0], [0.0], [0.0]], np.eye(3), [[1.0]], 0.1)


@pytest.mark.parametrize("rate", [0.0, 1.0])
def test_discrete_lqr_rejects_a_non_stabilizing_riccati_solution(monkeypatch, rate):
    # Force zero gain on a controllable plant to exercise the independent check.
    monkeypatch.setattr(lqr, "solve_discrete_are", lambda *_: np.zeros((1, 1)))
    with pytest.raises(
        ValueError, match="closed-loop spectral radius must be less than 1"
    ):
        discrete_lqr([[rate]], [[1.0]], [[1.0]], [[1.0]], 0.1)


@pytest.mark.parametrize(
    "q,r,terminal",
    [
        (-np.eye(2), np.eye(1), np.eye(2)),
        (np.eye(2), -np.eye(1), np.eye(2)),
        (np.eye(2), np.zeros((1, 1)), np.eye(2)),
        (np.array([[1.0, 1.0], [0.0, 1.0]]), np.eye(1), np.eye(2)),
        (np.eye(2), np.eye(1), -np.eye(2)),
        (np.eye(3), np.eye(1), np.eye(2)),
        (np.eye(2), np.eye(2), np.eye(2)),
    ],
)
def test_invalid_costs_are_rejected_by_finite_horizon_lqr(q, r, terminal):
    with pytest.raises(ValueError):
        finite_horizon_lqr([(np.eye(2), np.ones((2, 1)))], q, r, terminal)


@pytest.mark.parametrize("scales", [[], [[1.0, 1.0]], [1e-250], [1e250]])
def test_bryson_scales_must_form_representable_nonempty_diagonal_costs(scales):
    with pytest.raises(ValueError):
        bryson_weights(scales, 1.0)


def test_bryson_scales_match_unit_normalized_costs():
    scales = np.array([0.2, 3.0])
    q, r = bryson_weights(scales, 0.5)
    np.testing.assert_allclose(np.diag(scales) @ q @ np.diag(scales), np.eye(2))
    assert r[0, 0] * 0.5**2 == pytest.approx(1.0)


def test_linearization_accepts_array_like_outputs_and_matches_an_affine_map():
    a = np.array([[2.0, -1.0], [0.5, 3.0], [1.0, 0.0]])
    b = np.array([0.5, -2.0, 1.0])
    actual_a, actual_b = linearize(lambda x, u: list(a @ x + b * u), [0.2, -0.1], 0.3)
    np.testing.assert_allclose(actual_a, a, atol=1e-10, rtol=0)
    np.testing.assert_allclose(actual_b[:, 0], b, atol=1e-10, rtol=0)


def test_linearization_preserves_evaluations_from_a_reused_output_buffer():
    a = np.array([[2.0, -1.0], [0.5, 3.0]])
    b = np.array([0.5, -2.0])
    buffer = np.zeros(2)

    def evaluate(x, u):
        buffer[:] = a @ x + b * u
        return buffer

    actual_a, actual_b = linearize(evaluate, [0.2, -0.1], 0.3)
    np.testing.assert_allclose(actual_a, a, atol=1e-10, rtol=0)
    np.testing.assert_allclose(actual_b[:, 0], b, atol=1e-10, rtol=0)


@pytest.mark.parametrize("step", [0.0, -1.0, np.nan, np.inf])
def test_linearization_requires_a_positive_finite_difference_step(step):
    with pytest.raises(ValueError, match="positive step"):
        linearize(lambda x, _: x, np.ones(2), 0.0, step=step)
