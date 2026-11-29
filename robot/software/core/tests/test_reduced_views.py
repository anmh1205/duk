from importlib.util import find_spec

import numpy as np
import pytest
from numpy.testing import assert_allclose

from duk_core.reduced.pendulum import LockedHipPendulum
from duk_core.reduced.sagittal import SagittalPlant


# Module-level importorskip aborts the whole session under ROS launch_testing,
# which imports every test module during collection.
@pytest.mark.skipif(find_spec("sympy") is None, reason="oracle requires sympy")
def test_symmetric_sagittal_terms_and_rolling_rows_against_oracle(rolling_plant):
    from oracles.planar_lagrangian import NumericPlanarBiped, build_planar_biped_model

    sagittal = SagittalPlant(rolling_plant)
    duk = rolling_plant.duk
    oracle = NumericPlanarBiped(
        build_planar_biped_model(duk.geometry), duk.parameters.planar
    )
    # Pull the independent seven-coordinate oracle back with the symmetric lift.
    projection = np.eye(5)[[0, 1, 2, 3, 3, 4, 4]]
    velocity = np.array([0.5, -0.4, 0.7, 0.45, -1.3])
    for position in (
        np.array([0.2, 0.3, 0.15, 1.4, 0.9]),
        np.array([0.1, 0.7, -0.35, 1.9, 0.6]),
    ):
        reduced = sagittal.terms(position, velocity)
        planar = oracle.evaluate(projection @ position, projection @ velocity)
        assert_allclose(
            reduced.mass,
            projection.T @ planar.mass @ projection,
            rtol=1e-11,
            atol=1e-13,
        )
        assert_allclose(
            reduced.bias, projection.T @ planar.bias, rtol=1e-11, atol=1e-13
        )
        assert_allclose(reduced.actuation, projection.T @ planar.input, atol=1e-13)
        assert_allclose(reduced.gaps, planar.gaps, atol=1e-13)
        assert_allclose(
            reduced.rolling_jacobian, planar.contact @ projection, atol=1e-13
        )
        assert_allclose(reduced.rolling_bias, planar.contact_bias, atol=1e-13)


@pytest.mark.parametrize("hip_angle", [1.5, 1.9])
def test_synthetic_wip_linearization_matches_aggregate_oracle(rolling_plant, hip_angle):
    pendulum = LockedHipPendulum(rolling_plant, hip_angle)
    a, b = pendulum.linearize()
    oracle_a, oracle_b = pendulum.aggregate.linearize()
    assert_allclose(pendulum.derivative(np.zeros(4), 0), 0, atol=1e-12)
    assert_allclose(a, oracle_a, rtol=2e-9, atol=5e-9)
    assert_allclose(b, oracle_b, rtol=2e-9, atol=5e-9)
    poles = np.linalg.eigvals(a)
    assert np.count_nonzero((poles.real > 1e-6) & (np.abs(poles.imag) < 1e-10)) == 1
    assert (
        np.linalg.matrix_rank(
            np.column_stack([np.linalg.matrix_power(a, k) @ b for k in range(4)])
        )
        == 4
    )
    print(
        f"Synthetic WIP at {hip_angle} rad: unstable pole {max(poles.real):.6g} rad/s; max A/B differences {np.max(abs(a - oracle_a)):.6g}/{np.max(abs(b - oracle_b)):.6g}"
    )
