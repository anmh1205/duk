import numpy as np
import pytest
from numpy.testing import assert_allclose

from duk_core.contact.wheel import wheel_contact
from duk_core.multibody.algorithms import forward_kinematics
from duk_core.robot.coordinates import ReducedCoordinates


def test_disk_support_gap_frame_and_bias_for_tilted_moving_wheel(duk):
    rng = np.random.default_rng(78)
    coordinates = ReducedCoordinates(duk)
    y = coordinates.integrate(
        np.r_[[0.3, -0.1, 1.1, 0, 0, 0, 1], np.deg2rad([90, 110]), [0.7, 0.4]],
        [0, 0, 0, 0.6, -0.2, 0.4, 0, 0, 0, 0],
    )
    model = duk.model
    q = coordinates.phi(y)
    v = rng.normal(size=model.nv)
    data = forward_kinematics(model, q, v)
    epsilon = 1e-6
    neighbors = [
        forward_kinematics(model, model.integrate(q, v, sign * epsilon), v)
        for sign in (1, -1)
    ]
    for wheel in duk.wheels:
        z0 = 0.22
        result = wheel_contact(model, data, wheel, z0)
        pose = data.world_transforms[wheel.body]
        axle = pose.R @ wheel.axle_axis
        offset = result.point - pose.p
        assert_allclose(np.linalg.norm(offset), wheel.radius, atol=1e-15)
        assert_allclose(axle @ offset, 0, atol=1e-15)
        assert_allclose(
            offset[2], -wheel.radius * np.sqrt(1 - axle[2] ** 2), atol=1e-15
        )
        assert result.gap == pytest.approx(result.point[2] - z0)
        assert_allclose(result.frame.p, result.point)
        assert_allclose(result.frame.R[:, 2], [0, 0, 1])
        assert_allclose(result.frame.R.T @ result.frame.R, np.eye(3), atol=1e-15)
        assert np.linalg.det(result.frame.R) == pytest.approx(1)
        assert result.frame.R[:, 0] @ np.cross([0, 0, 1], axle) > 0
        plus, minus = (wheel_contact(model, fk, wheel, z0) for fk in neighbors)
        assert_allclose(
            result.bias,
            (plus.jacobian - minus.jacobian) @ v / (2 * epsilon),
            atol=2e-10,
        )
        assert_allclose(
            result.jacobian[2] @ v, (plus.gap - minus.gap) / (2 * epsilon), atol=2e-10
        )


def test_vertical_axle_disk_support_undefined(duk):
    q = ReducedCoordinates(duk).phi(
        [0.0, 0.0, 0.0, np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5), 1.6, 1.7, 0.0, 0.0]
    )
    fk = forward_kinematics(duk.model, q)
    with pytest.raises(ValueError, match="vertical wheel axle"):
        wheel_contact(duk.model, fk, duk.wheels[0])
