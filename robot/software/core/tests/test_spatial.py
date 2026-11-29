import numpy as np
import pytest
from numpy.testing import assert_allclose

from duk_core.spatial import se3, so3
from duk_core.spatial.inertia import SpatialInertia
from duk_core.spatial.motion import crf, crm


@pytest.mark.parametrize("angle", [0, 1e-13, 7e-5, 0.9, np.pi - 1e-9, np.pi])
def test_exponential_round_trips_and_jacobians(angle):
    axis = np.array([-2.0, 1.0, 0.1])
    phi = angle * axis / np.linalg.norm(axis)
    rotation = so3.exp(phi)
    assert_allclose(so3.exp(so3.log(rotation)), rotation, atol=3e-15, rtol=0)
    if angle < np.pi:
        assert_allclose(so3.log(rotation), phi, atol=3e-15, rtol=0)
    tangent = np.r_[[0.6, -0.2, 1.1], phi]
    pose = se3.exp(tangent)
    rebuilt = se3.exp(se3.log(pose))
    assert_allclose(rebuilt.R, pose.R, atol=3e-15, rtol=0)
    assert_allclose(rebuilt.p, pose.p, atol=3e-15, rtol=0)
    assert_allclose(
        so3.left_jacobian(phi) @ so3.left_jacobian_inverse(phi), np.eye(3), atol=1e-14
    )
    assert_allclose(
        so3.right_jacobian(phi) @ so3.right_jacobian_inverse(phi), np.eye(3), atol=1e-14
    )

    delta = np.array([0.3, 0.4, -0.1])
    plus, minus = (so3.exp(phi + sign * 1e-6 * delta) for sign in (1, -1))
    measured = (plus - minus) / 2e-6
    assert_allclose(
        so3.unskew(rotation.T @ measured),
        so3.right_jacobian(phi) @ delta,
        atol=2e-10,
        rtol=0,
    )
    assert_allclose(
        so3.unskew(measured @ rotation.T),
        so3.left_jacobian(phi) @ delta,
        atol=2e-10,
        rtol=0,
    )


def test_motion_force_and_inertia_transform_consistency():
    v = np.array([1.0, 2.0, 3.0, -1.0, 0.9, 0.1])
    w = np.array([0.2, -0.3, 1.0, 0.2, 0.3, -0.1])
    assert_allclose(crf(v), -crm(v).T, atol=0)
    assert_allclose(crm(v) @ w, -crm(w) @ v, atol=1e-15)
    transform = se3.exp(v / 3)
    x = transform.action()
    dual = transform.dual_action()
    assert_allclose(x.T @ dual, np.eye(6), atol=1e-15)
    assert_allclose(x @ crm(v) @ w, crm(x @ v) @ (x @ w), atol=2e-15)
    inertia = SpatialInertia(4.2, [0.2, 0.4, 0.3], np.diag([0.4, 0.5, 0.7]))
    moved = inertia.transform(transform)
    assert_allclose(moved.matrix() @ x, dual @ inertia.matrix(), atol=2e-15)
    assert_allclose(
        (inertia + moved).matrix(), inertia.matrix() + moved.matrix(), atol=2e-15
    )
    assert_allclose(transform.inverse().act(transform.act([1, 2, 3])), [1, 2, 3])


@pytest.mark.parametrize(
    "mass,moments", [(0, [1, 1, 1]), (1, [0, 1, 1]), (1, [1, 1, 3])]
)
def test_nonphysical_inertia_rejected(mass, moments):
    with pytest.raises(ValueError):
        SpatialInertia(mass, np.zeros(3), np.diag(moments))
