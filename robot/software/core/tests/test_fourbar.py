import math
from dataclasses import replace

import numpy as np
import pytest
from numpy.testing import assert_allclose

from duk_core.robot.fourbar import (
    inverse_wheel_position,
    leg_jacobian,
    leg_second_derivative,
    passive_angle_kinematics,
    point_acceleration,
    solve_leg_pose,
)
from duk_core.robot.geometry import (
    KinematicSingularityError,
    UnreachableConfigurationError,
)


def _side(direction, offset):
    return np.linalg.det([direction, offset])


def test_closure_rigid_carrier_and_branch(geometry):
    lower, upper = geometry.geometric_linkage_angle_limits_rad()
    for q in np.linspace(lower + 0.02, upper - 0.02, 21):
        pose = solve_leg_pose(geometry, q)
        np.testing.assert_array_equal(pose.a, [0, 0])
        for first, second, length in (
            ("A", "B", geometry.ab_m),
            ("A", "D", geometry.ad_m),
            ("B", "C", geometry.bc_m),
            ("D", "C", geometry.cd_m),
            ("B", "O", geometry.bo_m),
            ("C", "O", geometry.co_m),
            ("B", "H", geometry.bh_m),
            ("H", "O", geometry.oh_m),
        ):
            assert math.dist(pose.point(first), pose.point(second)) == pytest.approx(
                length, abs=3e-16
            )
        alternate = solve_leg_pose(geometry, q, c_side_of_bd="right")
        bd = np.subtract(pose.d, pose.b)
        assert _side(pose.d, pose.b) > 0
        assert _side(bd, np.subtract(pose.c, pose.b)) > 0
        assert _side(bd, np.subtract(alternate.c, pose.b)) < 0
        assert _side(pose.e_bc, np.subtract(pose.o, pose.h)) > 0
        with pytest.raises(UnreachableConfigurationError):
            solve_leg_pose(geometry, -q)


@pytest.mark.parametrize("q_deg", [75, 85, 95, 115])
def test_point_and_angle_derivatives(geometry, q_deg):
    q, epsilon = math.radians(q_deg), 1e-5
    pose = solve_leg_pose(geometry, q)
    first = leg_jacobian(geometry, pose)
    second = leg_second_derivative(geometry, pose)
    neighbors = [solve_leg_pose(geometry, q + sign * epsilon) for sign in (1, -1)]
    left, right = [leg_jacobian(geometry, p) for p in neighbors]
    rate, acceleration = 0.4, -0.3
    for point in "BCHO":
        speed_fd = np.subtract(*[p.point(point) for p in neighbors]) / (2 * epsilon)
        accel_fd = np.subtract(left.point(point), right.point(point)) / (2 * epsilon)
        assert_allclose(first.point(point), speed_fd, atol=2e-9, rtol=1e-8)
        assert_allclose(second.point(point), accel_fd, atol=2e-8, rtol=2e-7)
        assert_allclose(
            point_acceleration(geometry, pose, point, rate, acceleration),
            rate**2 * accel_fd + acceleration * speed_fd,
            atol=1e-8,
        )
    center, plus, minus = [
        passive_angle_kinematics(geometry, p) for p in (pose, *neighbors)
    ]
    for current, following, previous in zip(center, plus, minus):
        assert_allclose(
            current.first,
            (following.angle - previous.angle) / (2 * epsilon),
            atol=2e-8,
            rtol=1e-7,
        )
        assert_allclose(
            current.second,
            (following.first - previous.first) / (2 * epsilon),
            atol=2e-7,
            rtol=1e-6,
        )


def test_inverse_round_trips_and_rejects_unreachable_targets(geometry):
    lower, upper = geometry.geometric_linkage_angle_limits_rad()
    for q in np.linspace(lower + 0.1, upper - 0.1, 21):
        pose = solve_leg_pose(geometry, q)
        candidates = inverse_wheel_position(geometry, pose.o)
        assert any(
            abs(candidate.linkage_angle_rad - q) < 1e-8 for candidate in candidates
        )
        for candidate in candidates:
            assert_allclose(candidate.o, pose.o, atol=1e-9, rtol=0)
    for target in ((1.0, 1.0), (0, 0), (0.01, 0.01)):
        with pytest.raises(UnreachableConfigurationError):
            inverse_wheel_position(geometry, target)


@pytest.mark.parametrize("bound", [0, 1])
def test_tangent_pose_is_rejected_by_derivatives_and_inverse(geometry, bound):
    q = geometry.geometric_linkage_angle_limits_rad()[bound]
    pose = solve_leg_pose(geometry, q)
    with pytest.raises(KinematicSingularityError):
        leg_jacobian(geometry, pose)
    with pytest.raises(KinematicSingularityError):
        leg_second_derivative(geometry, pose)
    with pytest.raises(KinematicSingularityError):
        inverse_wheel_position(geometry, pose.o)


def test_right_side_limits_report_negative_physical_interval(geometry):
    left_lower, left_upper = geometry.geometric_linkage_angle_limits_rad()
    right = replace(geometry, b_side_of_ad="right")
    lower, upper = right.geometric_linkage_angle_limits_rad()
    assert (lower, upper) == (-left_upper, -left_lower)
    for q in (lower + 0.01, (lower + upper) / 2, upper - 0.01):
        pose = solve_leg_pose(right, q)
        assert _side(pose.d, pose.b) < 0
    for q in (lower - 0.01, upper + 0.01, -0.5 * (lower + upper)):
        with pytest.raises(UnreachableConfigurationError):
            solve_leg_pose(right, q)
