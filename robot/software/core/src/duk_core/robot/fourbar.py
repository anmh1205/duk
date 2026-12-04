"""Canonical planar kinematics for the DUK leg mechanism.

The physical model is expressed directly in one robot frame:

- A is the only fixed point and is defined as A=(0,0).
- +Ox points right.
- +Oy points up.
- positive rotation is counter-clockwise.
- directed D->A is fixed at -30 degrees from +Ox.
- q is the directed counter-clockwise angle from A->B to D->A.

Every other point is derived from equations. No display-time mirror,
solver-to-robot rotation, or post-hoc coordinate correction is used.

B, C and O are fixed material points on one rigid wheel-carrier body. H is an
auxiliary construction point on that same body.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .geometry import (
    KinematicSingularityError,
    LegGeometry,
    Point2,
    Side,
    UnreachableConfigurationError,
    _add,
    _cross,
    _dot,
    _left_normal,
    _norm,
    _normalize_angle_rad,
    _scale,
    _side_sign,
    _signed_side,
    _sub,
    _validate_side,
)


@dataclass(frozen=True, slots=True)
class LegPose:
    """Solved DUK pose in canonical robot coordinates (metres and radians)."""

    linkage_angle_rad: float
    a: Point2
    b: Point2
    c: Point2
    d: Point2
    h: Point2
    o: Point2
    e_bc: Point2
    left_normal_bc: Point2

    def point(self, name: str) -> Point2:
        key = name.lower()
        if key not in {"a", "b", "c", "d", "h", "o"}:
            raise KeyError(f"unknown linkage point: {name}")
        return getattr(self, key)

    @property
    def bco_triangle(self) -> tuple[Point2, Point2, Point2]:
        return self.b, self.c, self.o


@dataclass(frozen=True, slots=True)
class LegJacobian:
    """d(point)/dq in canonical robot coordinates [m/rad]."""

    d_b: Point2
    d_c: Point2
    d_h: Point2
    d_o: Point2

    def point(self, name: str) -> Point2:
        key = name.lower()
        if key not in {"b", "c", "h", "o"}:
            raise KeyError(f"Jacobian is not defined for fixed point {name}")
        return getattr(self, f"d_{key}")


def solve_leg_pose(
    geometry: LegGeometry,
    linkage_angle_rad: float,
    *,
    c_side_of_bd: Side | None = None,
    tolerance_m: float = 1e-12,
) -> LegPose:
    """Solve A/B/C/D/H/O from the linkage angle q.

    q is the directed counter-clockwise angle from A->B to D->A:

        theta_AB = theta_DA - q

    The optional C-side override exists only for mathematical comparison.
    """
    if not math.isfinite(linkage_angle_rad):
        raise ValueError("linkage_angle_rad must be finite")
    if not math.isfinite(tolerance_m) or tolerance_m <= 0.0:
        raise ValueError("tolerance_m must be finite and positive")

    # Step 1 — derive the two points connected directly to A.
    # A is the only fixed coordinate. D follows from AD and its fixed directed
    # angle; B follows from AB and the current one-DOF coordinate q.
    a = (0.0, 0.0)
    d = geometry.d_point(a)
    b = geometry.b_point(linkage_angle_rad, a)

    # Step 2 — enforce the physical side of AB relative to the fixed AD link.
    # This is a topology check, not a numerical branch selector.
    ad = _sub(d, a)
    ab = _sub(b, a)
    b_side = _signed_side(ad, ab)
    expected_b_side = _side_sign(geometry.b_side_of_ad)
    if b_side != expected_b_side:
        raise UnreachableConfigurationError(
            "A->B is on the wrong side of directed A->D for the physical "
            f"topology: expected {geometry.b_side_of_ad}"
        )

    # Step 3 — solve C as the intersection of the B/BC and D/CD circles.
    # The named side of directed B->D picks the physical assembly topology.
    bd = _sub(d, b)
    distance = _norm(bd)
    min_distance = abs(geometry.cd_m - geometry.bc_m)
    max_distance = geometry.cd_m + geometry.bc_m

    if distance < min_distance - tolerance_m or distance > max_distance + tolerance_m:
        raise UnreachableConfigurationError(
            f"linkage angle has no four-bar solution: BD={distance:.6g} m, "
            f"required [{min_distance:.6g}, {max_distance:.6g}] m"
        )
    if distance <= tolerance_m:
        raise KinematicSingularityError(
            "B and D coincide; circle intersection is undefined"
        )

    ex = _scale(1.0 / distance, bd)
    ey = _left_normal(ex)
    along = (geometry.bc_m**2 - geometry.cd_m**2 + distance**2) / (2.0 * distance)
    height_sq = geometry.bc_m**2 - along**2

    squared_tolerance = tolerance_m * max(geometry.bc_m, geometry.cd_m, distance)
    if height_sq < -squared_tolerance:
        raise UnreachableConfigurationError(
            "circle intersection failed after tolerance check"
        )

    # At tangency, roundoff in the squared radius can create an artificial
    # nonzero height and hide the exact loop singularity from derivatives.
    tangent = (
        abs(distance - min_distance) <= tolerance_m
        or abs(distance - max_distance) <= tolerance_m
    )
    height = 0.0 if tangent else math.sqrt(max(0.0, height_sq))
    c_side = (
        geometry.c_side_of_bd
        if c_side_of_bd is None
        else _validate_side(
            c_side_of_bd,
            field_name="c_side_of_bd",
        )
    )
    c = _add(
        b,
        _add(
            _scale(along, ex),
            _scale(
                _side_sign(c_side) * height,
                ey,
            ),
        ),
    )

    # Step 4 — place H and O from the rigid BCO body. No additional degree
    # of freedom exists here: once B and C are known, H and O are determined.
    h, o, e_bc, left_normal_bc = geometry.bco_body.place_from_bc(
        b,
        c,
        tolerance_m=max(tolerance_m, 1e-11),
    )

    return LegPose(
        linkage_angle_rad=linkage_angle_rad,
        a=a,
        b=b,
        c=c,
        d=d,
        h=h,
        o=o,
        e_bc=e_bc,
        left_normal_bc=left_normal_bc,
    )


def leg_jacobian(
    geometry: LegGeometry,
    pose: LegPose,
    *,
    singularity_tolerance: float = 1e-10,
) -> LegJacobian:
    """Return analytic d(point)/dq in canonical robot coordinates."""
    if not math.isfinite(singularity_tolerance) or singularity_tolerance <= 0.0:
        raise ValueError("singularity_tolerance must be finite and positive")

    # B is explicit in q, so its derivative is available directly.
    theta_ab = geometry.ab_angle_rad(pose.linkage_angle_rad)

    # theta_AB = theta_DA - q, hence d(theta_AB)/dq = -1.
    d_b = (
        geometry.ab_m * math.sin(theta_ab),
        -geometry.ab_m * math.cos(theta_ab),
    )

    # C is implicit. Differentiate the two constant-length constraints
    # |C-B|=BC and |C-D|=CD, then solve the resulting 2x2 linear system.
    r_bc = _sub(pose.c, pose.b)
    r_dc = _sub(pose.c, pose.d)
    rhs = _dot(r_bc, d_b)
    determinant = _cross(r_bc, r_dc)
    scale = max(
        1e-6,
        geometry.bc_m * geometry.cd_m,
    )

    if abs(determinant) <= singularity_tolerance * scale:
        raise KinematicSingularityError("four-bar loop-constraint Jacobian is singular")

    d_c = (
        rhs * r_dc[1] / determinant,
        -rhs * r_dc[0] / determinant,
    )
    # H/O derivatives follow from the same rigid BCO body transform used for
    # their positions, which preserves BC/BO/CO at the velocity level too.
    d_h, d_o = geometry.bco_body.point_derivatives(
        d_b,
        d_c,
    )

    return LegJacobian(
        d_b=d_b,
        d_c=d_c,
        d_h=d_h,
        d_o=d_o,
    )


def sample_leg_trajectory(
    geometry: LegGeometry,
    start_linkage_angle_rad: float,
    end_linkage_angle_rad: float,
    sample_count: int,
) -> tuple[LegPose, ...]:
    """Sample a continuous q sweep, including both endpoints."""
    if sample_count < 2:
        raise ValueError("sample_count must be at least 2")
    if not math.isfinite(start_linkage_angle_rad) or not math.isfinite(
        end_linkage_angle_rad
    ):
        raise ValueError("trajectory angle bounds must be finite")

    step = (end_linkage_angle_rad - start_linkage_angle_rad) / (sample_count - 1)

    return tuple(
        solve_leg_pose(
            geometry,
            start_linkage_angle_rad + index * step,
        )
        for index in range(sample_count)
    )


def angle_derivatives(
    direction: Point2, first: Point2, second: Point2
) -> tuple[float, float]:
    """Derivatives of atan2(y, x) along one parameterized nonzero direction.

    Both derivatives use the parameter of the supplied vector derivatives,
    which may be time or the linkage coordinate in radians.
    """
    x, y = direction
    dx, dy = first
    ddx, ddy = second
    squared = x * x + y * y
    if (
        not all(math.isfinite(value) for value in (*direction, *first, *second))
        or not math.isfinite(squared)
        or squared <= 0
    ):
        raise ValueError("Angle derivatives require a finite, nonzero direction")
    cross = x * dy - y * dx
    return (
        cross / squared,
        (x * ddy - y * ddx) / squared - 2 * (x * dx + y * dy) * cross / squared**2,
    )


@dataclass(frozen=True, slots=True)
class LegSecondDerivative:
    """d²(point)/dq² in m/rad²; this is not yet a time acceleration."""

    dd_b: Point2
    dd_c: Point2
    dd_h: Point2
    dd_o: Point2

    def point(self, name: str) -> Point2:
        key = name.lower()
        if key not in {"b", "c", "h", "o"}:
            raise KeyError(f"Second derivative is not defined for fixed point {name}")
        return getattr(self, f"dd_{key}")


def leg_second_derivative(geometry: LegGeometry, pose: LegPose) -> LegSecondDerivative:
    """Differentiate both loop constraints again, using the same physical branch.

    With r=C-B and s=C-D, the linear system is
    r·C'' = r·B'' - |C'-B'|², s·C'' = -|C'|².
    Singular configurations are rejected by the first-order solver.
    """
    return _second_derivative(geometry, pose, leg_jacobian(geometry, pose))


def _second_derivative(geometry, pose, jac):
    dd_b = _scale(-1, _sub(pose.b, pose.a))
    r = _sub(pose.c, pose.b)
    s = _sub(pose.c, pose.d)
    relative_velocity = _sub(jac.d_c, jac.d_b)
    rhs_r = _dot(r, dd_b) - _dot(relative_velocity, relative_velocity)
    rhs_s = -_dot(jac.d_c, jac.d_c)
    determinant = _cross(r, s)
    dd_c = (
        (rhs_r * s[1] - r[1] * rhs_s) / determinant,
        (r[0] * rhs_s - rhs_r * s[0]) / determinant,
    )
    # H/O are affine in B/C and their rotated difference, at every order.
    dd_h, dd_o = geometry.bco_body.point_derivatives(dd_b, dd_c)
    return LegSecondDerivative(dd_b, dd_c, dd_h, dd_o)


def point_acceleration(
    geometry: LegGeometry,
    pose: LegPose,
    point: str,
    q_dot_rad_s: float,
    q_ddot_rad_s2: float,
) -> Point2:
    """Return p_ddot = J(q) q_ddot + p''(q) q_dot², in m/s²."""
    if not all(math.isfinite(v) for v in (q_dot_rad_s, q_ddot_rad_s2)):
        raise ValueError("q velocity and acceleration must be finite")
    first = leg_jacobian(geometry, pose).point(point)
    second = leg_second_derivative(geometry, pose).point(point)
    return _add(_scale(q_ddot_rad_s2, first), _scale(q_dot_rad_s**2, second))


def inverse_wheel_position(
    geometry: LegGeometry,
    target_m: Point2,
    *,
    tolerance_m: float = 1e-9,
) -> tuple[LegPose, ...]:
    """Return all nonsingular physical-branch poses reaching O=(x,y) in metres.

    One DOF cannot reach arbitrary independent x/y targets. B must lie on
    circles (A, AB) and (O, BO); each candidate is checked against the existing
    forward solver, including the rigid carrier orientation and topology.
    Results use principal q angles in [-pi, pi), sorted in increasing order.
    """
    if len(target_m) != 2 or not all(math.isfinite(v) for v in target_m):
        raise ValueError("target_m must contain two finite coordinates")
    if not math.isfinite(tolerance_m) or tolerance_m <= 0:
        raise ValueError("tolerance_m must be finite and positive")
    distance = _norm(target_m)
    ab, bo = geometry.ab_m, geometry.bo_m
    if distance <= tolerance_m:
        if abs(ab - bo) <= tolerance_m:
            raise KinematicSingularityError("Inverse B circles are concentric")
        raise UnreachableConfigurationError("Wheel target cannot be reached")
    if distance < abs(ab - bo) - tolerance_m or distance > ab + bo + tolerance_m:
        raise UnreachableConfigurationError(
            "Wheel target lies outside inverse B circles"
        )
    along = (ab**2 - bo**2 + distance**2) / (2 * distance)
    height_sq = ab**2 - along**2
    # Squared-length roundoff is compared in m², not directly against m.
    if height_sq < -tolerance_m * max(ab, bo, distance):
        raise UnreachableConfigurationError("Inverse B circles do not intersect")
    axis = _scale(1 / distance, target_m)
    normal = _left_normal(axis)
    found = []
    singular = None
    for sign in (-1, 1):
        b = _add(
            _scale(along, axis), _scale(sign * math.sqrt(max(0, height_sq)), normal)
        )
        q = _normalize_angle_rad(geometry.da_angle_rad - math.atan2(b[1], b[0]))
        try:
            pose = solve_leg_pose(geometry, q)
        except (UnreachableConfigurationError, KinematicSingularityError):
            continue
        if _norm(_sub(pose.o, target_m)) > tolerance_m or any(
            _norm(_sub(pose.b, other.b)) <= tolerance_m for other in found
        ):
            continue
        try:
            leg_jacobian(geometry, pose)
        except KinematicSingularityError as exc:
            singular = exc
            continue
        found.append(pose)
    if not found:
        if singular is not None:
            raise singular
        raise UnreachableConfigurationError(
            "No physical-branch pose reaches the wheel target"
        )
    return tuple(sorted(found, key=lambda pose: pose.linkage_angle_rad))


@dataclass(frozen=True, slots=True)
class AngleKinematics:
    """A canonical CCW link orientation and its first two derivatives in q."""

    angle: float
    first: float
    second: float


def passive_angle_kinematics(
    geometry: LegGeometry, pose: LegPose
) -> tuple[AngleKinematics, AngleKinematics]:
    """Return continuous canonical B→C and D→C angles on the assembly branch."""
    first = leg_jacobian(geometry, pose)
    second = _second_derivative(geometry, pose, first)
    bc = _sub(pose.c, pose.b)
    dc = _sub(pose.c, pose.d)
    ad = _sub(pose.d, pose.a)
    bd = _sub(pose.d, pose.b)
    theta_bd = geometry.ad_angle_rad + math.atan2(_cross(ad, bd), _dot(ad, bd))
    carrier = AngleKinematics(
        theta_bd + math.atan2(_cross(bd, bc), _dot(bd, bc)),
        *angle_derivatives(
            bc, _sub(first.d_c, first.d_b), _sub(second.dd_c, second.dd_b)
        ),
    )
    rocker = AngleKinematics(
        theta_bd + math.atan2(_cross(bd, dc), _dot(bd, dc)),
        *angle_derivatives(dc, first.d_c, second.dd_c),
    )
    return carrier, rocker
