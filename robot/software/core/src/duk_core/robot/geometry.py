"""Load DUK leg dimensions and topology from the physical geometry file."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

Point2 = tuple[float, float]
Side = Literal["left", "right"]

LEG_GEOMETRY_SCHEMA_VERSION = 4
ROBOT_FRAME_CONVENTION = {
    "origin": "A",
    "x_axis": "+Ox points right",
    "y_axis": "+Oy points up",
    "positive_rotation": "counter_clockwise",
    "reference_vector": "DA",
}


class LinkageError(ValueError):
    """Base class for DUK linkage geometry errors."""


class UnreachableConfigurationError(LinkageError):
    """Raised when the requested four-bar pose is unreachable."""


class KinematicSingularityError(LinkageError):
    """Raised when the loop-constraint Jacobian is singular."""


def _add(a: Point2, b: Point2) -> Point2:
    return a[0] + b[0], a[1] + b[1]


def _sub(a: Point2, b: Point2) -> Point2:
    return a[0] - b[0], a[1] - b[1]


def _scale(k: float, p: Point2) -> Point2:
    return k * p[0], k * p[1]


def _dot(a: Point2, b: Point2) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _cross(a: Point2, b: Point2) -> float:
    return a[0] * b[1] - a[1] * b[0]


def _norm(p: Point2) -> float:
    return math.hypot(p[0], p[1])


def _left_normal(unit_vector: Point2) -> Point2:
    return -unit_vector[1], unit_vector[0]


def _normalize_angle_rad(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def _validate_side(side: str, *, field_name: str) -> Side:
    if side not in ("left", "right"):
        raise ValueError(f"{field_name} must be 'left' or 'right'; got {side!r}")
    return side


def _side_sign(side: Side) -> int:
    return 1 if side == "left" else -1


def _signed_side(
    reference_vector: Point2,
    test_vector: Point2,
    *,
    tolerance: float = 1e-18,
) -> int:
    value = _cross(reference_vector, test_vector)
    if abs(value) <= tolerance:
        return 0
    return 1 if value > 0.0 else -1


@dataclass(frozen=True, slots=True)
class BCORigidBodyGeometry:
    """Invariant geometry of the rigid B-C-O wheel carrier in metres."""

    bc_m: float
    bh_m: float
    oh_m: float
    o_side_of_bc: Side

    def __post_init__(self) -> None:
        if not all(
            math.isfinite(v) and v > 0.0 for v in (self.bc_m, self.bh_m, self.oh_m)
        ):
            raise ValueError("BC, BH and OH must be finite and positive")
        _validate_side(
            self.o_side_of_bc,
            field_name="o_side_of_bc",
        )

    @property
    def bo_m(self) -> float:
        return math.hypot(self.bh_m, self.oh_m)

    @property
    def co_m(self) -> float:
        return math.hypot(
            self.bh_m + self.bc_m,
            self.oh_m,
        )

    @property
    def signed_double_area_m2(self) -> float:
        return self.bc_m * _side_sign(self.o_side_of_bc) * self.oh_m

    def place_from_bc(
        self,
        b: Point2,
        c: Point2,
        *,
        tolerance_m: float = 1e-11,
    ) -> tuple[Point2, Point2, Point2, Point2]:
        """Derive H and O from the current rigid-body B->C basis."""
        bc_vector = _sub(c, b)
        bc_length = _norm(bc_vector)
        if not math.isclose(
            bc_length,
            self.bc_m,
            rel_tol=0.0,
            abs_tol=tolerance_m,
        ):
            raise LinkageError(
                "B-C distance violates rigid BCO geometry: "
                f"{bc_length:.9g} m != {self.bc_m:.9g} m"
            )

        e_bc = _scale(1.0 / self.bc_m, bc_vector)
        left_normal_bc = _left_normal(e_bc)

        h = _sub(
            b,
            _scale(self.bh_m, e_bc),
        )
        o = _add(
            h,
            _scale(
                _side_sign(self.o_side_of_bc) * self.oh_m,
                left_normal_bc,
            ),
        )
        return h, o, e_bc, left_normal_bc

    def point_derivatives(
        self,
        d_b: Point2,
        d_c: Point2,
    ) -> tuple[Point2, Point2]:
        """Derive dH/dq and dO/dq from rigid-body kinematics."""
        d_e_bc = _scale(
            1.0 / self.bc_m,
            _sub(d_c, d_b),
        )
        d_left_normal = _left_normal(d_e_bc)

        d_h = _sub(
            d_b,
            _scale(self.bh_m, d_e_bc),
        )
        d_o = _add(
            d_h,
            _scale(
                _side_sign(self.o_side_of_bc) * self.oh_m,
                d_left_normal,
            ),
        )
        return d_h, d_o


@dataclass(frozen=True, slots=True)
class LegGeometry:
    """Immutable DUK geometry in metres and radians, with assembly topology."""

    ab_m: float
    cd_m: float
    ad_m: float
    bco_body: BCORigidBodyGeometry
    wheel_radius_m: float
    da_angle_rad: float
    b_side_of_ad: Side
    c_side_of_bd: Side

    def __post_init__(self) -> None:
        if not all(
            math.isfinite(v) and v > 0.0
            for v in (
                self.ab_m,
                self.cd_m,
                self.ad_m,
                self.wheel_radius_m,
            )
        ):
            raise ValueError(
                "link lengths and wheel radius must be finite and positive"
            )
        if not math.isfinite(self.da_angle_rad):
            raise ValueError("da_angle_rad must be finite")
        _validate_side(
            self.b_side_of_ad,
            field_name="b_side_of_ad",
        )
        _validate_side(
            self.c_side_of_bd,
            field_name="c_side_of_bd",
        )

    @property
    def bc_m(self) -> float:
        return self.bco_body.bc_m

    @property
    def bh_m(self) -> float:
        return self.bco_body.bh_m

    @property
    def oh_m(self) -> float:
        return self.bco_body.oh_m

    @property
    def bo_m(self) -> float:
        return self.bco_body.bo_m

    @property
    def co_m(self) -> float:
        return self.bco_body.co_m

    @property
    def wheel_diameter_m(self) -> float:
        return 2.0 * self.wheel_radius_m

    @property
    def ad_angle_rad(self) -> float:
        """Directed A->D angle derived from the configured D->A angle."""
        return _normalize_angle_rad(self.da_angle_rad + math.pi)

    def d_point(self, a: Point2 = (0.0, 0.0)) -> Point2:
        """Derive D from A, AD and the A->D direction."""
        return _add(
            a,
            (
                self.ad_m * math.cos(self.ad_angle_rad),
                self.ad_m * math.sin(self.ad_angle_rad),
            ),
        )

    def ab_angle_rad(self, linkage_angle_rad: float) -> float:
        """Derive absolute A->B direction from q=directed angle AB->DA."""
        return _normalize_angle_rad(self.da_angle_rad - linkage_angle_rad)

    def b_point(
        self,
        linkage_angle_rad: float,
        a: Point2 = (0.0, 0.0),
    ) -> Point2:
        """Derive B from A, AB and the current linkage angle q."""
        theta_ab = self.ab_angle_rad(linkage_angle_rad)
        return _add(
            a,
            (
                self.ab_m * math.cos(theta_ab),
                self.ab_m * math.sin(theta_ab),
            ),
        )

    def geometric_linkage_angle_limits_rad(
        self,
    ) -> tuple[float, float]:
        """Return the geometric q limits for q=directed angle AB->DA.

        For q in [0, pi], the B-D distance is

            BD^2 = AB^2 + AD^2 + 2*AB*AD*cos(q)

        because A->D is opposite D->A. The right-side branch uses negative
        angles. Endpoints delimit geometry and may be singular or collinear.
        """
        bd_lower = max(
            abs(self.cd_m - self.bc_m),
            abs(self.ab_m - self.ad_m),
        )
        bd_upper = min(
            self.cd_m + self.bc_m,
            self.ab_m + self.ad_m,
        )
        if bd_lower > bd_upper:
            raise UnreachableConfigurationError(
                "link lengths admit no four-bar assembly"
            )

        denominator = 2.0 * self.ab_m * self.ad_m

        def q_for_bd(distance: float) -> float:
            cosine = (distance**2 - self.ab_m**2 - self.ad_m**2) / denominator
            cosine = max(-1.0, min(1.0, cosine))
            return math.acos(cosine)

        q_at_upper_bd = q_for_bd(bd_upper)
        q_at_lower_bd = q_for_bd(bd_lower)
        if self.b_side_of_ad == "right":
            return -q_at_lower_bd, -q_at_upper_bd
        return q_at_upper_bd, q_at_lower_bd


def geometry_from_mapping(
    data: Mapping[str, Any],
) -> LegGeometry:
    """Validate and convert the physical geometry mapping."""
    schema_version = data.get("schema_version")
    if schema_version != LEG_GEOMETRY_SCHEMA_VERSION:
        raise ValueError(
            "unsupported leg geometry schema_version: "
            f"{schema_version!r}; expected {LEG_GEOMETRY_SCHEMA_VERSION}"
        )

    units = data.get("units", {})
    if units.get("length") != "mm" or units.get("angle") != "deg":
        raise ValueError("leg geometry requires length='mm' and angle='deg'")

    links = data["links_mm"]
    bco = data["bco_rigid_body"]
    wheel = data["wheel_mm"]
    robot_frame = data["robot_frame"]
    four_bar = data["four_bar_assembly"]

    for key, expected in ROBOT_FRAME_CONVENTION.items():
        if robot_frame.get(key) != expected:
            raise ValueError(
                f"robot_frame.{key} must be {expected!r}; got {robot_frame.get(key)!r}"
            )

    radius = float(wheel["radius"])
    diameter = float(wheel["diameter"])
    if not math.isclose(
        diameter,
        2.0 * radius,
        rel_tol=0.0,
        abs_tol=1e-9,
    ):
        raise ValueError("wheel diameter must equal two times wheel radius")

    return LegGeometry(
        ab_m=float(links["AB"]) / 1000,
        cd_m=float(links["CD"]) / 1000,
        ad_m=float(links["AD"]) / 1000,
        bco_body=BCORigidBodyGeometry(
            bc_m=float(bco["BC_mm"]) / 1000,
            bh_m=float(bco["BH_mm"]) / 1000,
            oh_m=float(bco["OH_mm"]) / 1000,
            o_side_of_bc=_validate_side(
                str(bco["o_side_of_directed_bc"]),
                field_name="o_side_of_directed_bc",
            ),
        ),
        wheel_radius_m=radius / 1000,
        da_angle_rad=math.radians(float(robot_frame["da_angle_deg"])),
        b_side_of_ad=_validate_side(
            str(four_bar["b_side_of_directed_ad"]),
            field_name="b_side_of_directed_ad",
        ),
        c_side_of_bd=_validate_side(
            str(four_bar["c_side_of_directed_bd"]),
            field_name="c_side_of_directed_bd",
        ),
    )


def load_leg_geometry_json(
    path: str | Path,
) -> LegGeometry:
    """Load DUK leg geometry from a JSON physical-configuration file."""
    config_path = Path(path)
    with config_path.open("r", encoding="utf-8") as stream:
        data = json.load(stream)
    return geometry_from_mapping(data)
