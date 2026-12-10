"""Score two sampled R42 cut hinges, independently of the generating engine.

Inputs are rigid world-from-link poses in metres and quaternion XYZW order.
Body-local anchors and axes come from the selected model, not from its observed
trajectory. The scores check the supplied samples, not the origin or validity
of those samples, actuator tracking, general joint mobility, or an entire
continuous trajectory. A sampling rate sufficient to resolve the motion is
required (in particular, less than half a turn between samples).
"""

from collections.abc import Mapping
from dataclasses import dataclass
from math import atan2, hypot, isfinite, pi
from numbers import Real

import numpy as np
from scipy.spatial.transform import Rotation

SIDES = ("left", "right")


def _field(record, key):
    if not isinstance(record, Mapping) or key not in record:
        raise ValueError(f"missing field {key!r}")
    return record[key]


def _number(value, name):
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, Real):
        raise ValueError(f"{name} must be a finite number")
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} must fit in a finite float") from exc
    if not isfinite(value):
        raise ValueError(f"{name} must be finite")
    return value


def _vec(value, n, name):
    raw = np.asarray(value, dtype=object)
    if raw.shape != (n,):
        raise ValueError(f"{name} must be a length-{n} vector")
    return np.array([_number(v, name) for v in raw])


def _axis(value):
    v = _vec(value, 3, "axis")
    # Direction is scale-free. Scaling first avoids underflow in the norm
    # of subnormal inputs and overflow for finite near-maximum components.
    scale = max(abs(v))
    if scale == 0:
        raise ValueError("axis must have finite nonzero length")
    v = v / scale
    return v / hypot(*v)


def _pose(poses, body):
    record = _field(poses, body)
    p = _vec(_field(record, "xyz_m"), 3, "xyz_m")
    q = _vec(_field(record, "quat_xyzw"), 4, "quat_xyzw")
    if abs(hypot(*q) - 1) > 1e-5:
        raise ValueError("quat_xyzw must be a unit quaternion")
    return p, Rotation.from_quat(q).as_matrix()


def _hinge(spec):
    bodies, anchors, axes = [], [], []
    for i in (0, 1):
        b = _field(spec, f"body{i}")
        if not isinstance(b, str) or not b.strip():
            raise ValueError("closure body must be named")
        bodies.append(b)
        anchors.append(_vec(_field(spec, f"anchor{i}_m"), 3, "anchor (m)"))
        axes.append(_axis(_field(spec, f"axis{i}")))
    # A body-fixed tangent on link 1 defines an angular witness. Picking the
    # least-aligned Cartesian unit vector avoids a near-degenerate tangent.
    tangent = np.cross(axes[1], np.eye(3)[np.argmin(np.abs(axes[1]))])
    return bodies, anchors, axes, tangent / hypot(*tangent)


@dataclass
class _Witness:
    angle: float = 0.0
    lo: float = float("inf")
    lo2: float = float("inf")
    hi: float = -float("inf")
    hi2: float = -float("inf")
    previous: np.ndarray | None = None
    resolved: bool = True
    count: int = 0

    def observe(self, u, axis):
        if self.previous is not None:
            angle = atan2(
                float(axis @ np.cross(self.previous, u)), float(self.previous @ u)
            )
            if pi - abs(angle) <= 1e-10:
                self.resolved = False  # cannot choose a winding at a half turn
            self.angle += angle
        self.previous = u
        self.count += 1
        self.lo, self.lo2 = (
            min(self.lo, self.angle),
            min(self.lo2, max(self.lo, self.angle)),
        )
        self.hi, self.hi2 = (
            max(self.hi, self.angle),
            max(self.hi2, min(self.hi, self.angle)),
        )


def evaluate_motion(
    closures, samples, *, max_anchor_m=1e-4, max_axis_rad=1e-3, min_passive_rad=0.03
):
    """Return peak residuals and passive angular excursion for each supplied hinge.

    `closures[side]` names body0, body1, local anchor0_m, anchor1_m and
    local axis0, axis1. Each item of `samples` gives time_s and a poses
    mapping: {body: {xyz_m: [x,y,z], quat_xyzw: [x,y,z,w]}}. The pose origin
    is the *link* origin, not its centre of mass. Raises ValueError for
    malformed inputs; a well-formed failed measurement returns passed=False.
    Gate on second-highest minus second-lowest relative angle to require
    support beyond a single extremal sample; also report the raw range.
    """
    max_anchor_m = _number(max_anchor_m, "max_anchor_m")
    max_axis_rad = _number(max_axis_rad, "max_axis_rad")
    min_passive_rad = _number(min_passive_rad, "min_passive_rad")
    if max_anchor_m < 0 or not 0 <= max_axis_rad < pi / 2 or min_passive_rad <= 0:
        raise ValueError("invalid hinge thresholds")

    if not isinstance(closures, Mapping) or set(closures) != set(SIDES):
        raise ValueError("provide exactly the left and right closures")
    hinges = {side: _hinge(closures[side]) for side in SIDES}
    if len({b for spec in hinges.values() for b in spec[0]}) != 4:
        raise ValueError("R42 requires four distinct cut-hinge bodies")
    legs = {
        side: {
            "max_anchor_m": 0.0,
            "max_axis_rad": 0.0,
            "axis_direction_consistent": True,
        }
        for side in SIDES
    }
    last_t = None
    witnesses = {side: _Witness() for side in SIDES}
    first_sign = {}
    n = 0
    try:
        stream = iter(samples)
    except TypeError as exc:
        raise ValueError("samples must be an iterable of pose records") from exc
    for sample in stream:
        t = _number(_field(sample, "time_s"), "time_s")
        if last_t is not None and t <= last_t:
            raise ValueError("time_s must be strictly increasing")
        last_t = t
        n += 1
        poses = _field(sample, "poses")
        for side, (bodies, anchors, axes, tangent1) in hinges.items():
            p0, r0 = _pose(poses, bodies[0])
            p1, r1 = _pose(poses, bodies[1])
            # Subtract body origins before adding offsets: avoid introducing
            # an unnecessary loss of precision far from the world origin.
            delta = (p1 - p0) + (r1 @ anchors[1] - r0 @ anchors[0])
            gap = hypot(*delta)
            if not isfinite(gap):
                raise ValueError("nonfinite anchor residual")
            relative = r0.T @ r1
            axis0, axis1 = axes[0], relative @ axes[1]
            dot = float(axis0 @ axis1)
            misalignment = atan2(hypot(*np.cross(axis0, axis1)), abs(dot))
            leg = legs[side]
            leg["max_anchor_m"] = max(leg["max_anchor_m"], gap)
            leg["max_axis_rad"] = max(leg["max_axis_rad"], misalignment)
            # Local axes may have opposite sign. Their orientation relationship
            # must nevertheless remain consistent over a continuous hinge run.
            sign = dot >= 0.0
            if first_sign.setdefault(side, sign) != sign:
                leg["axis_direction_consistent"] = False

            u = relative @ tangent1
            u -= axis0 * (axis0 @ u)
            length = hypot(*u)
            if length < 1e-12:
                # This near-perpendicular pair cannot satisfy a well-aligned
                # hinge: no angular witness exists at this sample.
                leg["axis_direction_consistent"] = False
                witnesses[side].previous = None
                continue
            witnesses[side].observe(u / length, axis0)
    if n < 4:
        raise ValueError("provide at least four pose samples")
    for side, leg in legs.items():
        w = witnesses[side]
        leg["passive_excursion_rad"] = w.hi - w.lo if w.count else 0.0
        leg["supported_excursion_rad"] = (
            max(0.0, w.hi2 - w.lo2) if w.count >= 4 else 0.0
        )
        leg["sampled_twist_resolved"] = w.resolved and w.count == n
        leg["passed"] = bool(
            leg["max_anchor_m"] <= max_anchor_m
            and leg["max_axis_rad"] <= max_axis_rad
            and leg["axis_direction_consistent"]
            and leg["sampled_twist_resolved"]
            and leg["supported_excursion_rad"] >= min_passive_rad
        )
    return {
        "scope": "sampled local closure residuals and relative motion only",
        "samples": n,
        "thresholds": {
            "max_anchor_m": max_anchor_m,
            "max_axis_rad": max_axis_rad,
            "min_passive_rad": min_passive_rad,
        },
        "legs": legs,
        "passed": all(leg["passed"] for leg in legs.values()),
    }
