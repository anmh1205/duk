"""Compare two sampled world-from-link trajectories, not engines or loop closure.

The baseline is the original pose (not necessarily absolute yaw zero); the
second run adds +30 degrees about the world Z axis through the world origin.
This metric checks the four link world poses present in capture v1. The model
name is checked, but its separate pose is not stored by that schema.
"""

import math

from r42_gazebo_poses import LINKS
from r42_motion_metrics import _number, _vec
from r42_pose_replay import (
    _NAME,
    _PARTITION,
    _check_metadata,
    _int_ns,
    _keys,
    _match,
)
from scipy.spatial.transform import Rotation

SPEC_SCHEMA = "duk.r42.yaw-trajectory-spec.v1"
SIDES = ("left", "right")
# A real relative displacement must be distinguishable from floating-point
# drift under subtraction and re-expression in the moving parent frame.
MOTION_M = 1e-6
MOTION_RAD = 1e-5
FP_MARGIN = 16


def _contract(spec):
    _keys(
        spec,
        {
            "schema",
            "world",
            "model",
            "source_kind",
            "baseline_partition",
            "rotated_partition",
            "sample_period_ns",
            "first_stamp_ns",
            "last_stamp_ns",
            "yaw_offset_deg",
            "max_position_error_m",
            "max_orientation_error_rad",
        },
        "yaw trajectory spec",
    )
    if spec["schema"] != SPEC_SCHEMA or spec["source_kind"] not in (
        "synthetic",
        "declared_gazebo_capture",
    ):
        raise ValueError("invalid schema or source_kind")
    for key in ("world", "model"):
        _match(_NAME, spec[key], key)
    if spec["world"] == spec["model"]:
        raise ValueError("world and model must be distinct")
    for key in ("baseline_partition", "rotated_partition"):
        _match(_PARTITION, spec[key], key)
    if spec["baseline_partition"] == spec["rotated_partition"]:
        raise ValueError("the two runs require distinct isolated partitions")
    if type(spec["yaw_offset_deg"]) not in (int, float) or spec["yaw_offset_deg"] != 30:
        raise ValueError("expected the +30 degree world-yaw control")
    first = _int_ns(spec["first_stamp_ns"], "first_stamp_ns")
    last = _int_ns(spec["last_stamp_ns"], "last_stamp_ns")
    period = _int_ns(spec["sample_period_ns"], "sample_period_ns", minimum=1)
    n, remainder = divmod(last - first, period)
    if remainder or not 4 <= n + 1 <= 10_000:
        raise ValueError("frozen window must span 4 to 10000 exact sample ticks")
    pos = _number(spec["max_position_error_m"], "max_position_error_m")
    ang = _number(spec["max_orientation_error_rad"], "max_orientation_error_rad")
    # Leave a roundoff guard below the null-yaw error itself. A tolerance
    # one ulp below 30 degrees is indistinguishable from the null control.
    angle_margin = FP_MARGIN * math.ulp(1.0)
    if pos <= 0 or not angle_margin <= ang < math.radians(30) - angle_margin:
        raise ValueError(
            "expected positive metre tolerance and resolvable angle tolerance below 30 degrees"
        )
    return n + 1, pos, ang


def _trajectory(capture, spec, role, count, position_limit):
    _check_metadata(capture, {**spec, "partition": spec[f"{role}_partition"]})
    samples = capture["samples"]
    if not isinstance(samples, list) or len(samples) != count:
        raise ValueError(f"{role}: sample count differs from frozen window")
    # To rule out motion manufactured by any one bad sample, require two
    # witnesses relative to sample 0 AND a separate witness with sample 0
    # excluded. Discarding any single sample then leaves a resolved change.
    references = [{} for _ in range(2)]
    from_first = dict.fromkeys(SIDES, 0)
    without_first = set()
    last_s = -1
    for i, sample in enumerate(samples):
        _keys(sample, {"stamp_ns", "time_s", "poses"}, "sample")
        stamp = _int_ns(sample["stamp_ns"], "stamp_ns")
        seconds = stamp / 1_000_000_000
        if (
            stamp != spec["first_stamp_ns"] + i * spec["sample_period_ns"]
            or type(sample["time_s"]) not in (float, int)
            or sample["time_s"] != seconds
            or seconds <= last_s
        ):
            raise ValueError(f"{role}: incorrect or unresolved sample tick")
        last_s = seconds
        _keys(sample["poses"], set(LINKS), "link table")
        poses = {}
        for name, pose in sample["poses"].items():
            _keys(pose, {"xyz_m", "quat_xyzw"}, "link pose")
            xyz = _vec(pose["xyz_m"], 3, "xyz_m")
            # Rotating xy mixes their magnitudes. Bound roundoff for each run
            # against BOTH the score and the precision used to identify motion.
            if max(math.ulp(v) for v in xyz) * FP_MARGIN > min(
                position_limit, MOTION_M
            ):
                raise ValueError(f"{role}: insufficient coordinate precision")
            q = _vec(pose["quat_xyzw"], 4, "quat_xyzw")
            if abs(math.hypot(*q) - 1.0) > 1e-6:
                raise ValueError(f"{role}: expected a unit quaternion")
            poses[name] = (xyz, Rotation.from_quat(q))
        for side in SIDES:
            p0, r0 = poses[f"{side}_bc"]
            p1, r1 = poses[f"{side}_cd"]
            ri = r0.inv()
            local, rel = ri.apply(p1 - p0), ri * r1
            for k, reference in enumerate(references):
                if i == k:
                    reference[side] = local, rel
                elif i > k:
                    origin, initial = reference[side]
                    if (
                        math.dist(origin, local) > MOTION_M
                        or (initial.inv() * rel).magnitude() > MOTION_RAD
                    ):
                        if k == 0:
                            from_first[side] += 1
                        else:
                            without_first.add(side)
        yield poses
    if min(from_first.values()) < 2 or without_first != set(SIDES):
        raise ValueError(f"{role}: no supported relative motion on both sides")


def compare(baseline, rotated, spec):
    """Compare exact ticks and transform the rotated poses to the baseline frame.

    Resolved within-leg movement on both sides in each file is required. Peak
    position error is Euclidean; attitude error is the unsigned shortest
    rotation angle on SO(3), invariant to quaternion sign. No interpolation,
    fitting, or constant-offset removal is allowed.
    """
    count, pos_limit, angle_limit = _contract(spec)
    undo = Rotation.from_euler("z", -spec["yaw_offset_deg"], degrees=True)
    links = {
        name: {"max_position_error_m": 0.0, "max_orientation_error_rad": 0.0}
        for name in LINKS
    }
    a = _trajectory(baseline, spec, "baseline", count, pos_limit)
    b = _trajectory(rotated, spec, "rotated", count, pos_limit)
    # strict=True also exhausts both generators and their end-of-run motion checks.
    for base, turned in zip(a, b, strict=True):
        for name in LINKS:
            p0, r0 = base[name]
            p1, r1 = turned[name]
            dp = math.dist(undo.apply(p1), p0)
            da = float((r0.inv() * (undo * r1)).magnitude())
            row = links[name]
            row["max_position_error_m"] = max(row["max_position_error_m"], dp)
            row["max_orientation_error_rad"] = max(row["max_orientation_error_rad"], da)
    for row in links.values():
        row["passed"] = (
            row["max_position_error_m"] <= pos_limit
            and row["max_orientation_error_rad"] <= angle_limit
        )
    return {
        "schema": "duk.r42.yaw-trajectory-report.v1",
        "scope": "Offline sampled four-link world-frame yaw consistency only.",
        "passed": all(row["passed"] for row in links.values()),
        "source_kind": spec["source_kind"],
        "sample_count": count,
        "first_stamp_ns": spec["first_stamp_ns"],
        "last_stamp_ns": spec["last_stamp_ns"],
        "sample_period_ns": spec["sample_period_ns"],
        "yaw_offset_deg": 30,
        "max_position_error_m": pos_limit,
        "max_orientation_error_rad": angle_limit,
        "links": links,
        "source_kind_verified": False,
        "model_and_physics_inputs_verified": False,
        "publisher_identity_verified": False,
        "loop_closure_verified": False,
        "gazebo_acceptance": False,
    }
