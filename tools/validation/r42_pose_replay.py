"""Offline R42 pose-capture v1 checks. This module does not run a simulator.

The caller must pin the expected manifest independently of the trajectory.
Anchors, axes, thresholds and integer timing come only from that manifest.
The three asset/model/settings digests are declarations, not measurements by
the observer. Capture v1 contains no authenticated binding to those inputs.

A regular interior grid cannot prove that no earlier/later packets existed or
resolve motion between samples. It also cannot certify dynamics, loop solver
support, contact, controller performance or hardware behavior.
"""

import re
from math import ulp

from r42_gazebo_poses import LINKS
from r42_motion_metrics import evaluate_motion

_NS = 1_000_000_000
_MAX_NS = (2**63) * _NS - 1  # capture v1 uses a nonnegative gz.msgs.Time
_NAME = re.compile(r"[A-Za-z_][A-Za-z0-9_]{0,127}")
_PARTITION = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,127}")
_DIGEST = re.compile(r"[0-9a-f]{64}")
_IDENTIFIERS = {"world", "model", "partition"}
_MANIFEST = _IDENTIFIERS | {
    "schema",
    "source_kind",
    "closures",
    "sample_period_ns",
    "min_duration_ns",
    "limits",
    "input_sha256",
}
_WINDOW = {"first_stamp_ns", "last_stamp_ns"}
_CAPTURE = _IDENTIFIERS | {
    "schema",
    "pose_topic",
    "message_type",
    "frame",
    "quaternion_order",
    "samples",
}
_SIDES = ("left", "right")
_HINGE = {"body0", "body1", "anchor0_m", "anchor1_m", "axis0", "axis1"}
_DISCOVERY = {
    "checkpoints",
    "matching_publishers_at_each_check",
    "publisher_identity_verified",
    "delivery_completeness_verified",
}


def _keys(obj, required, label, optional=()):
    if not isinstance(obj, dict) or not required <= obj.keys() <= required.union(
        optional
    ):
        raise ValueError(f"invalid or missing {label} fields")


def _int_ns(value, label, *, minimum=0):
    if type(value) is not int or not minimum <= value <= _MAX_NS:
        raise ValueError(f"{label} must be integer nanoseconds in range")
    return value


def _match(pattern, value, label):
    if not isinstance(value, str) or not pattern.fullmatch(value):
        raise ValueError(f"invalid {label}")


def _check_manifest(manifest):
    _keys(manifest, _MANIFEST, "manifest", optional=_WINDOW)
    if manifest["schema"] != "duk.r42.pose-replay-manifest.v1":
        raise ValueError("unsupported replay manifest schema")
    if manifest["source_kind"] not in ("synthetic", "declared_gazebo_capture"):
        raise ValueError("declare a synthetic or unverified Gazebo capture source")
    for key in _IDENTIFIERS:
        pattern = _PARTITION if key == "partition" else _NAME
        _match(pattern, manifest[key], key)
    if manifest["world"] == manifest["model"]:
        raise ValueError("world and model names must be distinct")
    _int_ns(manifest["sample_period_ns"], "sample_period_ns", minimum=1)
    _int_ns(manifest["min_duration_ns"], "min_duration_ns", minimum=1)
    if _WINDOW.intersection(manifest):
        if not _WINDOW <= manifest.keys():
            raise ValueError(
                "the frozen window requires both first_stamp_ns and last_stamp_ns"
            )
        first = _int_ns(manifest["first_stamp_ns"], "first_stamp_ns")
        last = _int_ns(manifest["last_stamp_ns"], "last_stamp_ns")
        period = manifest["sample_period_ns"]
        if (
            last - first < manifest["min_duration_ns"]
            or (last - first) % period
            or not 4 <= (last - first) // period + 1 <= 10_000
        ):
            raise ValueError(
                "frozen window inconsistent with capture cadence and duration"
            )
    digests = manifest["input_sha256"]
    _keys(digests, {"model", "assets", "settings"}, "input_sha256")
    for key, value in digests.items():
        _match(_DIGEST, value, f"{key} sha256")
    _keys(
        manifest["limits"],
        {"max_anchor_m", "max_axis_rad", "min_passive_rad"},
        "limits",
    )
    closures = manifest["closures"]
    _keys(closures, set(_SIDES), "closures")
    for side in _SIDES:
        spec = closures[side]
        _keys(spec, _HINGE, f"{side} closure")
        # The cut connects BC and CD; never substitute a witness from another
        # leg. Either ordering is valid when anchors and axes follow the bodies.
        pair = (spec["body0"], spec["body1"])
        expected = (f"{side}_bc", f"{side}_cd")
        if pair not in (expected, expected[::-1]):
            raise ValueError(f"wrong {side} closure body pair")


def _check_metadata(capture, manifest):
    _keys(capture, _CAPTURE, "capture", optional={"scope", "discovery"})
    expected = {
        "schema": "duk.gazebo.pose-capture.v1",
        "message_type": "gz.msgs.Pose_V",
        "frame": "world",
        "quaternion_order": "xyzw",
        "pose_topic": f"/world/{manifest['world']}/model/{manifest['model']}/pose",
        **{k: manifest[k] for k in _IDENTIFIERS},
    }
    for key, value in expected.items():
        if capture[key] != value:
            raise ValueError(f"capture {key} disagrees with the replay contract")
    if "scope" in capture and not isinstance(capture["scope"], str):
        raise ValueError("scope must be text")
    if "discovery" not in capture and manifest["source_kind"] == "synthetic":
        return  # a constructed fixture need not pretend discovery happened
    discovery = capture.get("discovery")
    _keys(discovery, _DISCOVERY, "discovery")
    count = discovery["matching_publishers_at_each_check"]
    if (
        discovery["checkpoints"] != ["first_packet", "after_last_packet"]
        or type(count) is not int
        or count != 1
        or discovery["publisher_identity_verified"] is not False
        or discovery["delivery_completeness_verified"] is not False
    ):
        raise ValueError("invalid capture v1 discovery declarations")


def evaluate_replay(capture, manifest):
    """Return sampled closure/mobility scores; raise ValueError on invalid input.

    Expects decoded JSON objects (duplicate/nonfinite JSON rejection and file
    digest verification belong to the caller). Report contains no raw poses.
    """
    _check_manifest(manifest)
    _check_metadata(capture, manifest)
    samples, period = capture["samples"], manifest["sample_period_ns"]
    if not isinstance(samples, list) or not 4 <= len(samples) <= 10_000:
        raise ValueError("capture v1 requires 4 through 10000 samples")
    previous = None
    for sample in samples:
        _keys(sample, {"poses", "stamp_ns", "time_s"}, "sample")
        stamp = _int_ns(sample["stamp_ns"], "stamp_ns")
        t = sample["time_s"]
        if type(t) not in (float, int) or t != stamp / _NS:
            raise ValueError("time_s must match the captured integer stamp_ns")
        if previous is not None and stamp - previous != period:
            raise ValueError(
                "stamp sequence differs from the manifest sample_period_ns"
            )
        previous = stamp
        bodies = sample["poses"]
        _keys(bodies, set(LINKS), "sample pose body")
        for pose in bodies.values():
            _keys(pose, {"xyz_m", "quat_xyzw"}, "pose")
    first, last = samples[0]["stamp_ns"], samples[-1]["stamp_ns"]
    pinned_window = _WINDOW <= manifest.keys()
    if pinned_window and (first, last) != (
        manifest["first_stamp_ns"],
        manifest["last_stamp_ns"],
    ):
        raise ValueError("capture does not match frozen window endpoints")
    duration = last - first
    if duration < manifest["min_duration_ns"]:
        raise ValueError("captured interval shorter than manifest min_duration_ns")
    # evaluate_motion validates numeric transform, axis, anchor, and threshold
    # values and rejects aliased float-second timestamps, even for exact ns.
    score = evaluate_motion(manifest["closures"], samples, **manifest["limits"])
    # A nominally closed pair at an enormous common translation can give
    # zero residual after input rounding, even though that grid cannot
    # represent a gap of the specified size. This is unscoreable, not a pass.
    resolution = score["thresholds"]["max_anchor_m"]
    if resolution <= 0:
        raise ValueError("replay requires a positive max_anchor_m resolution")
    positions = (
        pose["xyz_m"] for sample in samples for pose in sample["poses"].values()
    )
    anchors = (
        spec[key]
        for spec in manifest["closures"].values()
        for key in ("anchor0_m", "anchor1_m")
    )
    if any(
        ulp(v) > resolution
        for group in (positions, anchors)
        for xyz in group
        for v in xyz
    ):
        raise ValueError("coordinate floating-point spacing exceeds max_anchor_m")
    return {
        **score,
        "first_stamp_ns": first,
        "last_stamp_ns": last,
        "frozen_window_matched": pinned_window,
        "source_kind_verified": False,
        "source_kind": manifest["source_kind"],
        "duration_ns": duration,
        "sample_period_ns": period,
        "min_duration_ns": manifest["min_duration_ns"],
        "declared_input_sha256": dict(manifest["input_sha256"]),
        "asset_binding_verified": False,
        "publisher_identity_verified": False,
        "delivery_completeness_verified": False,
        "gazebo_acceptance": False,
    }
