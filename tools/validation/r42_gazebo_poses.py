"""Decode one Harmonic PosePublisher Pose_V per sample into world-frame link poses.

For a flat, top-level R42 SDF model, enable publish_model_pose, publish_link_pose
and use_pose_vector_msg; leave static_publisher false. Gazebo Sim 8's
src/systems/pose_publisher/PosePublisher.cc writes the parent frame, child
frame and sim stamp into *each pose*. The model frame is not the canonical
link frame. Neither absent ancestors nor omitted timestamps imply identity.

This adapter verifies the payload contract, not the publisher's identity or
a live run. Scope the capture to an isolated world/model and live pose topic.
PosePublisher normally omits numeric entity IDs: identical names reused in
a new run without a visible time jump cannot be distinguished from payloads.
"""

import math
import re

import numpy as np
from scipy.spatial.transform import Rotation

LINKS = ("left_bc", "left_cd", "right_bc", "right_cd")
_NAME = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")


def _stamp_ns(header):
    # Reading an unset proto3 submessage returns defaults, including a plausible
    # zero-time stamp. Presence is required for message-valued fields.
    if not header.HasField("stamp"):
        raise ValueError("missing per-pose sim stamp")
    sec, ns = header.stamp.sec, header.stamp.nsec
    if (
        type(sec) is not int
        or type(ns) is not int
        or not (0 <= sec < 2**63 and 0 <= ns < 1_000_000_000)
    ):
        raise ValueError("invalid sim stamp")
    return sec * 1_000_000_000 + ns


def _frames(header):
    frames = {}
    for item in header.data:
        if item.key in ("frame_id", "child_frame_id"):
            if item.key in frames or len(item.value) != 1 or not item.value[0]:
                raise ValueError("ambiguous frame header")
            frames[item.key] = item.value[0]
    if len(frames) != 2:
        raise ValueError("missing frame header")
    return frames["frame_id"], frames["child_frame_id"]


def _transform(pose):
    if not pose.HasField("position") or not pose.HasField("orientation"):
        raise ValueError("missing pose transform")
    p, q = pose.position, pose.orientation
    # Vector3d and Quaternion can each carry an independent gz.msgs.Header.
    # Stock PosePublisher does not populate either. Do not silently apply
    # values with their own, possibly contradictory frame or timestamp.
    if p.HasField("header") or q.HasField("header"):
        raise ValueError("unexpected component header on pose transform")
    xyz, xyzw = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
    if (
        not all(math.isfinite(v) for v in (*xyz, *xyzw))
        or abs(math.hypot(*xyzw) - 1) > 1e-6
    ):
        raise ValueError("nonfinite position or invalid unit quaternion")
    return np.array(xyz), Rotation.from_quat(xyzw)


class PoseFrameAdapter:
    """A single capture epoch; a malformed record permanently invalidates it."""

    def __init__(self, world="duk_r42_world", model="duk_r42", *, exact_links=False):
        if (
            not isinstance(world, str)
            or not isinstance(model, str)
            or not _NAME.fullmatch(world)
            or not _NAME.fullmatch(model)
            or world == model
        ):
            raise ValueError("expected distinct unscoped world and model names")
        self.world = world
        self.model = model
        self.exact_links = exact_links
        self.last_stamp_ns = None
        self._identities = None
        self._failed = False

    def decode(self, packet):
        """Return an evaluate_motion sample; never assemble partial packets."""
        if self._failed:
            raise ValueError("invalidated pose stream; start a new capture")
        try:
            return self._decode(packet)
        except (ValueError, TypeError, OverflowError, AttributeError) as err:
            self._failed = True
            raise ValueError(f"invalid Pose_V: {err}") from err

    def _decode(self, packet):
        stamp, transforms, identities = None, {}, {}
        for pose in packet.pose:
            if not pose.HasField("header"):
                raise ValueError("missing pose header")
            current = _stamp_ns(pose.header)
            if stamp is not None and current != stamp:
                raise ValueError("mixed timestamps within Pose_V")
            stamp = current
            parent, child = _frames(pose.header)
            if pose.name != child or child in identities:
                raise ValueError("name mismatch or duplicate child")
            if child == self.model:
                if parent != self.world:
                    raise ValueError("model does not descend from expected world")
            else:
                prefix = self.model + "::"
                if (
                    parent != self.model
                    or not child.startswith(prefix)
                    or not _NAME.fullmatch(child[len(prefix) :])
                ):
                    raise ValueError("not a direct, scoped link of expected model")
            if type(pose.id) is not int or not 0 <= pose.id < 2**32:
                raise ValueError("invalid numeric entity ID")
            identities[child] = pose.id
            transforms[child] = _transform(pose)
        if stamp is None or self.model not in transforms:
            raise ValueError("missing world-to-model transform")
        if any(f"{self.model}::{name}" not in transforms for name in LINKS):
            raise ValueError("incomplete packet: expected all four closure links")
        if self.exact_links and len(transforms) != 1 + len(LINKS):
            raise ValueError("expected exactly four link poses and one model pose")
        nonzero = [v for v in identities.values() if v != 0]
        if len(nonzero) != len(set(nonzero)):
            raise ValueError("non-unique entity IDs")
        if self._identities is not None and self._identities != identities:
            raise ValueError("frame identities changed within capture")
        # Upstream normally omits the vector header; if supplied, it may not
        # override a contradictory per-pose stamp.
        if packet.HasField("header"):
            if packet.header.HasField("stamp") and _stamp_ns(packet.header) != stamp:
                raise ValueError("vector timestamp disagrees with individual poses")
            if any(h.key in ("frame_id", "child_frame_id") for h in packet.header.data):
                # This vector mixes world->model and model->link edges; no
                # single outer frame/child pair is meaningful for all of them.
                raise ValueError("unexpected frame declaration on pose vector")
        seconds = stamp / 1_000_000_000
        if self.last_stamp_ns is not None and (
            stamp <= self.last_stamp_ns or seconds <= self.last_stamp_ns / 1_000_000_000
        ):
            raise ValueError("duplicate, regressed or unrepresentable timestamp")
        base_xyz, base_rotation = transforms[self.model]
        bodies = {}
        for name in LINKS:
            delta, rotation = transforms[f"{self.model}::{name}"]
            xyz = base_xyz + base_rotation.apply(delta)
            if not np.isfinite(xyz).all():
                raise ValueError("nonfinite composed world position")
            bodies[name] = {
                "xyz_m": xyz.tolist(),
                "quat_xyzw": (base_rotation * rotation).as_quat().tolist(),
            }
        self._identities, self.last_stamp_ns = identities, stamp
        return {"time_s": seconds, "poses": bodies}
