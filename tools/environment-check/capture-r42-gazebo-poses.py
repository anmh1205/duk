#!/usr/bin/env python3
"""Capture direct, model-scoped Harmonic Pose_V observations. No ROS TF or CAD input.

The simulator must already publish the model and its links together on the
specified world/model pose topic. Use a fresh private GZ_PARTITION shared
only by that simulation and this observer. Captured poses are not proof of
loop closure, actuator fidelity, or the publisher's authenticated identity.
"""

import argparse
import json
import math
import os
import queue
import re
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/validation"))
from r42_gazebo_poses import PoseFrameAdapter  # noqa: E402

MAX_SAMPLES = 10_000
MAX_PACKET_BYTES = 256 * 1024
BUFFER = 32
POSE_TYPE = "gz.msgs.Pose_V"
MAX_STAMP_NS = 2**63 * 1_000_000_000 - 1  # nonnegative gz.msgs.Time
TOKEN = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,127}\Z")


def capture_settings(world, model, partition, samples, timeout):
    if not all(
        isinstance(x, str) and TOKEN.fullmatch(x) for x in (world, model, partition)
    ):
        raise ValueError("Use simple explicit world, model, and run-partition names.")
    if os.environ.get("GZ_PARTITION") != partition:
        raise ValueError("GZ_PARTITION must match --partition for this isolated run.")
    if any(os.environ.get(k) for k in ("GZ_RELAY", "IGN_RELAY")):
        raise ValueError("Remove inherited relay settings for isolated capture.")
    if type(samples) is not int or not 4 <= samples <= MAX_SAMPLES:
        raise ValueError(f"--samples must be 4 through {MAX_SAMPLES}")
    if not math.isfinite(timeout) or not 0 < timeout <= 300:
        raise ValueError("--timeout must be finite and in (0, 300] seconds")
    return f"/world/{world}/model/{model}/pose"


def observation_window(first, last, period, samples):
    """Validate the optional absolute observation lattice before subscribing."""
    values = (first, last, period)
    if all(v is None for v in values):
        return None
    if not all(type(v) is int and 0 <= v <= MAX_STAMP_NS for v in values):
        raise ValueError("Supply all three in-range integer observation-window options")
    if period == 0 or last - first != period * (samples - 1):
        raise ValueError("Window endpoints, positive period and --samples must agree")
    # Capture v1 also stores seconds in binary64, and its decoder rejects
    # adjacent stamps that collapse to the same seconds. Check all ticks (at
    # most MAX_SAMPLES): rounding can first collapse an interior pair.
    previous = -1.0
    for stamp in range(first, last + 1, period):
        seconds = stamp / 1_000_000_000
        if seconds <= previous:
            raise ValueError("Observation ticks alias in capture v1 float seconds")
        previous = seconds
    return first, period


def relative_poses(sample):
    """Discard common floating-base motion when looking for a nonstatic trace."""
    pairs = []
    for side in ("left", "right"):
        p, q = (sample["poses"][f"{side}_{link}"] for link in ("bc", "cd"))
        a, b = Rotation.from_quat(p["quat_xyzw"]), Rotation.from_quat(q["quat_xyzw"])
        with np.errstate(over="ignore", invalid="ignore"):
            offset = np.array(q["xyz_m"]) - p["xyz_m"]
            local = a.inv().apply(offset)
        if not np.isfinite(local).all():
            raise ValueError("Nonfinite within-leg relative position")
        pairs.append((local, a.inv() * b))
    return pairs


def changed(first, current):
    return any(
        math.dist(p0, p1) > 1e-6 or (r0.inv() * r1).magnitude() > 1e-5
        for (p0, r0), (p1, r1) in zip(first, current)
    )


def _publisher(node, topic):
    pubs, _ = node.topic_info(topic)
    if len(pubs) != 1 or pubs[0].msg_type_name != POSE_TYPE:
        raise ValueError("Expected one Gazebo Pose_V publisher on the selected topic")
    # Node::Advertise sets ctrl="unused" in transport13. A changed value
    # is inconsistent metadata; an unchanged value does NOT identify a node.
    return pubs[0].ctrl


def observe(
    node,
    packet_type,
    options,
    topic,
    adapter,
    samples,
    timeout,
    window=None,
    ready_path=None,
):
    """Capture N consecutive packets, optionally at a predeclared absolute cadence."""
    deadline = time.monotonic() + timeout
    inbox = queue.Queue(maxsize=min(samples, BUFFER) if window is None else BUFFER)
    lock = threading.Lock()
    failed = []
    enqueued = consumed = 0

    def receive(wire, _info):
        nonlocal enqueued
        with lock:
            if (window is None and enqueued >= samples) or failed:
                return
            try:
                if len(wire) > MAX_PACKET_BYTES:
                    raise ValueError("Pose_V exceeds capture size limit")
                inbox.put_nowait(wire)
                enqueued += 1
            except queue.Full:
                failed.append(
                    "Pose backlog exceeded; retry with a lower publication frequency"
                )
            except Exception as exc:
                failed.append(str(exc))

    def remaining():
        seconds = deadline - time.monotonic()
        if seconds <= 0:
            raise TimeoutError("Pose capture exceeded wall timeout")
        return seconds

    # Typed Node.subscribe catches DecodeError and silently skips a bad wire
    # message. Use the native raw binding (present since gz-transport13 13.0.0)
    # to bound payload size before parsing and invalidate such a capture.
    if not node.subscribe_raw(topic, receive, POSE_TYPE, options):
        raise RuntimeError("Gazebo Pose_V subscription failed")
    trace = []
    moved = False
    try:
        if ready_path is not None:
            # With a paused world we cannot demand a data callback yet. Wait
            # for our registered subscription and typed publisher discovery.
            while True:
                pubs, _ = node.topic_info(topic)
                if pubs:
                    if len(pubs) != 1 or pubs[0].msg_type_name != POSE_TYPE:
                        raise ValueError(
                            "unexpected publisher while waiting for readiness"
                        )
                    break
                time.sleep(min(0.05, remaining()))
            save_private({"topic": topic, "registered": True}, ready_path)
        while len(trace) < samples:
            # Failure marks the first packet *after* the accepted FIFO prefix.
            # An error after the last requested tick is outside this capture.
            with lock:
                if failed and consumed == enqueued:
                    raise ValueError(failed[0])
            try:
                wire = inbox.get(timeout=min(remaining(), 0.05))
            except queue.Empty:
                continue
            consumed += 1
            try:
                packet = packet_type.FromString(wire)
            except Exception as exc:
                raise ValueError("Malformed Pose_V wire payload") from exc
            frame = adapter.decode(packet)
            frame["stamp_ns"] = adapter.last_stamp_ns
            pair = relative_poses(frame)
            if window is not None:
                first_ns, period_ns = window
                if frame["stamp_ns"] < first_ns:
                    # The decoder and relative geometry still validate pre-roll.
                    # Only the selected window may establish observed motion.
                    continue
                expected = first_ns + len(trace) * period_ns
                if frame["stamp_ns"] != expected:
                    raise ValueError(
                        f"Expected observation tick {expected} ns; got {frame['stamp_ns']} ns"
                    )
            if not trace:
                # Discovery checkpoints describe the *retained* observation
                # window, not a discarded and potentially distant pre-roll.
                publisher = _publisher(node, topic)
                first = pair
            else:
                moved |= changed(first, pair)
            trace.append(frame)
        if _publisher(node, topic) != publisher:
            raise ValueError(
                "Gazebo publisher discovery metadata changed during capture"
            )
        remaining()
        if not moved:
            raise ValueError(
                "No within-leg motion resolved; rejecting static-only capture"
            )
    finally:
        clean = node.unsubscribe(topic)
        if not clean and sys.exc_info()[0] is None:
            raise RuntimeError("Could not confirm Gazebo topic unsubscribe")
    remaining()  # Reject success after a slow native unsubscribe.
    return trace


def save_private(payload, out):
    """Publish one complete private file, exclusively, also on interruption or races."""
    if not out.parent.is_dir():
        raise ValueError("Select an existing private output directory")
    with tempfile.NamedTemporaryFile(mode="w", dir=out.parent, encoding="utf-8") as f:
        json.dump(payload, f, allow_nan=False, separators=(",", ":"))
        f.write("\n")
        f.flush()
        os.link(f.name, out)


def live_bindings():
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node, SubscribeOptions

    return Node(), Pose_V, SubscribeOptions()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    for opt in ("world", "model", "partition"):
        p.add_argument(f"--{opt}", required=True)
    p.add_argument("--samples", type=int, default=100)
    p.add_argument("--first-stamp-ns", type=int, help="first absolute simulation tick")
    p.add_argument("--last-stamp-ns", type=int, help="last absolute simulation tick")
    p.add_argument(
        "--sample-period-ns", type=int, help="exact period between observed packets"
    )
    p.add_argument(
        "--timeout",
        type=float,
        default=30,
        help="monotonic capture deadline; cannot interrupt a blocked native transport call",
    )
    p.add_argument("--out", type=Path, required=True, help="new private JSON path")
    p.add_argument(
        "--ready-path", type=Path, help="create readiness marker before unpause"
    )
    p.add_argument(
        "--exact-links", action="store_true", help="reject extra published links"
    )
    args = p.parse_args(argv)
    try:
        topic = capture_settings(
            args.world, args.model, args.partition, args.samples, args.timeout
        )
        window = observation_window(
            args.first_stamp_ns, args.last_stamp_ns, args.sample_period_ns, args.samples
        )
        if os.path.lexists(args.out) or not args.out.parent.is_dir():
            raise ValueError(
                "--out must be a new path in an existing private directory"
            )
        adapter = PoseFrameAdapter(
            world=args.world, model=args.model, exact_links=args.exact_links
        )
        node, kind, options = live_bindings()
        frames = observe(
            node,
            kind,
            options,
            topic,
            adapter,
            args.samples,
            args.timeout,
            window,
            args.ready_path,
        )
        save_private(
            {
                "schema": "duk.gazebo.pose-capture.v1",
                "scope": "Raw observed Gazebo Transport pose stream, not closure or hardware acceptance.",
                "world": args.world,
                "model": args.model,
                "partition": args.partition,
                "pose_topic": topic,
                "message_type": POSE_TYPE,
                "discovery": {
                    "checkpoints": ["first_packet", "after_last_packet"],
                    "matching_publishers_at_each_check": 1,
                    "publisher_identity_verified": False,
                    "delivery_completeness_verified": False,
                },
                "frame": "world",
                "quaternion_order": "xyzw",
                "samples": frames,
            },
            args.out,
        )
    except (OSError, ImportError, ValueError, RuntimeError) as exc:
        print(f"No pose capture published: {exc}", file=sys.stderr)
        return 1
    print(f"Saved {len(frames)} observed pose frames to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
