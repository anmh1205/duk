#!/usr/bin/env python3
"""Capture a real Harmonic camera frame of a fixed, public, static primitive scene.

Run in the sourced ROS 2 Jazzy simulation container. This checks native Gazebo
rendering / transport, not a ROS image bridge, private geometry or robot dynamics.
No illustration or offline rendering is substituted if the simulator fails.
"""

import argparse
import hashlib
import json
import os
import queue
import re
import signal
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from contextlib import contextmanager
from pathlib import Path
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[2]
WORLD = "duk_public_camera"
SCENE = Path("robot/simulation/worlds/public-camera-fixture.sdf")
TOPIC = f"/world/{WORLD}/camera/image"
FRAME = "duk_public_camera_optical"
WIDTH, HEIGHT = 640, 400
STRIDE = WIDTH * 3
MIN_COLOR_PIXELS = 128
TIMEOUT_S = 90


def sha(data):
    return hashlib.sha256(data).hexdigest()


def checked_rgb(msg):
    """Accept exactly the tightly packed RGB encoding declared for this sensor."""
    enum = msg.DESCRIPTOR.fields_by_name["pixel_format_type"].enum_type
    if (
        (msg.width, msg.height, msg.step) != (WIDTH, HEIGHT, STRIDE)
        or msg.pixel_format_type != enum.values_by_name["RGB_INT8"].number
        or len(msg.data) != STRIDE * HEIGHT
    ):
        raise ValueError("Invalid camera dimensions, row stride, encoding or payload")
    if not msg.header.HasField("stamp"):
        raise ValueError("Camera frame has no simulation stamp")
    sec, nsec = msg.header.stamp.sec, msg.header.stamp.nsec
    if sec < 0 or not 0 <= nsec < 1_000_000_000:
        raise ValueError("Invalid camera simulation stamp")
    ids = [list(x.value) for x in msg.header.data if x.key == "frame_id"]
    if ids != [[FRAME]]:
        raise ValueError("Unexpected optical frame ID")
    return sec * 1_000_000_000 + nsec, bytes(msg.data)


def colors(rgb):
    """Look for the teal body and orange leg markers, not just nonzero bytes."""
    teal = orange = 0
    for r, g, b in zip(rgb[::3], rgb[1::3], rgb[2::3]):
        teal += g - r > 20 and b - r > 20
        orange += r - g > 20 and g - b > 15
    return {"teal_pixels": teal, "orange_pixels": orange}


def png_rgb(rgb, width, height):
    if len(rgb) != width * height * 3:
        raise ValueError("Cannot encode incomplete RGB data")

    def chunk(kind, data):
        return (
            struct.pack(">I", len(data))
            + kind
            + data
            + struct.pack(">I", zlib.crc32(kind + data))
        )

    stride = width * 3
    rows = b"".join(b"\0" + rgb[i : i + stride] for i in range(0, len(rgb), stride))
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(rows))
        + chunk(b"IEND", b"")
    )


def receive(work):
    """Native calls run in a supervised subprocess so they cannot hang the gate."""
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node

    samples = queue.Queue(maxsize=2)

    def callback(msg):
        try:
            samples.put_nowait(msg)
        except queue.Full:
            pass

    node = Node()
    if not node.subscribe(Image, TOPIC, callback):
        raise RuntimeError(f"Cannot subscribe to {TOPIC}")
    try:
        stamps, rgb = choose_frame(iter(lambda: samples.get(timeout=TIMEOUT_S), None))
    finally:
        clean = node.unsubscribe(TOPIC)
        if not clean and sys.exc_info()[0] is None:
            raise RuntimeError(f"Cannot confirm camera unsubscribe from {TOPIC}")
    (work / "frame.rgb").write_bytes(rgb)
    (work / "stamps.json").write_text(json.dumps(stamps))


def choose_frame(messages):
    first_color = last_stamp = None
    for msg in messages:
        stamp, rgb = checked_rgb(msg)
        # Permit a render warm-up at t=0, never a hidden reset between frames.
        if stamp == 0 and last_stamp is None:
            continue
        if last_stamp is not None and stamp <= last_stamp:
            raise ValueError("Camera simulation stamp did not advance")
        last_stamp = stamp
        if min(colors(rgb).values()) < MIN_COLOR_PIXELS:
            continue
        if first_color is None:
            first_color = stamp
            continue
        return [first_color, stamp], rgb
    raise ValueError("Missing pair of advancing color-marker camera frames")


def isolated_env(work):
    env = os.environ.copy()
    for key in ("GZ_RELAY", "IGN_RELAY", "DISPLAY", "WAYLAND_DISPLAY"):
        env.pop(key, None)
    env.update(
        GZ_PARTITION=f"duk_camera_{uuid4().hex}",
        GZ_IP="127.0.0.1",
        LIBGL_ALWAYS_SOFTWARE="1",
        XDG_RUNTIME_DIR=str(work),
    )
    return env


@contextmanager
def owned(cmd, env):
    p = subprocess.Popen(cmd, env=env, start_new_session=True, stdout=sys.stderr)
    try:
        yield p
    finally:
        # A launcher can die before its renderer; stop the entire owned group.
        for sig in (signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                break
            try:
                p.wait(timeout=2)
            except subprocess.TimeoutExpired:
                pass
        p.wait(timeout=3)


def capture(work):
    if os.environ.get("ROS_DISTRO") != "jazzy":
        raise RuntimeError("Source ROS 2 Jazzy in the DUK simulation container")
    env = isolated_env(work)
    version_output = subprocess.check_output(
        ["gz", "sim", "--version"], env=env, timeout=10, text=True
    )
    version = re.search(r"\bversion\s+(8\.\d+\.\d+)\b", version_output, re.I)
    if not version:
        raise ValueError("Active gz sim is not Gazebo Harmonic 8")
    sdf = (ROOT / SCENE).read_bytes()
    world_path = work / SCENE.name
    world_path.write_bytes(sdf)
    flags = ["-s", "-r", "--headless-rendering"]
    server_cmd = ["gz", "sim", *flags, str(world_path)]
    observer_cmd = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--receive",
        str(work),
    ]
    deadline = time.monotonic() + TIMEOUT_S
    with owned(server_cmd, env) as server, owned(observer_cmd, env) as observer:
        while True:
            if time.monotonic() >= deadline:
                raise TimeoutError(f"No accepted camera frame within {TIMEOUT_S}s")
            if server.poll() is not None:
                raise RuntimeError(
                    f"Gazebo exited before capture ({server.returncode})"
                )
            if observer.poll() is not None:
                if observer.returncode:
                    raise RuntimeError(
                        f"Native image receiver failed ({observer.returncode})"
                    )
                if server.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("Gazebo exited or timed out during capture")
                break
            time.sleep(0.05)
    rgb = (work / "frame.rgb").read_bytes()
    stamps = json.loads((work / "stamps.json").read_text())
    counts = colors(rgb)
    if (
        not isinstance(stamps, list)
        or len(stamps) != 2
        or any(type(x) is not int for x in stamps)
        or not 0 < stamps[0] < stamps[1]
        or min(counts.values()) < MIN_COLOR_PIXELS
    ):
        raise ValueError("No advancing color-marker camera evidence")
    png = png_rgb(rgb, WIDTH, HEIGHT)
    return png, {
        "schema": "duk.public-gazebo-camera.v1",
        "result": "pass",
        "scope": "Native camera rendering on a static public primitive fixture only; "
        "not private robot geometry, dynamics, or ROS image transport.",
        "source": "gz.transport13/gz.msgs.Image",
        "gazebo_sim_version": version.group(1),
        "server_flags": flags,
        "render_engine_requested": "ogre2",
        "software_gl_requested": True,
        "isolated_transport_partition": True,
        "world": WORLD,
        "fixture_model": "public_wheel_leg_target",
        "fixture": SCENE.as_posix(),
        "fixture_sha256": sha(sdf),
        "camera_topic": TOPIC,
        "optical_frame_id": FRAME,
        "sim_stamps_ns": stamps,
        "capture_stamp_ns": stamps[-1],
        "width": WIDTH,
        "height": HEIGHT,
        "row_stride_bytes": STRIDE,
        "pixel_format": "RGB_INT8",
        "rgb_sha256": sha(rgb),
        "png_sha256": sha(png),
        "color_markers": counts,
        "minimum_pixels_per_marker": MIN_COLOR_PIXELS,
    }


def destinations(out, report):
    if (
        out.suffix.lower() != ".png"
        or report.suffix.lower() != ".json"
        or out.parent.resolve() != report.parent.resolve()
    ):
        raise ValueError("Provide sibling .png and .json output paths")
    if any(os.path.lexists(p) for p in (out, report)):
        raise FileExistsError("Refusing to replace existing evidence")


def publish(out, report, png, evidence):
    destinations(out, report)
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
        stage = Path(tmp)
        pic, doc = stage / "capture.png", stage / "capture.json"
        pic.write_bytes(png)
        doc.write_text(json.dumps(evidence, indent=2, sort_keys=True) + "\n")
        os.link(pic, out)
        try:
            os.link(doc, report)  # Completion marker; refuse races / overwrites.
        except OSError:
            if out.is_file() and pic.samefile(out):
                out.unlink()
            raise


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--report", type=Path)
    ap.add_argument("--receive", type=Path, help=argparse.SUPPRESS)
    args = ap.parse_args()
    try:
        if args.receive is not None:
            receive(args.receive)
            return 0
        if args.out is None or args.report is None:
            ap.error("both --out PNG and --report JSON are required")
        destinations(args.out, args.report)
        with tempfile.TemporaryDirectory(prefix="duk-public-camera-") as tmp:
            png, evidence = capture(Path(tmp))
        publish(args.out, args.report, png, evidence)
        print(json.dumps(evidence, sort_keys=True))
        return 0
    except (
        OSError,
        ValueError,
        RuntimeError,
        ImportError,
        subprocess.SubprocessError,
        queue.Empty,
    ) as exc:
        print(f"Public Gazebo camera failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
