#!/usr/bin/env python3
"""Verify a running R42 CAD reference in Gazebo Harmonic and its ROS 2 bridge.

Start r42.launch.py beforehand in the same ROS domain and Gazebo partition.
This read-only smoke test cannot verify closed-loop dynamics or hardware.
"""

import argparse
import hashlib
import json
import math
import subprocess
import sys
import tempfile
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from threading import Lock
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree as ET

WORLD = "duk_r42_world"
MODEL = "duk_r42"
REFERENCE = "/duk/r42/reference"
GZ_CLOCK = f"/world/{WORLD}/clock"
TOL = 1e-6
SCENE_SERVICE = f"/world/{WORLD}/scene/info"
SCENE_MAGIC = b"DUK-SCENE-1\x00"
SCENE_MAX_BYTES = 8 * 1024 * 1024
SCENE_UNAVAILABLE = 3


def source_reference(cad):
    path = cad / "fixture-tree.urdf"
    raw = path.read_bytes()
    tree = ET.fromstring(raw)
    meshes = {}
    mesh_dir = (cad / "meshes").resolve(strict=True)
    for link in tree.findall("link"):
        visual = link.find("visual")
        mesh = visual.find("geometry/mesh")
        if not reference_visual(visual, mesh):
            raise ValueError("Expected an unshifted R42 CAD visual at metre scale")
        asset = (cad / mesh.attrib["filename"]).resolve(strict=True)
        if not asset.is_relative_to(mesh_dir) or not asset.is_file():
            raise ValueError("Expected an R42 mesh inside the source package")
        meshes[link.attrib["name"]] = asset
    parents = {"base_link": ("world", (0.0, 0.0, 0.0))}
    for joint in tree.findall("joint"):
        origin = joint.find("origin")
        if any(float(a) != 0.0 for a in origin.get("rpy", "0 0 0").split()):
            raise ValueError(
                "This verifier accepts only the R42 zero-rotation CAD reference"
            )
        parents[joint.find("child").attrib["link"]] = (
            joint.find("parent").attrib["link"],
            tuple(map(float, origin.attrib["xyz"].split())),
        )
    expected = {"base_link"} | {
        f"{side}_{body}"
        for side in ("left", "right")
        for body in ("ab", "bc", "cd", "wheel")
    }
    if set(meshes) != expected or set(parents) != expected:
        raise ValueError("Unexpected R42 CAD link set")
    xyz = {"world": (0.0, 0.0, 0.0)}
    for _ in range(len(parents)):
        for child, (parent, relative) in parents.items():
            if parent in xyz:
                xyz[child] = tuple(
                    a + b for a, b in zip(xyz[parent], relative, strict=True)
                )
    if not expected <= set(xyz):
        raise ValueError("Disconnected CAD reference tree")
    return hashlib.sha256(raw).hexdigest(), meshes, parents, xyz


def identity(q):
    return (
        all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w))
        and max(abs(q.x), abs(q.y), abs(q.z), abs(abs(q.w) - 1)) < TOL
    )


def coordinates(p):
    return p.x, p.y, p.z


def reference_visual(visual, mesh):
    if mesh is None:
        return False
    origin = visual.find("origin")
    coords = (
        []
        if origin is None
        else [
            tuple(map(float, origin.get(key, "0 0 0").split()))
            for key in ("xyz", "rpy")
        ]
    )
    return all(p == (0.0, 0.0, 0.0) for p in coords) and tuple(
        map(float, mesh.get("scale", "1 1 1").split())
    ) == (1.0, 1.0, 1.0)


def is_source_mesh(uri, expected):
    """The same basename from another CAD revision is not the same asset."""
    parsed = urlparse(uri)
    if parsed.scheme not in ("", "file") or parsed.netloc not in ("", "localhost"):
        return False
    path = Path(unquote(parsed.path))
    return path.is_absolute() and path.resolve() == expected


def check_scene(scene, meshes, xyz):
    match = [model for model in scene.model if model.name == MODEL]
    if len(match) != 1:
        raise ValueError("Gazebo live scene does not contain exactly one duk_r42 model")
    model = match[0]
    if (
        not identity(model.pose.orientation)
        or not math.dist(coordinates(model.pose.position), xyz["world"]) <= TOL
    ):
        raise ValueError("Unexpected root pose in Gazebo scene")
    links = {link.name: link for link in model.link}
    if len(model.link) != len(meshes) or links.keys() != meshes.keys():
        raise ValueError("Gazebo live scene link names do not match the CAD source")
    max_error = 0.0
    for name, link in links.items():
        error = math.dist(coordinates(link.pose.position), xyz[name])
        if not identity(link.pose.orientation) or not error <= TOL:
            raise ValueError(f"Gazebo reference link pose mismatch: {name}")
        max_error = max(max_error, error)
        if len(link.visual) != 1:
            raise ValueError(f"Expected one CAD visual in live scene for {name}")
        visual = link.visual[0]
        if visual.HasField("pose") and (
            not identity(visual.pose.orientation)
            or not math.dist(coordinates(visual.pose.position), (0, 0, 0)) <= TOL
        ):
            raise ValueError(f"Unexpected CAD visual offset in live scene: {name}")
        mesh = visual.geometry.mesh
        if (
            not is_source_mesh(mesh.filename, meshes[name])
            or not math.dist(coordinates(mesh.scale), (1, 1, 1)) <= TOL
        ):
            raise ValueError(f"Gazebo mesh filename or SI scale mismatch: {name}")
    return max_error


def check_description(text, meshes, parents):
    try:
        root = ET.fromstring(text)
    except ET.ParseError:
        return False
    links = root.findall("link")
    found = {link.get("name"): link for link in links}
    if (
        root.tag != "robot"
        or root.get("name") != "duk_r42_reference"
        or len(found) != len(links)
        or set(found) != {"world", *meshes}
    ):
        return False
    joints = root.findall("joint")
    if len(joints) != len(parents):
        return False
    joint_names = [joint.get("name", "") for joint in joints]
    if len(set(joint_names)) != len(joint_names) or not all(
        name.strip() for name in joint_names
    ):
        return False
    seen = set()
    for joint in joints:
        parent, child = joint.find("parent"), joint.find("child")
        name = child.get("link") if child is not None else None
        if (
            joint.get("type") != "fixed"
            or name not in parents
            or name in seen
            or parent is None
            or len(joint.findall("parent")) != 1
            or len(joint.findall("child")) != 1
        ):
            return False
        expected_parent, expected_xyz = parents[name]
        origin = joint.find("origin")
        if parent.get("link") != expected_parent or len(joint.findall("origin")) > 1:
            return False
        try:
            xyz, rpy = (
                tuple(map(float, origin.get(key, "0 0 0").split()))
                if origin is not None
                else (0.0, 0.0, 0.0)
                for key in ("xyz", "rpy")
            )
        except ValueError:
            return False
        if (
            len(xyz) != 3
            or not math.dist(xyz, expected_xyz) <= TOL
            or rpy != (0.0, 0.0, 0.0)
        ):
            return False
        seen.add(name)
    for link, asset in meshes.items():
        visuals = found[link].findall("visual")
        if len(visuals) != 1:
            return False
        visual = visuals[0]
        mesh = visual.find("geometry/mesh")
        if not reference_visual(visual, mesh) or not is_source_mesh(
            mesh.get("filename", ""), asset
        ):
            return False
    return True


def record_clock(buffer, peer, sec, nanosec):
    """Record a stamp and report whether it invalidated both windows."""
    if not 0 <= nanosec < 1_000_000_000:
        return False
    stamp = sec * 1_000_000_000 + nanosec
    reset = bool(buffer and stamp < buffer[-1])
    if reset:
        buffer.clear()
        peer.clear()
    if not buffer or stamp > buffer[-1]:
        buffer.append(stamp)
    return reset


def _scene_worker():
    """One fixed read-only service request, WITHOUT any subscriber in this process."""
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.scene_pb2 import Scene
    from gz.transport13 import Node

    transport = Node()
    ok, scene = transport.request(SCENE_SERVICE, Empty(), Empty, Scene, 2200)
    if not ok:
        return SCENE_UNAVAILABLE
    raw = scene.SerializeToString()
    if not 0 < len(raw) <= SCENE_MAX_BYTES:
        raise ValueError("Empty or oversized Gazebo scene response")
    # Frame the binary reply: library logs, truncation or extra bytes are not
    # evidence. No scene is printed in the user's console or CI logs.
    sys.stdout.buffer.write(SCENE_MAGIC + len(raw).to_bytes(4, "big") + raw)
    sys.stdout.buffer.flush()
    return 0


def _isolated_scene(budget, scene_type):
    """Return (Scene or None, status). Bound an unresponsive native request."""
    if not math.isfinite(budget) or budget <= 0:
        return None, "deadline"
    with tempfile.TemporaryFile() as received:
        try:
            worker = subprocess.run(
                [sys.executable, str(Path(__file__).resolve()), "--read-live-scene"],
                stdin=subprocess.DEVNULL,
                stdout=received,
                timeout=min(4.0, budget),
                check=False,
            )
        except subprocess.TimeoutExpired:
            # subprocess.run kills and reaps this child. The Gazebo server is
            # independent; a wall timeout does not become any kind of pass.
            return None, "helper wall timeout"
        if worker.returncode == SCENE_UNAVAILABLE:
            return None, "service not ready"
        if worker.returncode != 0:
            raise RuntimeError(
                f"Isolated Gazebo scene helper exited {worker.returncode}"
            )
        received.seek(0)
        header = received.read(len(SCENE_MAGIC) + 4)
        n = int.from_bytes(header[len(SCENE_MAGIC) :], "big")
        if (
            len(header) != len(SCENE_MAGIC) + 4
            or not header.startswith(SCENE_MAGIC)
            or not 0 < n <= SCENE_MAX_BYTES
        ):
            raise ValueError("Invalid isolated Gazebo scene response header")
        raw = received.read(n + 1)
    if len(raw) != n:
        raise ValueError("Incomplete or contaminated isolated Gazebo scene response")
    scene = scene_type()
    scene.ParseFromString(raw)
    return scene, "received"


def run(cad, timeout):
    import rclpy
    from gz.msgs10.clock_pb2 import Clock as GazeboClock
    from gz.msgs10.scene_pb2 import Scene
    from gz.transport13 import Node as GazeboNode
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    source_hash, meshes, parents, xyz = source_reference(cad)
    rclpy.init()
    node = rclpy.create_node("duk_r42_gazebo_verifier")
    ros_clocks = deque(maxlen=1024)
    gz_clocks = deque(maxlen=1024)
    clock_lock = Lock()
    clock_generation = 0
    verified_edges = set()
    received_urdf = False

    def on_time(msg):
        nonlocal clock_generation
        with clock_lock:
            clock_generation += record_clock(
                ros_clocks, gz_clocks, msg.clock.sec, msg.clock.nanosec
            )

    def on_gazebo_time(msg):
        nonlocal clock_generation
        if msg.HasField("sim"):
            with clock_lock:
                clock_generation += record_clock(
                    gz_clocks, ros_clocks, msg.sim.sec, msg.sim.nsec
                )

    def on_description(msg):
        nonlocal received_urdf
        received_urdf = check_description(msg.data, meshes, parents)

    def on_transforms(msg):
        for tf in msg.transforms:
            child = tf.child_frame_id
            if child not in parents:
                continue
            parent, delta = parents[child]
            if (
                tf.header.frame_id == parent
                and identity(tf.transform.rotation)
                and math.dist(coordinates(tf.transform.translation), delta) <= TOL
            ):
                verified_edges.add(child)
            else:
                raise ValueError(f"Reference TF differs from source CAD: {child}")

    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    clock_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    subscriptions = []
    try:
        subscriptions.extend(
            [
                node.create_subscription(Clock, "/clock", on_time, clock_qos),
                node.create_subscription(
                    String, f"{REFERENCE}/robot_description", on_description, durable
                ),
                node.create_subscription(
                    TFMessage, f"{REFERENCE}/tf_static", on_transforms, durable
                ),
            ]
        )
        transport = GazeboNode()
        if not transport.subscribe(GazeboClock, GZ_CLOCK, on_gazebo_time):
            raise RuntimeError(f"Could not subscribe to Gazebo clock {GZ_CLOCK}")
        matched_clocks = []
        scene_status = "not attempted"
        pending_scene = None
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if not received_urdf or verified_edges != set(parents):
                continue
            with clock_lock:
                advancing_ros_clock = len(ros_clocks) >= 2
            if not advancing_ros_clock:
                matched_clocks = []
                continue
            publishers = node.get_publishers_info_by_topic("/clock")
            if not publishers:
                continue
            if [(p.node_namespace, p.node_name) for p in publishers] != [
                ("/duk/r42", "r42_clock_bridge")
            ]:
                raise ValueError(
                    "Expected one isolated /clock publisher: /duk/r42/r42_clock_bridge"
                )
            # Jazzy does not expose the publisher GID of each Python subscription
            # sample. Confirm observed clock agreement, not sender identity.
            with clock_lock:
                gz_snapshot = set(gz_clocks)
                matched_clocks = [t for t in ros_clocks if t in gz_snapshot]
                generation = clock_generation
            if len(matched_clocks) < 2:
                continue
            # The direct clock subscriber must keep running through the scene
            # check so a clock reset can invalidate it. Do not issue a blocking
            # native service request from the Python process serving that callback.
            if pending_scene is None:
                scene, scene_status = _isolated_scene(
                    deadline - time.monotonic(), Scene
                )
                if scene is None:
                    continue
                error = check_scene(scene, meshes, xyz)
                with clock_lock:
                    if generation == clock_generation:
                        # spin_once does not run while the child is queried.
                        # Do not pass on an old ROS window: only accept clocks
                        # newer than either stream at the end of the scene read.
                        pending_scene = (
                            generation,
                            max(ros_clocks[-1], gz_clocks[-1]),
                            error,
                        )
                        scene_status = "received; awaiting fresh matching clocks"
                continue
            scene_generation, cutoff, error = pending_scene
            with clock_lock:
                if scene_generation != clock_generation:
                    pending_scene = None
                    matched_clocks = []
                    scene_status = "clock reset; scene discarded"
                    continue
                if matched_clocks[-2] <= cutoff:
                    continue
                if time.monotonic() >= deadline:
                    break
            return {
                "result": "pass",
                "scope": "live ROS 2 + Gazebo static reference to the supplied source only",
                "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                "model": MODEL,
                "world": WORLD,
                "scene_service": SCENE_SERVICE,
                "source_urdf_sha256": source_hash,
                "clock_samples_ns": matched_clocks[-2:],
                "gazebo_clock_topic": GZ_CLOCK,
                "reference_tf_edges": len(verified_edges),
                "cad_visual_meshes": len(meshes),
                "max_reference_link_origin_error_m": error,
                "position_tolerance_m": TOL,
            }
        raise RuntimeError(
            f"Timed out waiting for live ROS/Gazebo evidence: advancing_clock={len(ros_clocks) >= 2}, matching_clock_samples={len(matched_clocks)}, CAD_description={received_urdf}, TF={len(verified_edges)}/{len(parents)}, scene={scene_status}. Confirm matching ROS_DOMAIN_ID and GZ_PARTITION."
        )
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--cad-dir",
        type=Path,
        required=True,
    )
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument(
        "--out", type=Path, help="Optional new JSON result file; never overwritten"
    )
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")
    if args.out is not None and args.out.exists():
        parser.error("--out already exists; choose a fresh evidence path")
    payload = json.dumps(run(args.cad_dir, args.timeout), indent=2, allow_nan=False)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x", encoding="utf-8") as stream:
            stream.write(payload + "\n")
    print(payload)


if __name__ == "__main__":
    if sys.argv[1:] == ["--read-live-scene"]:
        sys.exit(_scene_worker())
    main()
