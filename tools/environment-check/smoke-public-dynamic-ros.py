#!/usr/bin/env python3
"""Check the actual one-way Jazzy bridges on a freely falling public four-bar.

Four independent subscriptions in one observer process, separate from bridge,
world controller and paused server. No logging/replaying pose files as ROS.
The controller must also pass the original native motion/closure check.
"""

import importlib.util
import json
import math
import os
import re
import subprocess
import sys
import time
from contextlib import contextmanager
from pathlib import Path

from scipy.spatial.transform import Rotation

spec = importlib.util.spec_from_file_location(
    "floating", Path(__file__).with_name("smoke-public-gazebo-floating-loop.py")
)
floating = importlib.util.module_from_spec(spec)
spec.loader.exec_module(floating)
loop, h = floating.loop, floating.loop.h
TICK, END, MODEL, WORLD = loop.TICK, floating.END, loop.MODEL, loop.WORLD
GRID = frozenset(range(TICK, END + 1, TICK))
CLOCK = f"/world/{WORLD}/clock"
EDGES = {(WORLD, MODEL), *((MODEL, f"{MODEL}/{n}") for n in loop.NAMES)}
ROUTES = [
    (CLOCK, "gz.msgs.Clock", "/clock", "rosgraph_msgs/msg/Clock"),
    (loop.TOPIC, "gz.msgs.Pose_V", "/tf", "tf2_msgs/msg/TFMessage"),
]
PUBLIC_SCOPE = (
    "one public floating four-bar; same-run dynamic TF and clock conversion only; "
    "no robot CAD, controller tracking, hardware, active balance, or contact validation"
)


def nanoseconds(sec, ns):
    if type(sec) is not int or type(ns) is not int or sec < 0 or not 0 <= ns < 10**9:
        raise ValueError("invalid source time")
    result = sec * 10**9 + ns
    if result > END or result % 1_000_000:
        raise ValueError(f"off physics time lattice: {result}")
    return result


def components(p, q):
    u = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    if not all(math.isfinite(x) for x in u) or abs(math.hypot(*u[3:]) - 1) > 1e-6:
        raise ValueError("invalid transform components")
    return u


def native_packet(msg):
    # Stock Harmonic sets per-Pose frame pairs and stamps, not a shared world
    # parent. Verify the full native packet before converting any frame names.
    ns, _ = loop.unpack(msg)
    edges = {
        tuple(k.replace("::", "/") for k in loop._frames(p.header)): components(
            p.position, p.orientation
        )
        for p in msg.pose
    }
    if edges.keys() != EDGES:
        raise ValueError("native frame mapping mismatch")
    return ns, edges


def ros_packet(msg):
    if len(msg.transforms) != len(EDGES):
        raise ValueError("incomplete ROS transform packet")
    result, times = {}, set()
    for tf in msg.transforms:
        stamp = tf.header.stamp
        times.add(nanoseconds(stamp.sec, stamp.nanosec))
        key = (tf.header.frame_id, tf.child_frame_id)
        if key not in EDGES or key in result:
            raise ValueError("unexpected ROS frame or duplicate")
        result[key] = components(tf.transform.translation, tf.transform.rotation)
    if len(times) != 1:
        raise ValueError("mixed ROS source times")
    return times.pop(), result


class Evidence:
    """Four bounded, independent histories; no nearest-time or interpolation."""

    def __init__(self):
        self.clocks = {"ros": set(), "gz": set()}
        self.poses = {"ros": {}, "gz": {}}
        self.last = {}
        self.error = None

    def add(self, side, ns, poses=None):
        if not 0 <= ns <= END or ns % 1_000_000:
            raise ValueError("not an experiment source stamp")
        kind = "clock" if poses is None else "pose"
        key = (side, kind)
        prev = self.last.get(key, -1)
        if ns < prev or (kind == "pose" and ns == prev):
            raise ValueError(f"duplicate pose or regressed {side} {kind} epoch")
        self.last[key] = ns
        if poses is None:
            if ns == 0 or ns in GRID:
                self.clocks[side].add(ns)  # clocks may repeat while paused
        elif ns in GRID:
            if poses.keys() != EDGES:
                raise ValueError("wrong transform roster")
            self.poses[side][ns] = poses

    def complete(self):
        return all(times == GRID | {0} for times in self.clocks.values()) and all(
            items.keys() == GRID for items in self.poses.values()
        )

    def score(self):
        if self.error or not self.complete():
            raise ValueError(
                f"incomplete or invalid exact clock/pose grid: {self.error}"
            )
        heights, angles, position_delta, q_delta = [], [], [], []
        for ns in sorted(GRID):
            gz, ros = self.poses["gz"][ns], self.poses["ros"][ns]
            for k in EDGES:
                a, b = gz[k], ros[k]
                position_delta.append(math.dist(a[:3], b[:3]))
                q_delta.append(
                    max(abs(x - y) for x, y in zip(a[3:], b[3:], strict=True))
                )
                # The stock converter copies all seven doubles directly. Reject
                # even a sign-changed quaternion: check the converter, not merely
                # geometric equivalence of two different payloads.
                if a != b:
                    raise ValueError(
                        f"bridged transform differs at exact stamp {ns}: {k}"
                    )
            model = ros[WORLD, MODEL]
            pbase = ros[MODEL, MODEL + "/base_link"]
            heights.append(model[2] + Rotation.from_quat(model[3:]).apply(pbase[:3])[2])
            a, b = [
                Rotation.from_quat(ros[MODEL, MODEL + "/" + n][3:])
                for n in ("link_1", "link_2")
            ]
            angles.append((a.inv() * b).as_rotvec()[1])
        drop = float(min(heights[:2]) - max(heights[-2:]))
        j = floating.REST_END // TICK
        sweep = float(min(angles[-2:]) - max(angles[j - 2 : j]))
        if drop < floating.DROP_MIN or sweep < floating.SWEEP_MIN:
            raise ValueError(
                f"ROS state did not show the required fall/articulation: {drop}/{sweep}"
            )
        return {
            "first_ns": min(GRID),
            "last_ns": max(GRID),
            "period_ns": TICK,
            "matched_source_ticks": len(GRID),
            "independently_observed_zero_clock_on_both_buses": True,
            "edges_per_tf_message": len(EDGES),
            "matched_transform_pairs": len(position_delta),
            "max_edge_translation_error_m": max(position_delta),
            "max_edge_quaternion_component_error": max(q_delta),
            "ros_world_base_supported_drop_m": drop,
            "ros_signed_internal_hinge_sweep_rad": sweep,
            "required_ros_drop_m": floating.DROP_MIN,
            "required_ros_sweep_rad": floating.SWEEP_MIN,
            "timestamp_basis": "per-transform source header, native clock.sim, ROS Clock.clock, exact integer ns; not arrival times",
            "comparison": "all XYZ and XYZW components equal on each named parent-child edge; no resampling",
        }


def bridge_config():
    return [
        dict(
            gz_topic_name=gz,
            gz_type_name=gt,
            ros_topic_name=ros,
            ros_type_name=rt,
            lazy=False,
            direction="GZ_TO_ROS",
            publisher_queue=256,
        )
        for gz, gt, ros, rt in ROUTES
    ]


def ros_environment(partition):
    if not re.fullmatch(r"duk_pose_[0-9a-f]{32}", partition):
        raise ValueError("private run partition needed")
    # Called in the disposable observer before DDS or Gazebo is initialized.
    for key in tuple(os.environ):
        if key.startswith(("FASTDDS_", "FASTRTPS_", "RMW_FASTRTPS_", "ROS_SECURITY_")):
            os.environ.pop(key)
    for key in (
        "ROS2_EASY_MODE",
        "ROS_STATIC_PEERS",
        "ROS_LOCALHOST_ONLY",
        "ROS_DISCOVERY_SERVER",
        "ROS_SUPER_CLIENT",
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        "FASTDDS_DEFAULT_PROFILES_FILE",
        "CYCLONEDDS_URI",
        "RMW_IMPLEMENTATION",
    ):
        os.environ.pop(key, None)
    os.environ.update(
        ROS_DOMAIN_ID=str(50 + int(partition[-8:], 16) % 50),
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
        RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
        SKIP_DEFAULT_XML="1",
    )


@contextmanager
def child(cmd, env, log):
    # Do NOT start a new session here: grandchildren remain in the outer
    # harness's killable observer process group even on an abrupt failure.
    with log.open("xb") as stream:
        proc = subprocess.Popen(cmd, env=env, stdout=stream, stderr=subprocess.STDOUT)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    proc.kill()
            proc.wait(timeout=3)


def endpoints(gz, ros, subscriptions, name):
    ids = []
    for (source, gt, target, rt), sub in zip(ROUTES, subscriptions, strict=True):
        gp, gs = gz.topic_info(source)
        rp = ros.get_publishers_info_by_topic(target)
        if len(gp) > 1 or len(rp) > 1:
            raise ValueError(f"multiple publishers on {source} / {target}")
        # Graph-visible local raw witness + remote typed bridge reader. The
        # ROS publisher alone can precede Gazebo subscriber discovery. A
        # third native pose reader is expected while the controller runs.
        if not gp or not rp or sum(s.msg_type_name == gt for s in gs) < 2:
            return None
        p = rp[0]
        if gp[0].msg_type_name != gt or (
            p.node_name,
            p.node_namespace,
            p.topic_type,
        ) != (name, "/", rt):
            raise ValueError(f"unexpected topic publisher: {source} / {target}")
        gid = bytes(p.endpoint_gid)
        if not any(gid):
            raise ValueError("unidentified endpoint")
        # Transport13 Node.cc passes literal "unused" for the advertised
        # control address; never treat ctrl as a Gazebo publisher identity.
        # Isolation, a unique typed source and the matching live content are
        # our evidence on the Gazebo side, not per-message authentication.
        ids.append(gid)
        if sub.get_publisher_count() != 1:
            return None
    if len(set(ids)) != len(ids):
        raise ValueError("duplicate ROS publisher endpoint identities")
    return tuple(ids)


def package_versions(deadline):
    names = ("ros-jazzy-ros-gz-bridge", "ros-jazzy-rclpy", "ros-jazzy-rmw-fastrtps-cpp")
    raw = h.output(
        [
            "dpkg-query",
            "-W",
            "-f=${Package}\\t${db:Status-Status}\\t${Version}\\n",
            *names,
        ],
        os.environ,
        deadline,
    )
    parsed = {}
    for row in raw.splitlines():
        fields = row.split("\t")
        if (
            len(fields) != 3
            or fields[1] != "installed"
            or fields[0] in parsed
            or not fields[2]
        ):
            raise ValueError("unexpected bridge package status")
        parsed[fields[0]] = fields[2]
    if set(parsed) != set(names):
        raise ValueError("missing or unexpected bridge packages")
    return parsed


def observe(deadline):
    # Leave time to tear down descendants and surface the actual diagnostic
    # through the outer server watchdog.
    deadline -= 3.0
    partition = os.environ["GZ_PARTITION"]
    ros_environment(partition)
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from gz.msgs10.clock_pb2 import Clock as GzClock
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node, SubscribeOptions
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.utilities import get_rmw_implementation_identifier
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage

    tmp = Path(os.environ["GZ_HOMEDIR"])
    drive = tmp / "drive"
    drive.mkdir(mode=0o700)
    name = "public_bridge_" + partition[-32:]
    config = tmp / "bridge.yaml"
    # JSON is a YAML subset (the bridge expects an array of maps).
    config.write_text(json.dumps(bridge_config()))
    cmd = [
        str(
            Path(get_package_prefix("ros_gz_bridge"))
            / "lib/ros_gz_bridge/parameter_bridge"
        ),
        "--ros-args",
        "-r",
        "__node:=" + name,
        "-p",
        "config_file:=" + str(config),
        "-p",
        "override_timestamps_with_wall_time:=false",
    ]
    evidence = Evidence()
    gz = Node()

    def callback(fn):
        def accept(blob, _info):
            if evidence.error is not None:
                return
            try:
                if not 0 < len(blob) <= 65536:
                    raise ValueError("invalid Gazebo packet size")
                fn(blob)
            except Exception as e:
                evidence.error = str(e)

        return accept

    def gz_clock(blob):
        msg = GzClock.FromString(blob)
        if not msg.HasField("sim"):
            raise ValueError("native clock lacks sim time")
        evidence.add("gz", nanoseconds(msg.sim.sec, msg.sim.nsec))

    def gz_pose(blob):
        msg = Pose_V.FromString(blob)
        ns, table = native_packet(msg)
        evidence.add("gz", ns, table)

    for (topic, typ, _, _), fn in zip(ROUTES, (gz_clock, gz_pose), strict=True):
        if not gz.subscribe_raw(topic, callback(fn), typ, SubscribeOptions()):
            raise RuntimeError("native subscription failed: " + topic)
    rclpy.init(args=[])
    if get_rmw_implementation_identifier() != "rmw_fastrtps_cpp":
        rclpy.try_shutdown()
        raise RuntimeError("expected Jazzy Fast DDS RMW")
    ros = rclpy.create_node("public_witness_" + partition[-32:])
    try:

        def on_clock(msg):
            evidence.add("ros", nanoseconds(msg.clock.sec, msg.clock.nanosec))

        def on_tf(msg):
            ns, poses = ros_packet(msg)
            evidence.add("ros", ns, poses)

        qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.RELIABLE)
        subs = [
            ros.create_subscription(Clock, "/clock", on_clock, qos),
            ros.create_subscription(TFMessage, "/tf", on_tf, qos),
        ]

        def spin():
            if time.monotonic() >= deadline:
                counts = {
                    name: [len(evidence.clocks[name]), len(evidence.poses[name])]
                    for name in ("gz", "ros")
                }
                raise TimeoutError(
                    f"missing clock/pose evidence (need 41/40 for each bus): {counts}"
                )
            rclpy.spin_once(ros, timeout_sec=min(0.03, h.remaining(deadline)))
            if evidence.error:
                raise ValueError("invalid native stream: " + evidence.error)

        blog, dlog = tmp / "bridge.log", tmp / "control.log"
        with child(cmd, os.environ, blog) as bridge:
            while True:
                h.assert_running(bridge, "one-way bridge", blog)
                spin()
                if all(0 in v for v in evidence.clocks.values()):
                    ids = endpoints(gz, ros, subs, name)
                    if ids:
                        break
            # The controller uses the already-running server, not a second world.
            # It checks the native force/closure sequence and source pose motion.
            control = [
                sys.executable,
                str(Path(floating.__file__).resolve()),
                "--observe",
                str(drive / "metrics.json"),
                "--timeout",
                str(h.remaining(deadline)),
            ]
            with child(control, dict(os.environ, GZ_HOMEDIR=str(drive)), dlog) as proc:
                next_check = 0
                while True:
                    h.assert_running(bridge, "one-way bridge", blog)
                    if proc.poll() not in (None, 0):
                        h.assert_running(proc, "native controller", dlog)
                    spin()
                    now = time.monotonic()
                    if now >= next_check or (proc.poll() == 0 and evidence.complete()):
                        if endpoints(gz, ros, subs, name) != ids:
                            raise ValueError(
                                "bridge or native discovery changed during run"
                            )
                        if proc.poll() == 0 and evidence.complete():
                            break
                        next_check = now + 0.25
                report = json.loads((drive / "metrics.json").read_text())
                report["ros_gazebo_witness"] = {
                    **evidence.score(),
                    "routes": bridge_config(),
                    "ros_domain_id": int(os.environ["ROS_DOMAIN_ID"]),
                    "gazebo_partition": partition,
                    "discovery_range": os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"],
                    "provenance": "fresh local run; unique typed publishers checked before/during/after; graph checks not sender authentication",
                    "rmw_implementation": get_rmw_implementation_identifier(),
                    "bridge_debian_packages": package_versions(deadline),
                }
                return report
    finally:
        ros.destroy_node()
        rclpy.try_shutdown()


def run(out, timeout=100):
    return loop.run(
        out,
        timeout,
        build=floating.world_bytes,
        observer_script=__file__,
        schema="duk.public.dynamic-ros-bridge.v1",
        scope=PUBLIC_SCOPE,
    )


if __name__ == "__main__":
    loop.main(
        run_fn=run,
        observe_fn=observe,
        description=__doc__,
        success="Saved public native ROS/Gazebo dynamic comparison:",
    )
