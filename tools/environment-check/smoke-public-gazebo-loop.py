#!/usr/bin/env python3
"""Native Gazebo Harmonic loop positive + detached negative control, not a DUK model.

Offline after install. No upstream launcher, controller, mesh or model lookup.
The vendored model and license are byte-for-byte from srmainwaring/ros2_closed_loop_demo
at UPSTREAM, paths ros2_closed_loop_demo_description/models/closed_loop_demo/model.sdf
and LICENSE. Gravity acts throughout. This validates this one anchored fixture only.
"""

import argparse
import hashlib
import importlib.util
import json
import math
import os
import re
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/validation"))
from r42_gazebo_poses import _frames, _stamp_ns, _transform  # noqa: E402

spec = importlib.util.spec_from_file_location(
    "public_harmonic", Path(__file__).with_name("smoke-public-moving-poses.py")
)
h = importlib.util.module_from_spec(spec)
spec.loader.exec_module(h)
UPSTREAM = "8c0d7550e0ff333ed088cdece67d9ef754b7de1e"
SRC = ROOT / "robot/simulation/worlds/public-loop-upstream"
HASHES = {
    "model.sdf": "3f51a031b6837ced716cbbf18c1d92bee6b31e77080921364a51edc604f1fc4e",
    "LICENSE": "84196621b0f615a83cb6a84af04630f1b44d50aba2edc155dd337ee59d331919",
}
WORLD, MODEL = "duk_loop_bench", "closed_loop_demo_model"
TOPIC = f"/world/{WORLD}/model/{MODEL}/pose"
STATE = "/loop/state"
NAMES = {"base_link", "link_0", "link_1", "link_2", "link_3", "link_4", "dummy_link"}
TICK = 10_000_000  # nanoseconds; 100 Hz observations of 1 ms physics
CLOSED = range(3 * TICK, 20 * TICK + 1, TICK)
OPEN = range(21 * TICK, 60 * TICK + 1, TICK)
POS_MAX, ANG_MAX, MIN_SWEEP, MIN_SEPARATION = 0.005, 0.035, 0.02, 0.02


def world_bytes():
    blobs = {name: (SRC / name).read_bytes() for name in HASHES}
    for name, expected in HASHES.items():
        if hashlib.sha256(blobs[name]).hexdigest() != expected:
            raise ValueError(f"wrong pinned upstream {name}")
    root = ET.fromstring(f"""<sdf version="1.9"><world name="{WORLD}">
      <gravity>0 0 -9.81</gravity>
      <physics name="one_ms" type="ignored"><max_step_size>0.001</max_step_size>
        <real_time_factor>0.2</real_time_factor><dart><solver><solver_type>pgs</solver_type>
        </solver></dart></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics">
        <engine><filename>gz-physics-dartsim-plugin</filename></engine></plugin>
      </world></sdf>""")
    model = ET.fromstring(blobs["model.sdf"]).find("model")
    model.set("name", MODEL)  # upstream world instance name; plugin refers to it
    model.append(
        ET.fromstring(f"""<plugin name="gz::sim::systems::PosePublisher"
      filename="gz-sim-pose-publisher-system"><topic>{TOPIC}</topic>
      <publish_model_pose>true</publish_model_pose><publish_link_pose>true</publish_link_pose>
      <use_pose_vector_msg>true</use_pose_vector_msg><static_publisher>false</static_publisher>
      <update_frequency>1000</update_frequency></plugin>""")
    )
    root.find("world").append(model)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def unpack(packet, *, world_frame=False):
    """Require all seven link frames in the same model parent and source epoch."""
    links, stamps = {}, set()
    for p in packet.pose:
        stamps.add(_stamp_ns(p.header))
        parent, child = _frames(p.header)
        if p.name != child or child in links:
            raise ValueError("duplicate or misnamed pose")
        if (parent, child) != (WORLD, MODEL) and not (
            parent == MODEL and child in {f"{MODEL}::{n}" for n in NAMES}
        ):
            raise ValueError("unexpected pose frame")
        links[child] = _transform(p)
    if set(links) != {MODEL, *(f"{MODEL}::{n}" for n in NAMES)} or len(stamps) != 1:
        raise ValueError("incomplete or mixed-time pose packet")
    stamp = stamps.pop()
    if packet.HasField("header") and (
        packet.header.HasField("stamp")
        and _stamp_ns(packet.header) != stamp
        or any(k.key in ("frame_id", "child_frame_id") for k in packet.header.data)
    ):
        raise ValueError("conflicting vector header")
    # All links share the same parent, so their relative geometry is independent
    # of the model's world pose. Do NOT interpret model-frame xyz as world xyz.
    relative = {n: links[f"{MODEL}::{n}"] for n in NAMES}
    if world_frame:
        p, r = links[MODEL]
        return stamp, {n: (p + r.apply(q), r * s) for n, (q, s) in relative.items()}
    return stamp, relative


def metrics(samples, transitions):
    if transitions != ["detached", "attached", "detached"]:
        raise ValueError("missing or unexpected joint state transition")
    if set(samples) != set(range(TICK, OPEN.stop, TICK)):
        raise ValueError("missing or off-lattice source-clock samples")

    def measure(ns):
        bodies = samples[ns]
        p, r = bodies["link_2"]
        q, s = bodies["dummy_link"]
        # Upstream joint C lies 0.25 m along link_2's negative Z axis;
        # both frames have the same nominal orientation.
        gap = np.linalg.norm(q - (p + r.apply([0, 0, -0.25])))
        angle = (r.inv() * s).magnitude()
        # Motion relative to the anchored frame; also measure articulation
        # internal to the four-bar and not just rotation of a rigid loop.
        a = bodies["link_1"][1]
        return float(gap), float(angle), bodies["link_0"][1].inv() * a, a.inv() * r

    held = [measure(t) for t in CLOSED]
    freed = [measure(t) for t in OPEN]
    numbers = [v for row in held + freed for v in row[:2]]

    def supported_sweep(i):
        # Both ends of an excursion need two consecutive observations.
        # A single corrupt link_1 attitude affects both relative rotations.
        rot = [row[i] for row in held]
        dist = [[(a.inv() * b).magnitude() for b in rot] for a in rot]
        return max(
            min(dist[x][y] for x in (a, a + 1) for y in (b, b + 1))
            for a in range(len(rot) - 3)
            for b in range(a + 2, len(rot) - 1)
        )

    sweep = [supported_sweep(i) for i in (2, 3)]
    gap, angle = max(v[0] for v in held), max(v[1] for v in held)
    # At least the final two independent samples must separate: reject a spike.
    separated = min(v[0] for v in freed[-2:])
    if not all(math.isfinite(x) for x in [*numbers, *sweep]):
        raise ValueError("nonfinite mechanism metric")
    if gap > POS_MAX or angle > ANG_MAX or min(sweep) < MIN_SWEEP:
        raise ValueError(
            f"closed loop check failed: gap={gap}, angle={angle}, sweeps={sweep}"
        )
    if separated < MIN_SEPARATION:
        raise ValueError(f"detached negative control did not separate: {separated} m")
    return {
        "commanded_and_observed_states": transitions,
        "pose_topic": TOPIC,
        "state_topic": STATE,
        "sample_period_ns": TICK,
        "closed": {
            "first_ns": CLOSED.start,
            "last_ns": CLOSED[-1],
            "samples": len(held),
            "max_gap_m": gap,
            "max_relative_frame_angle_rad": angle,
            "anchored_arm_sweep_rad": sweep[0],
            "internal_hinge_sweep_rad": sweep[1],
        },
        "detached": {
            "first_ns": OPEN.start,
            "last_ns": OPEN[-1],
            "samples": len(freed),
            "max_gap_m": max(v[0] for v in freed),
            "min_final_two_gaps_m": separated,
        },
        "criteria": {
            "max_closed_gap_m": POS_MAX,
            "max_closed_angle_rad": ANG_MAX,
            "min_each_sweep_rad": MIN_SWEEP,
            "sweep_endpoint_consecutive_samples": 2,
            "min_final_two_open_gaps_m": MIN_SEPARATION,
        },
    }


def observe(deadline, *, world_frame=False, end_ns=OPEN[-1], excitation=None):
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.transport13 import Node, SubscribeOptions

    node = Node()
    samples, states, errors = {}, [], []
    last_ns = 0

    def receiver(topic, cls):
        def callback(raw, _info):
            nonlocal last_ns
            if errors:
                return
            try:
                if not 0 < len(raw) <= 65536:
                    raise ValueError("invalid raw packet size")
                msg = cls.FromString(raw)
                if topic == STATE:
                    if msg.data not in ("attached", "detached") or len(states) >= 8:
                        raise ValueError("unexpected state message")
                    states.append(msg.data)
                else:
                    # Ignore intermediate solver ticks but never manufacture or
                    # interpolate missing 10 ms observations. Validate the exact
                    # source header/parent of every retained measurement.
                    ns = _stamp_ns(msg.pose[0].header)
                    if ns <= last_ns or ns % 1_000_000 or ns > end_ns:
                        raise ValueError(f"unexpected source tick {ns} after {last_ns}")
                    if ns % TICK == 0 or ns <= 3_000_000:
                        _, poses = unpack(msg, world_frame=world_frame)
                        if ns % TICK == 0:
                            samples[ns] = poses
                    last_ns = ns
            except Exception as exc:
                errors.append(str(exc))

        return callback

    topics = [(TOPIC, Pose_V), (STATE, StringMsg)]
    for topic, cls in topics:
        if not node.subscribe_raw(
            topic, receiver(topic, cls), cls.DESCRIPTOR.full_name, SubscribeOptions()
        ):
            raise RuntimeError("cannot subscribe to " + topic)
    pubs = {s: node.advertise("/loop/" + s, Empty) for s in ("attach", "detach")}

    if excitation is not None:
        pubs.update(excitation.advertise(node))

    def until(predicate, label):
        while True:
            if errors:
                raise ValueError(errors[0])
            if predicate():
                return
            if time.monotonic() >= deadline:
                raise TimeoutError("timed out waiting for " + label)
            time.sleep(0.01)

    def advertised():
        for topic, cls in topics:
            advertised, _ = node.topic_info(topic)
            if (
                len(advertised) != 1
                or advertised[0].msg_type_name != cls.DESCRIPTOR.full_name
            ):
                return False
        return all(pub.has_connections() for pub in pubs.values()) and (
            excitation is None or excitation.unique_source(node)
        )

    until(advertised, "unique pose/state publishers and connected command subscribers")

    def step(count, target):
        reply = h.output(
            [
                "gz",
                "service",
                "-s",
                f"/world/{WORLD}/control",
                "--reqtype",
                "gz.msgs.WorldControl",
                "--reptype",
                "gz.msgs.Boolean",
                "--timeout",
                "5000",
                "--req",
                f"pause: true multi_step: {count}",
            ],
            os.environ,
            deadline,
        )
        if not re.fullmatch(r"data:\s*true", reply):
            raise RuntimeError("world control failed: " + reply[:120])
        until(lambda: last_ns >= target, f"pose stamp {target}; last={last_ns}")
        if last_ns != target:
            raise ValueError("sim did not halt on the declared step")

    def transition(command, expected, count, target):
        start = len(states)
        if not pubs[command].publish(Empty()):
            raise RuntimeError("command publication failed: " + command)
        step(count, target)
        until(lambda: len(states) > start, expected)
        if states[start:] != [expected]:
            raise ValueError(f"unexpected transition after {command}: {states[start:]}")
        return expected

    # The startup attached event is not latched. Don't rely on receiving it:
    # actuate and verify both transitions at the start while movement is sub-mm.
    # One physics tick each also works on servers not updating while paused.
    if excitation is not None:
        excitation.command(pubs, 0.0)
    step(1, 1_000_000)
    transitions = [
        transition("detach", "detached", 1, 2_000_000),
        transition("attach", "attached", 1, 3_000_000),
    ]
    state_count = len(states)
    if excitation is not None:
        report = excitation.measure(step, pubs, samples, transitions)
        if len(states) != state_count or not advertised() or errors:
            raise ValueError("floating run: state, source or packet integrity changed")
        return report
    step(197, CLOSED[-1])
    if len(states) != state_count:
        raise ValueError("unexpected state change while measuring closed phase")
    # Require the state transition by 201 ms, BEFORE the first open sample.
    transitions.append(transition("detach", "detached", 1, CLOSED[-1] + 1_000_000))
    state_count = len(states)
    step(399, OPEN[-1])
    if len(states) != state_count:
        raise ValueError("unexpected state transition during detached control")
    if not advertised():
        raise ValueError("source discovery changed during measurement")
    if errors:
        raise ValueError(errors[0])
    return metrics(samples, transitions)


def run(
    out,
    timeout=100,
    *,
    build=world_bytes,
    observer_script=__file__,
    schema="duk.public.gazebo-four-bar.v1",
    plugin_directory=None,
    inspect_native=None,
    scope="public anchored upstream four-bar; not DUK CAD, floating base, contact or controller validation",
):
    if not math.isfinite(timeout) or not 0 < timeout <= 300:
        raise ValueError("timeout must be finite and in (0,300]")
    if not out.parent.is_dir() or os.path.lexists(out):
        raise ValueError("--out must be a new file in an existing directory")
    deadline = time.monotonic() + timeout
    with tempfile.TemporaryDirectory(prefix="duk-public-loop-") as d:
        tmp = Path(d)
        env = h.isolated_env(tmp)
        if plugin_directory is not None:
            env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = os.pathsep.join(
                filter(
                    None, [str(plugin_directory), env.get("GZ_SIM_SYSTEM_PLUGIN_PATH")]
                )
            )
        version = h.versions(env, deadline)
        physics_pkg = "ros-jazzy-gz-physics-vendor"
        installed = h.output(
            ["dpkg-query", "-W", "-f=${db:Status-Status}\\t${Version}", physics_pkg],
            env,
            deadline,
        ).split("\t")
        if len(installed) != 2 or installed[0] != "installed" or not installed[1]:
            raise ValueError("expected installed Jazzy gz-physics vendor")
        version["debian_packages"][physics_pkg] = installed[1]
        sdf = build()
        worldfile = tmp / "world.sdf"
        worldfile.write_bytes(sdf)
        result = tmp / "metrics.json"
        serverlog, obslog = tmp / "server.log", tmp / "observer.log"
        with (
            h.child(["gz", "sim", "-s", str(worldfile)], env, serverlog) as server,
            h.child(
                [
                    sys.executable,
                    str(Path(observer_script).resolve()),
                    "--observe",
                    str(result),
                    "--timeout",
                    str(h.remaining(deadline)),
                ],
                env,
                obslog,
            ) as observer,
        ):
            while observer.poll() is None:
                h.assert_running(server, "server", serverlog)
                time.sleep(min(h.remaining(deadline), 0.05))
            h.assert_running(server, "server", serverlog)
            if observer.returncode:
                h.assert_running(observer, "loop observer", obslog)
            observed = json.loads(result.read_text())
            h.assert_running(server, "server", serverlog)
        if inspect_native is not None:
            # Server has stopped and flushed. Never mix records from different runs.
            observed["native_momentum"] = inspect_native(tmp, version, observed)
    report = dict(
        schema=schema,
        world=WORLD,
        model=MODEL,
        scope=scope,
        fixture_commit=UPSTREAM,
        upstream_sha256=HASHES,
        world_sdf_sha256=hashlib.sha256(sdf).hexdigest(),
        versions=version,
        requested_engine="gz-physics-dartsim-plugin",
        requested_dart_solver="pgs",
        dt_s=0.001,
        gravity_m_s2=[0, 0, -9.81],
        **observed,
    )
    with tempfile.NamedTemporaryFile(mode="w", dir=out.parent) as stream:
        json.dump(report, stream, allow_nan=False, indent=2, sort_keys=True)
        stream.write("\n")
        stream.flush()
        os.link(stream.name, out)


def main(
    *,
    run_fn=run,
    observe_fn=observe,
    description=__doc__,
    success="Saved native public loop positive and detach control:",
):
    p = argparse.ArgumentParser(description=description)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument("--out", type=Path)
    group.add_argument("--observe", type=Path, help=argparse.SUPPRESS)
    p.add_argument("--timeout", type=float, default=100)
    args = p.parse_args()
    if args.observe:
        if (
            not re.fullmatch(
                r"duk_pose_[0-9a-f]{32}", os.environ.get("GZ_PARTITION", "")
            )
            or args.observe != Path(os.environ.get("GZ_HOMEDIR", "")) / "metrics.json"
            or not math.isfinite(args.timeout)
            or not 0 < args.timeout <= 300
        ):
            p.error("observer needs the isolated run environment")
        report = observe_fn(time.monotonic() + args.timeout)
        with args.observe.open("x") as stream:
            json.dump(report, stream, allow_nan=False)
    else:
        run_fn(args.out, args.timeout)
        print(success, args.out)


if __name__ == "__main__":
    main()
