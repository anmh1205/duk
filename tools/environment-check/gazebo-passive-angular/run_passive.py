#!/usr/bin/env python3
"""Capture the public passive/rigid PGS candidate and replay its native artifacts."""

import argparse
import base64
import gzip
import importlib.util
import io
import json
import math
import os
import re
import resource
import signal
import stat
import subprocess
import sys
import tempfile
import time
import uuid
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE))
PINS = {
    "tools/environment-check/gazebo-impulse-observer/run_impulse.py": "be00c490df7e9055f1340034ac4d9ca05a93db94876fe2cc54a20e7ff2c70217",
    "tools/environment-check/gazebo-touchdown-observer/run_fixture.py": "22d397c4a0e1a6bdc0468dee7cc9e569abac6b445619c65612e6f19b5b097642",
    "tools/validation/r42_gazebo_poses.py": "b1edb578b2b36679d6e479ce409a76fd77415fcab54994a2e929de98998c5556",
}
spec = importlib.util.spec_from_file_location(
    "duk_passive_dependency", ROOT / next(iter(PINS))
)
imp = importlib.util.module_from_spec(spec)
spec.loader.exec_module(imp)
td, need = imp.td, imp.need
from fixtures import (  # noqa: E402
    CASES,
    CONTACT_TOPIC,
    HORIZON_NS,
    MODEL,
    POSE_TOPIC,
    UPSTREAM,
    WORLD,
    build_fixture,
)

RAW, REPORT = "public-passive-raw.json.gz", "public-passive.json"
LIB = "libduk_passive_angular_observer.so"
CAL = "fixed-0.001-near-ground_first"
MARK = "[duk-passive] "
STATE = "/loop/state"
SERVICE = f"/world/{WORLD}/control"
MIB = 1 << 20
MAX_LOG, MAX_RECORD, MAX_WIRE = 12 * MIB, 96 * 1024, 65536
MAX_RAW, MAX_GZ = 256 * MIB, 64 * MIB
ERRORS = imp.ERRORS + (ImportError, IndexError, UnicodeError, ArithmeticError)
SCHEMA = "duk.public.passive-angular.pgs.v1"
RAW_SCHEMA = "duk.public.passive-angular.pgs.raw.v1"
SOURCES = (
    "run_passive.py",
    "PassiveAngularObserver.cc",
    "CMakeLists.txt",
    "passive_gate.py",
    "closure_gate.py",
    "fixtures.py",
)


def sources():
    pinned = {n: td.sha((ROOT / n).read_bytes()) for n in PINS}
    need(pinned == PINS, "pinned runtime/decoder dependency changed")
    return {
        **pinned,
        **{
            str(p.relative_to(ROOT)): td.sha(p.read_bytes())
            for p in [
                *(HERE / n for n in SOURCES),
                UPSTREAM / "model.sdf",
                UPSTREAM / "LICENSE",
            ]
        },
    }


def fields(data):
    return json.dumps(
        data, allow_nan=False, separators=(",", ":"), sort_keys=True
    ).encode()


def limited(path, maximum):
    # The operator may replay externally supplied evidence. Never follow a
    # final-component symlink or block opening a FIFO in place of a regular log.
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, "rb") as f:
        info = os.fstat(f.fileno())
        need(stat.S_ISREG(info.st_mode), f"{path.name}: not a regular file")
        need(info.st_size <= maximum, f"{path.name}: exceeds size limit")
        data = f.read(maximum + 1)
    need(len(data) <= maximum, f"{path.name}: exceeds size limit")
    return data


def capped():
    # Direct native server stdout+stderr to one *regular* file, with a hard OS bound.
    resource.setrlimit(resource.RLIMIT_FSIZE, (MAX_LOG, MAX_LOG))


def check_line(line):
    need(
        "[duk-passive-error]" not in line and "[duk-passive_error]" not in line,
        f"native observer error: {line[:380]}",
    )
    if "[duk-passive" in line:
        need(
            len(line) <= MAX_RECORD and line.startswith(MARK) and line.endswith("\n"),
            "partial/interleaved/unrecognized observer line",
        )
        row = td.parse(line[len(MARK) :])
        need(isinstance(row, dict), "non-object observer record")
        return row
    return None


def rows_from(log, case):
    need(len(log.encode()) <= MAX_LOG, "oversize native log")
    out = [v for s in log.splitlines(keepends=True) if (v := check_line(s)) is not None]
    n = HORIZON_NS // case.dt_ns
    need(len(out) == n, "incorrect number of native steps")
    for i, r in enumerate(out, 1):
        need(
            all(type(r[k]) is int for k in ("step", "dt_ns", "sim_ns"))
            and (r["step"], r["dt_ns"], r["sim_ns"]) == (i, case.dt_ns, i * case.dt_ns),
            "mixed, missing, repeated or unexpected native step",
        )
    return out


def physics_startup(log, ledger):
    """Stock startup readback only: not per-step solver/fallback telemetry."""
    need(
        ledger["requested_primary_solver"] == "pgs"
        and ledger["requested_collision_detector"] == "ode",
        "fixture does not declare the PGS/ODE candidate",
    )
    need(type(log) is str and len(log.encode()) <= MAX_LOG, "invalid server log")
    clean = re.sub(r"\x1b\[[0-9;]*m", "", log)
    first_tick = re.search("^" + re.escape(MARK), clean, re.M)
    before = first_tick.start() if first_tick else len(clean)

    def single(pattern, description):
        hits = re.finditer("^" + pattern + "$", clean, re.M)
        hit = next(hits, None)
        need(
            hit is not None and hit.end() <= before and next(hits, None) is None,
            f"missing, repeated or late {description} startup line",
        )
        return hit

    sim = single(r"\[Msg\] Gazebo Sim Server v([^\n]*)", "Gazebo server")[1]
    need(sim == "8.15.0", "unexpected Gazebo Sim version")
    plugin = imp.engine_path(log)
    load = single(r"\[Dbg\] \[Physics\.cc:\d+\] Loaded (.*)", "physics engine")
    need(
        load[1] == f"[{imp.CLASS}] from library [{plugin}]",
        "wrong physics engine startup record",
    )
    single(
        r"\[Dbg\] \[SystemManager\.cc:\d+\] Loaded system "
        r"\[duk::PassiveAngularObserver\] for entity \[\d+\]",
        "public native observer",
    )
    result = {}
    for key, name, label in (
        ("collision_detector", "ode", "collision detector"),
        ("primary_solver", "PgsBoxedLcpSolver", "solver"),
    ):
        # Count every stock selection matching this role, including conflicting
        # selections later in the log. Only strip SGR; raw log is preserved.
        row = single(r"\[Msg\] Using \[[^\]\n]*\] " + label + r"[^\n]*", label)[0]
        expected = f"[Msg] Using [{name}] {label}" + ("." if label == "solver" else "")
        need(row == expected, "wrong stock " + label + " selection")
        result["observed_" + key] = name
        result["requested_" + key] = ledger["requested_" + key]
    return {
        "gazebo_sim": sim,
        "class": imp.CLASS,
        "loaded_plugin": plugin,
        **result,
    }


def clean_process(proc):
    need(
        isinstance(proc, dict)
        and set(proc)
        == {"server_before_stop", "server_after_stop", "controller_status"}
        and proc["server_before_stop"] is None
        and type(proc.get("server_after_stop")) is int
        and proc["server_after_stop"] in (0, -signal.SIGINT, 128 + signal.SIGINT)
        and type(proc.get("controller_status")) is int
        and proc["controller_status"] == 0,
        "Gazebo/controller process did not finish cleanly",
    )


def snapshot_stamps(dt):
    return (dt, 80_000_000, 100_000_000, 160_000_000, HORIZON_NS)


def q_rpy(rpy):
    x, y, z = (v / 2 for v in rpy)
    c, d, e = map(math.cos, (x, y, z))
    f, g, h = map(math.sin, (x, y, z))
    return [
        c * d * e + f * g * h,
        f * d * e - c * g * h,
        c * g * e + f * d * h,
        c * d * h - f * g * e,
    ]


def near(actual, expected, tol=2e-11):
    return (
        isinstance(actual, (list, tuple))
        and len(actual) == len(expected)
        and all(
            type(v) in (int, float) and math.isfinite(v) and abs(v - e) <= tol
            for v, e in zip(actual, expected, strict=True)
        )
    )


def same_q(actual, expected, tol=2e-11):
    return near(actual, expected, tol) or near(actual, [-v for v in expected], tol)


def validate_native(rows, case, ledger):
    ids = rows[0]["collision_ids"]
    need(
        set(ids) == {"wheel", "floor"}
        and all(type(v) is int and v > 0 for v in ids.values())
        and ids["wheel"] != ids["floor"],
        "invalid collision identity",
    )
    expected = {}
    for n, b in ledger["links"].items():
        xx, xy, xz, yy, yz, zz = b["inertia"]
        expected[n] = (
            b["mass"],
            [xx, yy, zz, xy, xz, yz],
            b["inertial_pose"][:3],
            q_rpy(b["inertial_pose"][3:]),
        )
    for r in rows:
        need(
            r["topology"] == case.topology
            and isinstance(r["collision_ids"], dict)
            and all(type(v) is int for v in r["collision_ids"].values())
            and near(r["gravity"], ledger["gravity"])
            and r["collision_ids"] == ids,
            "changed topology, gravity or collision IDs",
        )
        ins = r["inertials"]
        need(
            set(ins) == set(expected) == set(r["pre"]) == set(r["post"]),
            "changed link roster",
        )
        # Validate every independent native local frame, not just matching total mass.
        # Check each new record even if its mapping compares equal: a JSON
        # boolean equals 0 or 1 in Python, but is never an observed scalar.
        for n, (m, tensor, p, q) in expected.items():
            a = ins[n]
            need(
                near([a["mass"]], [m])
                and near(a["I"], tensor)
                and near(a["com"], p)
                and same_q(a["q"], q),
                f"native inertial mass/tensor/pose mismatch for {n}",
            )
        need(isinstance(r["contacts"], list), "missing explicit native contact array")
        if case.ground == "offset":
            need(
                not r["contacts"],
                "offset control touched outside or inside scored window",
            )
    welds = [r["weld"] for r in rows]
    if case.topology == "passive":
        old, new = welds[0], welds[7]
        need(
            type(old) is int
            and old > 0
            and type(new) is int
            and new > 0
            and old != new,
            "distinct native detachable weld IDs not witnessed",
        )
        # The observer may still see the previous entity on a removal step.
        # Permit scheduling latency within a requested batch, but not a third
        # weld, a second detach, or a reattachment before the attach command.
        before, after = welds[:4], welds[4:]
        need(
            all(x is None or (type(x) is int and x == old) for x in before)
            and before[-1] is None
            and all(x is None for x in before[before.index(None) :])
            and all(x is None or (type(x) is int and x == new) for x in after)
            and all(x == new for x in after[after.index(new) :]),
            "unexpected native weld transition or unstable closing weld",
        )
    else:
        need(
            all(x is None for x in welds), "rigid control has a closing detachable weld"
        )


def fall_control(rows, case, ledger):
    """Observed seven-body COM drop; offset margin references the declared fixed floor."""
    import numpy as np
    from scipy.spatial.transform import Rotation as R

    mass = {n: body["mass"] for n, body in ledger["links"].items()}

    def height(row):
        return sum(m * row["post"][n]["com"][2] for n, m in mass.items()) / sum(
            mass.values()
        )

    drop = height(rows[0]) - height(rows[80_000_000 // case.dt_ns - 1])
    need(
        math.isfinite(drop) and drop > 0.015,
        "insufficient measured pre-impact COM fall",
    )
    result = {"initial_to_80ms_com_drop_m": drop}
    if case.ground == "offset":
        lp = ledger["links"]["link_4"]["inertial_pose"]
        r = (
            R.from_euler("xyz", lp[3:])
            .inv()
            .apply(np.asarray(ledger["wheel_center_link4"]) - lp[:3])
        )
        floor = ledger["floor_pose"]
        need(
            near(floor[3:], [0, 0, 0]),
            "offset control assumes axis-aligned fixed floor",
        )
        sphere = math.hypot(ledger["wheel_radius"], ledger["wheel_width"] / 2)
        min_gap = math.inf
        for row in rows:
            body = row["post"]["link_4"]
            center = np.asarray(body["com"]) + R.from_quat(
                np.roll(body["q"], -1)
            ).apply(r)
            gap = abs(center[1] - floor[1]) - ledger["floor_size"][1] / 2 - sphere
            need(math.isfinite(gap), "nonfinite offset clearance")
            min_gap = min(min_gap, gap)
        need(min_gap > 1.5, "insufficient measured lateral clearance to declared floor")
        result["min_wheel_bounding_sphere_to_declared_floor_lateral_gap_m"] = min_gap
    return result


def typed_routes(passive):
    """Expected discovery roles, not the runtime observation."""
    expected = {}
    specs = [(POSE_TOPIC, "gz.msgs.Pose_V"), (CONTACT_TOPIC, "gz.msgs.Contacts")]
    if passive:
        specs += [
            (STATE, "gz.msgs.StringMsg"),
            ("/loop/detach", "gz.msgs.Empty"),
            ("/loop/attach", "gz.msgs.Empty"),
        ]
    for topic, pubtype in specs:
        # gz-sim 8.15.0 DetachableJoint::Configure registers OnDetachRequest
        # with Empty but attaches with a ProtoMsg callback. In gz-transport
        # 13.6.0 SubscriptionHandler<ProtoMsg>::TypeName() returns precisely
        # kGenericMessageType (TransportTypes.hh), not the sender's type.
        sub = "google.protobuf.Message" if topic == "/loop/attach" else pubtype
        expected[topic] = {
            "publishers": 1,
            "publisher_type": pubtype,
            "subscribers": 1,
            "subscriber_type": sub,
        }
        if topic in ("/loop/attach", "/loop/detach"):
            expected[topic]["command_connected"] = True
    return expected


def observed_routes(node, passive, pubs):
    """Read both sides separately; do not manufacture a receipt from the spec."""
    result = {}
    for topic in (POSE_TOPIC, CONTACT_TOPIC, STATE, "/loop/detach", "/loop/attach"):
        p, s = node.topic_info(topic)
        # Fixed control must have no loop endpoints, even an unpaired listener.
        if not passive and topic not in (POSE_TOPIC, CONTACT_TOPIC) and not (p or s):
            continue
        result[topic] = {
            "publishers": len(p),
            "publisher_type": p[0].msg_type_name if len(p) == 1 else None,
            "subscribers": len(s),
            "subscriber_type": s[0].msg_type_name if len(s) == 1 else None,
        }
        key = topic.removeprefix("/loop/")
        if key in pubs:
            result[topic]["command_connected"] = pubs[key].has_connections()
    return result


def wait_routes(read_routes, expected, until):
    # Report the graph that actually failed the predicate, not a fresh query
    # after timeout (asynchronous discovery may have changed by then).
    observed = None

    def ready():
        nonlocal observed
        observed = read_routes()
        return observed == expected

    try:
        until(ready, "typed pubs/subs at pause")
    except TimeoutError as exc:
        raise TimeoutError(
            f"{exc}; discovery={fields(observed).decode()[:1200]}"
        ) from None


def require_routes(observed, goal, stage):
    need(
        observed == goal,
        f"{stage}: unstable native endpoints; discovery={fields(observed).decode()[:1200]}",
    )


def batches(case):
    n = HORIZON_NS // case.dt_ns
    return [1, 3, 4, n - 8]


def unpack(raw):
    need(isinstance(raw, str) and len(raw) <= 90_000, "oversize serialized packet")
    data = base64.b64decode(raw, validate=True)
    need(0 < len(data) <= MAX_WIRE, "invalid packet size")
    return data


def message(cls, raw):
    from google.protobuf.message import DecodeError

    try:
        return cls.FromString(unpack(raw))
    except DecodeError as e:
        raise ValueError("invalid archived stock protobuf") from e


def verify_wire(receipt, rows, case, ledger):
    """Reparse stock bytes; do not equate publishers with independent physics engines."""
    import numpy as np
    from gz.msgs10.contacts_pb2 import Contacts
    from gz.msgs10.pose_v_pb2 import Pose_V
    from scipy.spatial.transform import Rotation as R

    sys.path.insert(0, str(ROOT / "tools/validation"))
    from r42_gazebo_poses import _frames, _stamp_ns, _transform

    target = typed_routes(case.topology == "passive")
    need(
        fields(receipt["before"]) == fields(receipt["after"]) == fields(target)
        and fields(receipt["batches"]) == fields(batches(case)),
        "incorrect native endpoints or paused-step receipt",
    )
    transitions = ["detached", "attached"] if case.topology == "passive" else []
    need(
        receipt["transitions"] == transitions,
        "missing commanded and observed state transition",
    )
    poses = receipt["poses_b64"]
    need(
        set(poses) == {str(t) for t in snapshot_stamps(case.dt_ns)},
        "missing/extra stock pose snapshot",
    )
    max_dp = max_dq = 0.0
    for key, enc in poses.items():
        t = int(key)
        msg = message(Pose_V, enc)
        parent = None
        children = {}
        if msg.HasField("header"):
            need(
                (not msg.header.HasField("stamp") or _stamp_ns(msg.header) == t)
                and not any(
                    k.key in ("frame_id", "child_frame_id") for k in msg.header.data
                ),
                "conflicting stock Pose_V batch header",
            )
        for p in msg.pose:
            a, b = _frames(p.header)
            need(
                _stamp_ns(p.header) == t and b == p.name,
                "wrong stock source pose tick/frame",
            )
            if (a, b) == (WORLD, MODEL):
                need(parent is None, "duplicate stock model pose")
                parent = _transform(p)
            else:
                n = b.removeprefix(MODEL + "::")
                need(
                    a == MODEL
                    and b == MODEL + "::" + n
                    and n in ledger["links"]
                    and n not in children,
                    "unexpected stock link pose",
                )
                children[n] = _transform(p)
        need(
            parent is not None and set(children) == set(ledger["links"]),
            "incomplete stock pose",
        )
        for n, (p, r) in children.items():
            local = ledger["links"][n]["inertial_pose"]
            q = parent[1] * r
            com = parent[0] + parent[1].apply(p) + q.apply(local[:3])
            qi = q * R.from_euler("xyz", local[3:])
            sample = rows[t // case.dt_ns - 1]["post"][n]
            need(
                near(sample["com"], list(com), 1e-8)
                and same_q(sample["q"], list(np.roll(qi.as_quat(), 1)), 1e-8),
                "stock world inertial pose vs exact native post mismatch",
            )
            max_dp = max(max_dp, float(np.linalg.norm(com - sample["com"])))
            measured = R.from_quat(np.roll(sample["q"], -1))
            max_dq = max(max_dq, float((measured.inv() * qi).magnitude()))
    first = next((r for r in rows if r["contacts"]), None)
    rr = receipt["first_contact_b64"]
    need(
        (first is None) == (rr is None) == (case.ground == "offset"),
        "stock/ECM contact presence mismatch",
    )
    if first is not None:
        msg = message(Contacts, rr)
        t = first["sim_ns"]
        ids = first["collision_ids"]
        need(
            _stamp_ns(msg.header) == t and len(msg.contact) == 1,
            "first stock and native contact step differ",
        )
        c = msg.contact[0]
        need(
            c.HasField("collision1")
            and c.HasField("collision2")
            and (c.collision1.id, c.collision2.id) == (ids["wheel"], ids["floor"])
            and _stamp_ns(c.header) == t
            and len(c.position) == len(first["contacts"]),
            "stock contact identity, count or sub-stamp mismatch",
        )
        # ContactSensor::AddContacts copies each ECM manifold intact, adding
        # only transport timestamps. This is an independent wire path, not a
        # second solver: check the full first observed manifold, not just xyz.
        need(
            len(c.normal) == len(c.depth) == len(c.wrench) == len(c.position)
            and not c.HasField("world")
            and not c.header.data
            and not msg.header.data,
            "incomplete or reframed first stock contact",
        )
        for entity, role in (
            (c.collision1, ledger["wheel_collision"]),
            (c.collision2, ledger["floor_collision"]),
        ):
            need(
                not entity.HasField("header")
                and entity.name in ("", role)
                and entity.type in (entity.NONE, entity.COLLISION),
                "contradictory stock collision metadata",
            )

        def vector(v, expected):
            return not v.HasField("header") and near([v.x, v.y, v.z], expected, 0.0)

        for p, n, depth, w, point in zip(
            c.position, c.normal, c.depth, c.wrench, first["contacts"], strict=True
        ):
            need(
                vector(p, point["p"])
                and vector(n, point["n"])
                and near([depth], [point["depth"]], 0.0),
                "stock vs ECM contact point, normal or depth mismatch",
            )
            need(
                not w.HasField("header")
                and not w.body_1_name
                and not w.body_2_name
                and not w.body_1_id
                and not w.body_2_id
                and w.HasField("body_1_wrench")
                and w.HasField("body_2_wrench")
                and point["tau1"] is None,
                "contradictory stock wrench body identity or extra couple",
            )
            for wrench, f in (
                (w.body_1_wrench, point["f1"]),
                (w.body_2_wrench, point["f2"]),
            ):
                need(
                    not wrench.HasField("header")
                    and wrench.HasField("force")
                    and not wrench.HasField("torque")
                    and not wrench.HasField("force_offset")
                    and vector(wrench.force, f),
                    "stock vs ECM force mismatch or alternate application point",
                )
    return {
        "snapshots_ns": sorted(map(int, poses)),
        "links_per_snapshot": len(ledger["links"]),
        "max_com_position_difference_m": max_dp,
        "max_inertial_angle_difference_rad": max_dq,
        "first_stock_positive_ns": None if first is None else first["sim_ns"],
        "transitions": transitions,
    }


def bounds(data, maximum):
    need(0 < len(data) <= maximum, "invalid encoded data size")
    return data


def control(logpath, receipt, case):
    """Run in a new process after exporting a fresh transport partition."""
    from gz.msgs10.contacts_pb2 import Contacts
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.transport13 import Node, SubscribeOptions

    node = Node()
    passive = case.topology == "passive"
    states = []
    errors = []
    stocks = {}
    first = []
    last = {POSE_TOPIC: 0, CONTACT_TOPIC: 0}
    dt = case.dt_ns
    deadline = time.monotonic() + 43
    reg = {POSE_TOPIC: Pose_V, CONTACT_TOPIC: Contacts}
    if passive:
        reg[STATE] = StringMsg
    allowed = set(snapshot_stamps(dt))

    def callback(topic, cls):
        def observe(raw, _info):
            if errors:
                return
            try:
                data = bytes(bounds(raw, MAX_WIRE))
                msg = cls.FromString(data)
                if topic == STATE:
                    need(
                        len(states) < 4 and msg.data in ("attached", "detached"),
                        "unexpected state",
                    )
                    states.append(msg.data)
                    return
                h = msg.header if topic == CONTACT_TOPIC else msg.pose[0].header
                need(
                    h.HasField("stamp")
                    and h.stamp.sec >= 0
                    and 0 <= h.stamp.nsec < 10**9,
                    "missing wire stamp",
                )
                t = h.stamp.sec * 10**9 + h.stamp.nsec
                need(
                    last[topic] < t <= HORIZON_NS and t % dt == 0,
                    "out-of-order stock stamp",
                )
                last[topic] = t
                if topic == POSE_TOPIC and t in allowed:
                    stocks[str(t)] = base64.b64encode(data).decode()
                if topic == CONTACT_TOPIC:
                    need(len(msg.contact) > 0, "empty stock contact notification")
                    if not first:
                        first.append(base64.b64encode(data).decode())
            except Exception as exc:
                errors.append(str(exc))

        return observe

    for topic, cls in reg.items():
        need(
            node.subscribe_raw(
                topic,
                callback(topic, cls),
                cls.DESCRIPTOR.full_name,
                SubscribeOptions(),
            ),
            "could not subscribe to " + topic,
        )
    pubs = (
        {k: node.advertise("/loop/" + k, Empty) for k in ("detach", "attach")}
        if passive
        else {}
    )
    goal = typed_routes(passive)

    def routes():
        return observed_routes(node, passive, pubs)

    def until(ok, why):
        while time.monotonic() < deadline:
            if errors:
                raise ValueError(errors[0])
            if ok():
                return
            time.sleep(0.015)
        raise TimeoutError("timeout waiting for " + why)

    wait_routes(routes, goal, until)
    time.sleep(0.1)
    before_routes = routes()
    require_routes(before_routes, goal, "before advancing")
    need(
        last[POSE_TOPIC] == 0 and MARK not in limited(logpath, MAX_LOG).decode(),
        "premature motion",
    )
    total = 0
    transitions = []
    frozen_states = None
    for k, count in enumerate(batches(case)):
        change = None
        if passive and k in (1, 2):
            key, change = (("detach", "detached"), ("attach", "attached"))[k - 1]
            before = len(states)
            need(pubs[key].publish(Empty()), "loop command failed")
        reply = subprocess.check_output(
            [
                "gz",
                "service",
                "-s",
                SERVICE,
                "--reqtype",
                "gz.msgs.WorldControl",
                "--reptype",
                "gz.msgs.Boolean",
                "--timeout",
                "5000",
                "--req",
                f"pause: true multi_step: {count}",
            ],
            text=True,
            timeout=8,
        )
        need(
            re.fullmatch(r"data:\s*true", reply.strip()),
            "paused world control was rejected",
        )
        total += count
        until(
            lambda: last[POSE_TOPIC] >= total * dt, "pose endpoint " + str(total * dt)
        )
        need(last[POSE_TOPIC] == total * dt, "unexpected pose beyond paused endpoint")
        if change:
            until(lambda: len(states) > before, "observed " + change)
            need(states[before:] == [change], "invalid state sequence for " + change)
            transitions.append(change)
        if k == 2:
            frozen_states = list(states)
    time.sleep(0.35)
    after_routes = routes()
    require_routes(after_routes, goal, "after advancing")
    need(not errors and states == frozen_states, "terminal state/packet error")
    receipt.write_bytes(
        fields(
            {
                "before": before_routes,
                "after": after_routes,
                "batches": batches(case),
                "transitions": transitions,
                "poses_b64": stocks,
                "first_contact_b64": first[0] if first else None,
            }
        )
    )


def run_controller(argv, env, proc, timeout=55):
    # Retain the actual reaped status on timeout; don't buffer arbitrary child
    # output in RAM. The controller can itself spawn a gz service client.
    with (
        tempfile.TemporaryFile() as output,
        subprocess.Popen(
            argv,
            stdout=output,
            stderr=subprocess.STDOUT,
            env=env,
            preexec_fn=capped,
            start_new_session=True,
        ) as controller,
    ):
        try:
            controller.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            proc["controller_timeout"] = True
            try:
                os.killpg(controller.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            controller.wait(timeout=5)
        proc["controller_status"] = controller.returncode
        size = os.fstat(output.fileno()).st_size
        if controller.returncode or "controller_timeout" in proc or size > MIB:
            proc["controller_output_bytes"] = size
            output.seek(max(0, size - 1400))
            proc["controller_tail"] = output.read(1400).decode(errors="replace")
            raise ValueError(
                (
                    "paused controller timed out"
                    if "controller_timeout" in proc
                    else "paused controller failed or exceeded output bound"
                )
                + ": "
                + proc["controller_tail"]
            )


def capture(tmp, lib, case, rec):
    logpath = tmp / "server.log"
    receipt = tmp / "receipt.json"
    env = {
        **os.environ,
        "GZ_PARTITION": "duk_passive_" + uuid.uuid4().hex,
        "GZ_SIM_SYSTEM_PLUGIN_PATH": os.pathsep.join(
            filter(None, (str(lib), os.getenv("GZ_SIM_SYSTEM_PLUGIN_PATH")))
        ),
    }
    proc = rec["process"] = {}
    with logpath.open("xb") as logfile:
        server = subprocess.Popen(
            ["gz", "sim", "-v", "4", "-s", str(tmp / "world.sdf")],
            stdout=logfile,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
            preexec_fn=capped,
        )
        try:
            run_controller(
                [
                    sys.executable,
                    str(Path(__file__).resolve()),
                    "--control",
                    str(logpath),
                    str(receipt),
                    case.name,
                ],
                env,
                proc,
            )
        finally:
            proc["server_before_stop"] = server.poll()
            try:
                td.stop(server)
            finally:
                proc["server_after_stop"] = server.poll()
                archive_capture_files(logpath, receipt, rec)


def archive_capture_files(logpath, receipt, rec):
    failures = []
    for path, limit, key in (
        (logpath, MAX_LOG, "server_log"),
        (receipt, MIB, "receipt"),
    ):
        if key == "receipt" and not path.exists():
            continue
        try:
            data = limited(path, limit)
            try:
                rec[key] = data.decode() if key == "server_log" else td.parse(data)
            except ERRORS:
                # A crash may truncate a UTF-8 code point or a JSON record.
                # Never repair native data for acceptance, nor lose other evidence.
                rec["invalid_" + key + "_b64"] = base64.b64encode(data).decode()
                raise
        except ERRORS as exc:
            failures.append(f"{key}: {exc}")
    need(not failures, "; ".join(failures))


def collect(raw, tmp):
    b = tmp / "build"
    lib = tmp / "lib"
    lib.mkdir()
    for cmd in (
        [
            "cmake",
            "-S",
            str(HERE),
            "-B",
            str(b),
            f"-DCMAKE_LIBRARY_OUTPUT_DIRECTORY={lib}",
        ],
        ["cmake", "--build", str(b), "-j2"],
    ):
        with tempfile.TemporaryFile() as log:
            p = subprocess.run(
                cmd,
                stdout=log,
                stderr=subprocess.STDOUT,
                timeout=180,
                preexec_fn=capped,
            )
            log.seek(0)
            msg = log.read(MIB + 1)
        raw["build_log"].append(
            {
                "cmd": cmd,
                "status": p.returncode,
                "output": msg[:MIB].decode(errors="replace"),
            }
        )
        need(
            p.returncode == 0 and len(msg) <= MIB,
            "observer build failed or oversize build log",
        )
    raw["plugin_sha256"] = td.sha(limited(lib / LIB, MAX_LOG))
    paths = set()
    for case in CASES:
        d = tmp / case.name
        d.mkdir()
        sdf, ledger = build_fixture(case)
        (d / "world.sdf").write_text(sdf)
        rec = raw["trials"][case.name] = {"sdf": sdf}
        try:
            capture(d, lib, case, rec)
        except ERRORS as exc:
            rec["capture_error"] = str(exc)
        # Even a solver abort may leave a valid startup load path for package
        # provenance. It is not a successful trial.
        try:
            paths.add(physics_startup(rec["server_log"], ledger)["loaded_plugin"])
        except ERRORS:
            pass  # evaluate reports the per-case missing/ambiguous readback
    need(len(paths) == 1, "no unique observed loaded engine")
    imp.document_dependency(raw["dependency"], paths.pop())


def evaluate(raw):
    from closure_gate import score_closure
    from passive_gate import calibrate, score_case

    out = {
        "schema": SCHEMA,
        "accepted": False,
        "revision": raw["revision"],
        "run_key": raw["run_key"],
        "trials": {},
        "scope": "Public synthetic PGS candidate: passive and rigid seven-link contact. Stock startup identifies the primary solver, not per-step solver use or fallback. No robot or hardware qualification.",
    }
    try:
        need(raw["schema"] == RAW_SCHEMA, "wrong PGS candidate schema")
        if "setup_error" in raw:
            out["setup_error"] = raw["setup_error"]
        need(raw["source_sha256"] == sources(), "source manifest differs")
        wanted = {c.name: c for c in CASES}
        need(set(raw["trials"]) <= set(wanted), "unexpected case in raw artifact")
        sign = None
        paths = set()
        for name in (CAL, *(k for k in wanted if k != CAL)):
            case = wanted[name]
            trial = out["trials"][name] = {"accepted": False}
            try:
                rec = raw["trials"][name]
                sdf, ledger = build_fixture(case)
                need(sdf == rec["sdf"], "captured fixture differs")
                trial["sdf_sha256"] = td.sha(sdf.encode())
                if "capture_error" in rec:
                    trial["capture_error"] = rec["capture_error"]
                if "process" in rec:
                    trial["process"] = rec["process"]
                log = rec["server_log"]
                trial["physics_startup"] = physics_startup(log, ledger)
                paths.add(trial["physics_startup"]["loaded_plugin"])
                if "capture_error" in rec:
                    raise ValueError(rec["capture_error"])
                need(
                    "invalid_receipt_b64" not in rec
                    and "invalid_server_log_b64" not in rec,
                    "malformed acquisition bytes in raw trial",
                )
                clean_process(rec["process"])
                rows = rows_from(log, case)
                validate_native(rows, case, ledger)
                trial["fall_control"] = fall_control(rows, case, ledger)
                trial["wire"] = verify_wire(rec["receipt"], rows, case, ledger)
                trial["native_steps"] = len(rows)
                try:
                    trial["closure"] = score_closure(
                        rows,
                        topology=case.topology,
                        positive=case.ground == "near",
                        dt_ns=case.dt_ns,
                    )
                except ERRORS as exc:
                    # Keep measured failure metrics, but a raised gate can never
                    # be promoted to a pass by its carried diagnostic payload.
                    trial["closure"] = {
                        **getattr(exc, "report", {}),
                        "accepted": False,
                        "error": str(exc),
                    }
                args = {
                    k: ledger[k]
                    for k in ("links", "wheel_collision", "floor_collision", "dt_ns")
                }
                if name == CAL:
                    sign = calibrate(rows, **args)
                    need(
                        type(sign) is int and sign in (-1, 1),
                        "invalid calibrated convention",
                    )
                    out["calibration"] = {"case": name, "force_sign": sign}
                need(
                    sign is not None,
                    "missing designated calibration, no alternate fitted sign",
                )
                trial["momentum"] = score_case(
                    rows, **args, positive=case.ground == "near", force_sign=sign
                )
                need(
                    trial["closure"]["accepted"] is True
                    and trial["momentum"]["accepted"] is True,
                    "mechanical score rejected",
                )
                trial["accepted"] = True
            except ERRORS as exc:
                trial["error"] = str(exc)
        need(
            "setup_error" not in raw,
            "capture/setup failure; see setup_error and trials",
        )
        need(
            set(raw["trials"]) == set(wanted) and len(paths) == 1,
            "missing native cases/unique load path",
        )
        need(
            re.fullmatch(r"[0-9a-f]{64}", raw["plugin_sha256"]),
            "invalid observer identity",
        )
        out["plugin_sha256"] = raw["plugin_sha256"]
        out["source_sha256"] = raw["source_sha256"]
        out["runtime"] = {
            "gazebo_sim": "8.15.0",
            **imp.check_provenance(raw["dependency"], paths.pop()),
        }
        need(
            all(v["accepted"] is True for v in out["trials"].values()),
            "one or more native cases rejected",
        )
        out["accepted"] = True
    except ERRORS as exc:
        out["error"] = str(exc)
    return out


def identity(key, rev):
    imp.identity(key, rev)


def digest(data):
    return {"filename": RAW, "bytes": len(data), "sha256": td.sha(data)}


def run(out, key, rev):
    identity(key, rev)
    need(
        out.name == f"public-passive-{key}",
        "incorrect fresh same-attempt output directory",
    )
    out.mkdir()  # also refuses preexisting symlinks and stale failure evidence
    raw = {
        "schema": RAW_SCHEMA,
        "run_key": key,
        "revision": rev,
        "source_sha256": sources(),
        "trials": {},
        "dependency": {},
        "build_log": [],
    }
    try:
        with tempfile.TemporaryDirectory(dir=out, prefix="work-") as tmp:
            collect(raw, Path(tmp).resolve())
    except ERRORS as exc:
        raw["setup_error"] = str(exc)
    result = evaluate(raw)
    payload = fields(raw)
    need(len(payload) <= MAX_RAW, "uncompressed evidence exceeds limit")
    data = bounds(gzip.compress(payload, compresslevel=5, mtime=0), MAX_GZ)
    result["raw_archive"] = digest(data)
    (out / RAW).write_bytes(data)
    (out / REPORT).write_text(json.dumps(result, allow_nan=False, indent=2) + "\n")
    need(
        result["accepted"],
        "public passive suite did not pass; inspect " + str(out / REPORT),
    )


def verify(out, key, rev, accepted):
    identity(key, rev)
    need(
        out.name == f"public-passive-{key}" and not out.is_symlink() and out.is_dir(),
        "mismatched or indirect attempt output directory",
    )
    data = limited(out / RAW, MAX_GZ)
    report = td.parse(limited(out / REPORT, MAX_LOG))
    need(report["raw_archive"] == digest(data), "compressed evidence identity mismatch")
    with gzip.GzipFile(fileobj=io.BytesIO(data)) as f:
        payload = f.read(MAX_RAW + 1)
    need(len(payload) <= MAX_RAW, "decompressed evidence exceeds limit")
    raw = td.parse(payload)
    need(
        (raw["schema"], raw["run_key"], raw["revision"], raw["source_sha256"])
        == (RAW_SCHEMA, key, rev, sources()),
        "wrong attempt/revision/schema/source",
    )
    replay = evaluate(raw)
    replay["raw_archive"] = digest(data)
    need(
        replay["accepted"] is accepted and fields(report) == fields(replay),
        "replay or verdict mismatch",
    )
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--run", type=Path)
    g.add_argument("--verify", type=Path)
    g.add_argument(
        "--control",
        nargs=3,
        metavar=("REGULAR_LOG", "RECEIPT", "CASE"),
        help=argparse.SUPPRESS,
    )
    p.add_argument("--run-key")
    p.add_argument("--revision")
    p.add_argument("--expected", choices=["pass", "reject"])
    a = p.parse_args()
    if a.control:
        if any((a.run_key, a.revision, a.expected)):
            p.error("controller cannot accept replay/capture flags")
        path, receipt, name = a.control
        control(Path(path), Path(receipt), next(c for c in CASES if c.name == name))
        return
    if not a.run_key or not a.revision:
        p.error("capture/replay requires --run-key and --revision")
    if a.run:
        if a.expected:
            p.error("capture has no expected verdict")
        run(a.run, a.run_key, a.revision)
    else:
        if not a.expected:
            p.error("replay requires --expected")
        report = verify(a.verify, a.run_key, a.revision, a.expected == "pass")
        # Avoid dumping per-tick or per-link ledgers into the Actions summary.
        print(
            json.dumps(
                {
                    "accepted": report["accepted"],
                    "revision": report["revision"],
                    "run_key": report["run_key"],
                    "runtime": report.get("runtime"),
                    "calibration": report.get("calibration"),
                    "trials": {
                        n: {
                            k: v
                            for k, v in s.items()
                            if k
                            in (
                                "accepted",
                                "native_steps",
                                "error",
                                "wire",
                                "physics_startup",
                                "process",
                                "capture_error",
                            )
                        }
                        for n, s in report["trials"].items()
                    },
                    "error": report.get("error"),
                },
                indent=2,
            )
        )


if __name__ == "__main__":
    main()
