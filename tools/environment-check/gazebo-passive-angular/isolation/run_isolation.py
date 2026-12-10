#!/usr/bin/env python3
"""Public passive-fixture failure isolation, NOT mechanical or R42 acceptance.

Run only on the official ROS Jazzy/Harmonic CI host. Each unique partition starts
paused and must expose typed transport routes before any world advance. Replay
regenerates the public inputs and reads the saved bounded original logs.
"""

import argparse
import base64
import hashlib
import importlib.util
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

import isolation_fixtures as fixtures

HERE = Path(__file__).resolve().parent
MIB = 1 << 20
SCHEMA = "duk.public.passive-crash-isolation.v1"
BASE = "tools/environment-check/gazebo-passive-angular/"
PINS = {
    BASE
    + "run_passive.py": "6de754489288856d8d6797111244627e073cedc562ec4640a2d1421a2e50045b",
    BASE + "fixtures.py": fixtures.SOURCE_SHA,
    BASE + "PassiveAngularObserver.cc": fixtures.NATIVE_OBSERVER_SHA,
    BASE
    + "CMakeLists.txt": "81fd2cb6caf778ef1834a24385ef4df7a6389dfc4ccc8f449d441f7edad9daeb",
    "tools/environment-check/gazebo-impulse-observer/run_impulse.py": "be00c490df7e9055f1340034ac4d9ca05a93db94876fe2cc54a20e7ff2c70217",
    "tools/environment-check/gazebo-touchdown-observer/run_fixture.py": "22d397c4a0e1a6bdc0468dee7cc9e569abac6b445619c65612e6f19b5b097642",
    "tools/validation/r42_gazebo_poses.py": "b1edb578b2b36679d6e479ce409a76fd77415fcab54994a2e929de98998c5556",
}
SOLVER = {"dantzig": "DantzigBoxedLcpSolver", "pgs": "PgsBoxedLcpSolver"}
CONTACT_ABORT = 'assertion "aabbBound >= dMinIntExact && aabbBound < dMaxIntExact" failed in collide()'
FILES = {
    "case.sdf": MIB,
    "ledger.json": MIB,
    "native.log": 12 * MIB,
    "controller.json": MIB,
    "control.log": MIB,
    "process.json": MIB,
}


def need(cond, msg):
    if not cond:
        raise ValueError(msg)


def encoded(obj):
    return json.dumps(obj, allow_nan=False, sort_keys=True, indent=2).encode() + b"\n"


def sha(data):
    return hashlib.sha256(data).hexdigest()


def readfile(path, cap):
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, "rb") as stream:
        st = os.fstat(fd)
        need(
            stat.S_ISREG(st.st_mode) and st.st_size <= cap,
            "not a bounded regular file: " + path.name,
        )
        data = stream.read(cap + 1)
    need(len(data) <= cap, "oversize: " + path.name)
    return data


def put(path, obj):
    # All captures live in fresh, owned directories; atomic checkpoints survive a crash.
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        stream.write(encoded(obj))
    os.replace(stream.name, path)


def baseline(root):
    for rel, expected in PINS.items():
        need(
            sha(readfile(root / rel, MIB)) == expected,
            "pinned public source changed: " + rel,
        )
    path = root / BASE / "run_passive.py"
    spec = importlib.util.spec_from_file_location("duk_public_isolation_baseline", path)
    normal = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(normal)
    need(
        Path(normal.build_fixture.__code__.co_filename).resolve()
        == root / BASE / "fixtures.py",
        "wrong fixture import",
    )
    return normal


def observed_solver(log, solver):
    clean = re.sub(r"\x1b\[[0-9;]*m", "", log)
    for kind, suffix, expected in (
        ("solver", r"solver\.", SOLVER[solver]),
        ("collision", "collision detector", "ode"),
    ):
        names = re.findall(
            r"\[Msg\] Using \[([^\]\n]+)\] " + suffix + r"\s*$", clean, re.MULTILINE
        )
        need(names == [expected], "missing/ambiguous/incorrect observed " + kind)
    return {"solver": SOLVER[solver], "collision_detector": "ode"}


def contact_array(points):
    """Mirror the frozen observer's typed point manifold; never infer zero from null."""
    need(type(points) is list and len(points) <= 64, "invalid native contact array")
    seen = set()
    for c in points:
        need(
            isinstance(c, dict)
            and set(c) == {"p", "n", "f1", "f2", "body1", "body2", "depth", "tau1"}
            and c["body1"] == "closed_loop_demo_model::link_4::tire"
            and c["body2"] == "ground::body::floor"
            and c["tau1"] is None
            and type(c["depth"]) in (float, int)
            and math.isfinite(c["depth"]),
            "invalid native contact fields",
        )
        for k in ("p", "n", "f1", "f2"):
            need(
                type(c[k]) is list
                and len(c[k]) == 3
                and all(type(x) in (int, float) and math.isfinite(x) for x in c[k]),
                "invalid native contact vector",
            )
        pos = tuple(c["p"])
        need(
            pos not in seen
            and abs(math.hypot(*c["n"]) - 1) < 1e-6
            and all(x == -y for x, y in zip(c["f1"], c["f2"], strict=True)),
            "invalid native contact point, normal or opposing force",
        )
        seen.add(pos)


def native_prefix(normal, log, case, ledger, endpoints=None):
    rows = [
        r
        for line in log.splitlines(keepends=True)
        if (r := normal.check_line(line)) is not None
    ]
    n = fixtures.HORIZON_NS // case.dt_ns
    need(0 < len(rows) <= n, "no advancing native prefix or excess native steps")
    # Validate each observed row. Do not run v2's *complete* cycle/zero-contact
    # acceptance gate on short or differently welded diagnostics.
    ids = rows[0]["collision_ids"]
    need(
        isinstance(ids, dict)
        and set(ids) == {"wheel", "floor"}
        and all(type(k) is int and k > 0 for k in ids.values())
        and len(set(ids.values())) == 2,
        "collision entities",
    )
    welds = []
    a_contact = []
    peak_speed = 0.0
    departure = maximum_departure = last_departure = None
    for i, r in enumerate(rows, 1):
        need(
            all(type(r[k]) is int for k in ("step", "dt_ns", "sim_ns"))
            and (r["step"], r["dt_ns"], r["sim_ns"]) == (i, case.dt_ns, i * case.dt_ns),
            "native prefix has mixed/missing/out-of-order tick",
        )
        need(
            r["topology"] == "passive"
            and normal.near(r["gravity"], ledger["gravity"])
            and isinstance(r["collision_ids"], dict)
            and {k: type(v) for k, v in r["collision_ids"].items()}
            == {k: int for k in ids}
            and r["collision_ids"] == ids,
            "wrong native topology/gravity/IDs",
        )
        names = set(ledger["links"])
        need(
            set(r["inertials"]) == names == set(r["pre"]) == set(r["post"]),
            "native link roster",
        )
        for name, body in ledger["links"].items():
            mass = r["inertials"][name]
            xx, xy, xz, yy, yz, zz = body["inertia"]
            need(
                normal.near([mass["mass"]], [body["mass"]])
                and normal.near(mass["I"], [xx, yy, zz, xy, xz, yz])
                and normal.near(mass["com"], body["inertial_pose"][:3])
                and normal.same_q(mass["q"], normal.q_rpy(body["inertial_pose"][3:])),
                "native CAD-free fixture inertial mismatch",
            )
            for phase in ("pre", "post"):
                rec = r[phase][name]
                for key, size in (("com", 3), ("q", 4), ("v", 3), ("w", 3)):
                    v = rec[key]
                    need(
                        type(v) is list
                        and len(v) == size
                        and all(
                            type(x) in (float, int) and math.isfinite(x) for x in v
                        ),
                        "invalid kinematic row",
                    )
                need(
                    abs(math.hypot(*rec["q"]) ** 2 - 1) < 1e-8,
                    "invalid native quaternion",
                )
                peak_speed = max(peak_speed, math.hypot(*rec["v"]))
        ideal = [g * r["sim_ns"] / 1e9 for g in ledger["gravity"]]
        departures = [(math.dist(r["post"][n]["v"], ideal), n) for n in sorted(names)]
        delta, link = max(departures)
        need(
            math.isfinite(delta) and math.isfinite(peak_speed),
            "unrepresentable velocity norm",
        )
        last_departure = {
            "step": i,
            "sim_ns": r["sim_ns"],
            "link": link,
            "residual_m_s": delta,
        }
        if departure is None and delta > 0.01:
            departure = last_departure
        if maximum_departure is None or delta > maximum_departure["residual_m_s"]:
            maximum_departure = last_departure
        contact_array(r["contacts"])
        if endpoints is not None and i in (1, 4, 8, n):
            endpoints[r["sim_ns"]] = r["post"]
        if r["contacts"]:
            a_contact.append(i)
        welds.append(r["weld"])
    check_weld(welds, case.weld_mode)
    transitions = [
        [i, x] for i, x in enumerate(welds, 1) if i == 1 or x != welds[i - 2]
    ]
    return {
        "rows": len(rows),
        "last_sim_ns": rows[-1]["sim_ns"],
        "first_native_contact_step": next(iter(a_contact), None),
        "rows_with_contact": len(a_contact),
        "peak_observed_link_com_speed_m_s": peak_speed,
        "max_post_link_departure_m_s": maximum_departure,
        "last_post_link_departure_m_s": last_departure,
        "first_post_link_departure_above_0p01_m_s_descriptive_only": departure,
        "native_weld_changes": transitions,
    }


def check_weld(w, mode):
    need(
        w and all(x is None or (type(x) is int and x > 0) for x in w),
        "invalid native weld IDs",
    )
    if mode == "open":
        need(all(x is None for x in w), "open case has a native weld")
    elif mode == "held":
        need(
            w[0] is not None and all(x == w[0] for x in w),
            "held initial weld absent or changed",
        )
    else:
        need(mode == "cycle" and w[0] is not None, "missing initial cycle weld")
        old = w[0]
        prev = w[:4]
        need(
            all(x in (old, None) for x in prev)
            and (None not in prev or all(x is None for x in prev[prev.index(None) :]))
            and (len(prev) < 4 or prev[-1] is None),
            "native detach out of sequence",
        )
        after = w[4:]
        ids = {x for x in after if x is not None}
        need(
            old not in ids
            and len(ids) <= 1
            and (
                not ids
                or all(x is not None for x in after[after.index(next(iter(ids))) :])
            )
            and (len(w) < 8 or w[7] is not None),
            "native reattach out of sequence",
        )


def controller(normal, folder, case, ledger):
    from gz.msgs10.contacts_pb2 import Contacts
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.transport13 import Node, SubscribeOptions

    receipt = {
        "routes_before": None,
        "routes_after": None,
        "actions": [],
        "batches": [],
        "states": [],
        "completed": False,
    }
    path = folder / "controller.json"

    def save():
        put(path, receipt)

    save()
    node = Node()
    wired = case.weld_mode != "open"
    states, errors, last = [], [], {normal.POSE_TOPIC: 0, normal.CONTACT_TOPIC: 0}

    pose_packets = {}
    snap = {n * case.dt_ns for n in (1, 4, 8, fixtures.HORIZON_NS // case.dt_ns)}

    def callback(topic, cls):
        def receive(data, info):
            try:
                payload = bytes(normal.bounds(data, normal.MAX_WIRE))
                msg = cls.FromString(payload)
                if topic == normal.STATE:
                    need(
                        len(states) < 4 and msg.data in ("attached", "detached"),
                        "unexpected weld-state payload",
                    )
                    states.append(msg.data)
                else:
                    h = msg.pose[0].header if topic == normal.POSE_TOPIC else msg.header
                    need(
                        h.HasField("stamp")
                        and h.stamp.sec >= 0
                        and 0 <= h.stamp.nsec < 10**9,
                        "missing native transport stamp",
                    )
                    stamp = 10**9 * h.stamp.sec + h.stamp.nsec
                    need(
                        last[topic] < stamp <= fixtures.HORIZON_NS
                        and stamp % case.dt_ns == 0,
                        "non-increasing/out-of-grid native transport stamp",
                    )
                    if topic == normal.POSE_TOPIC and stamp in snap:
                        pose_packets[stamp] = base64.b64encode(payload).decode()
                    last[topic] = stamp
            except Exception as exc:  # noqa: BLE001 - callback exceptions cannot propagate across transport thread
                if not errors:
                    errors.append(str(exc))

        return receive

    deadline = time.monotonic() + 44

    def until(ok, why):
        while time.monotonic() < deadline:
            need(not errors, str(errors[:1]))
            if ok():
                return
            time.sleep(0.015)
        raise TimeoutError("timeout waiting for " + why)

    try:
        reg = {normal.POSE_TOPIC: Pose_V, normal.CONTACT_TOPIC: Contacts}
        if wired:
            reg[normal.STATE] = StringMsg
        for topic, cls in reg.items():
            need(
                node.subscribe_raw(
                    topic,
                    callback(topic, cls),
                    cls.DESCRIPTOR.full_name,
                    SubscribeOptions(),
                ),
                "subscribe failed: " + topic,
            )
        # Held deliberately discovers identical wired endpoints, WITHOUT sending a command.
        pubs = (
            {k: node.advertise("/loop/" + k, Empty) for k in ("detach", "attach")}
            if wired
            else {}
        )
        goal = normal.typed_routes(wired)

        def routes():
            return normal.observed_routes(node, wired, pubs)

        normal.wait_routes(routes, goal, until)
        time.sleep(0.10)
        receipt["routes_before"] = routes()
        normal.require_routes(receipt["routes_before"], goal, "paused")
        need(
            last[normal.POSE_TOPIC] == 0
            and normal.MARK
            not in readfile(folder / "native.log", normal.MAX_LOG).decode(),
            "simulator advanced before typed discovery",
        )
        save()
        total = 0
        for k, (cmd, count) in enumerate(
            zip(ledger["commands_before_batch"], ledger["step_batches"], strict=True)
        ):
            if cmd:
                before = len(states)
                action = {
                    "before_batch": k,
                    "command": cmd,
                    "published": False,
                    "state": None,
                }
                receipt["actions"].append(action)
                save()
                need(pubs[cmd].publish(Empty()), "command not published")
                action["published"] = True
                save()
            batch = {
                "count": count,
                "service_reply": False,
                "pose_ns": None,
                "pose_b64": None,
            }
            receipt["batches"].append(batch)
            save()
            reply = subprocess.check_output(
                [
                    "gz",
                    "service",
                    "-s",
                    normal.SERVICE,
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
                "rejected world-control reply",
            )
            batch["service_reply"] = True
            save()
            total += count
            until(
                lambda goal=total * case.dt_ns: last[normal.POSE_TOPIC] >= goal,
                "source pose endpoint",
            )
            need(
                last[normal.POSE_TOPIC] == total * case.dt_ns,
                "overshot paused endpoint",
            )
            batch["pose_ns"] = last[normal.POSE_TOPIC]
            batch["pose_b64"] = pose_packets[batch["pose_ns"]]
            if cmd:
                change = cmd + "ed"
                until(lambda prev=before: len(states) > prev, "state " + change)
                need(states[before:] == [change], "incorrect weld-state receipt")
                action["state"] = change
            receipt["states"] = list(states)
            save()
        time.sleep(0.35)
        receipt["routes_after"] = routes()
        normal.require_routes(receipt["routes_after"], goal, "terminal")
        need(
            not errors and states == receipt["states"],
            "unexpected terminal transport event",
        )
        receipt["completed"] = True
    finally:
        receipt["states"] = list(states)
        receipt["callback_errors"] = errors
        save()


def verify_pose_wire(normal, data, stamp, ledger, post):
    """Join the stock model-relative link frames to this exact native post row."""
    import numpy as np
    from gz.msgs10.pose_v_pb2 import Pose_V
    from scipy.spatial.transform import Rotation

    msg = normal.message(Pose_V, data)
    expected = {normal.MODEL, *(normal.MODEL + "::" + n for n in ledger["links"])}
    transforms = {}
    for p in msg.pose:
        h = p.header
        pairs = [
            (k.key, list(k.value))
            for k in h.data
            if k.key in ("frame_id", "child_frame_id")
        ]
        parent = normal.WORLD if p.name == normal.MODEL else normal.MODEL
        need(
            p.name not in transforms
            and sorted(pairs)
            == sorted([("frame_id", [parent]), ("child_frame_id", [p.name])]),
            "stock pose frame identity",
        )
        need(
            h.HasField("stamp")
            and h.stamp.sec >= 0
            and 0 <= h.stamp.nsec < 10**9
            and h.stamp.sec * 10**9 + h.stamp.nsec == stamp,
            "wrong source stamp",
        )
        need(
            p.HasField("position")
            and p.HasField("orientation")
            and not p.position.HasField("header")
            and not p.orientation.HasField("header"),
            "missing or ambiguous pose values",
        )
        pos, ori = p.position, p.orientation
        need(
            all(
                math.isfinite(v)
                for v in (pos.x, pos.y, pos.z, ori.x, ori.y, ori.z, ori.w)
            ),
            "nonfinite stock pose",
        )
        xyzw = (ori.x, ori.y, ori.z, ori.w)
        need(abs(math.hypot(*xyzw) - 1) <= 1e-6, "invalid stock quaternion")
        transforms[p.name] = (np.array((pos.x, pos.y, pos.z)), Rotation.from_quat(xyzw))
    need(set(transforms) == expected, "missing stock pose frame")
    parent_p, parent_r = transforms[normal.MODEL]
    for name, body in ledger["links"].items():
        pos, rot = transforms[normal.MODEL + "::" + name]
        local = body["inertial_pose"]
        world_rot = parent_r * rot
        com = parent_p + parent_r.apply(pos) + world_rot.apply(local[:3])
        quat = (world_rot * Rotation.from_euler("xyz", local[3:])).as_quat()
        sample = post[name]
        need(
            normal.near(sample["com"], list(com), 1e-8)
            and normal.same_q(sample["q"], list(np.roll(quat, 1)), 1e-8),
            "stock pose disagrees with native post at exact endpoint",
        )
    if msg.HasField("header"):
        need(
            not any(k.key in ("frame_id", "child_frame_id") for k in msg.header.data),
            "conflicting batch frame",
        )
    if msg.HasField("header") and msg.header.HasField("stamp"):
        h = msg.header.stamp
        need(
            h.sec >= 0 and 0 <= h.nsec < 10**9 and h.sec * 10**9 + h.nsec == stamp,
            "conflicting batch header stamp",
        )


def check_receipt(normal, case, ledger, r, rows, endpoints):
    need(
        isinstance(r, dict) and type(r["completed"]) is bool,
        "bad controller checkpoint",
    )
    goal = normal.typed_routes(case.weld_mode != "open")
    need(
        encoded(r["routes_before"]) == encoded(goal),
        "missing observed typed routes before motion",
    )
    need(
        r["routes_after"] is None or encoded(r["routes_after"]) == encoded(goal),
        "incorrect terminal typed routes",
    )
    actions = r["actions"]
    batches = r["batches"]
    plan = ledger["commands_before_batch"]
    need(
        isinstance(batches, list)
        and 1 <= len(batches) <= 4
        and isinstance(actions, list),
        "invalid paused batches/actions",
    )
    expected = [(k, cmd) for k, cmd in enumerate(plan[: len(batches)]) if cmd]
    need(
        [(a["before_batch"], a["command"]) for a in actions] == expected,
        "extra, missing or wrong weld command",
    )
    need(
        all(
            type(a["before_batch"]) is int
            and a["published"] is True
            and a["state"] in (None, a["command"] + "ed")
            for a in actions
        ),
        "invalid command receipt",
    )
    states = r["states"]
    need(
        isinstance(states, list)
        and (
            states in ([], ["attached"])
            if case.weld_mode == "held"
            else states == []
            if case.weld_mode == "open"
            else states
            in (
                [],
                ["attached"],
                ["detached"],
                ["detached", "attached"],
                ["attached", "detached"],
                ["attached", "detached", "attached"],
            )
        ),
        "invalid native state order",
    )
    if case.weld_mode == "cycle":
        # The initial attached announcement is optional (discovery can be later).
        # It cannot double as an acknowledgement for the commanded reattachment.
        acks = [a["state"] for a in actions if a["state"] is not None]
        pending = [a["command"] + "ed" for a in actions if a["state"] is None]
        need(
            len(pending) <= 1
            and (not pending or actions[-1]["state"] is None)
            and any(
                states == initial + acks + tail
                for initial in ([], ["attached"])
                for tail in (([], pending) if pending else ([],))
            ),
            "state sequence does not correspond to published commands",
        )
    need(
        type(r["callback_errors"]) is list and not r["callback_errors"],
        "transport callback errors missing or nonempty",
    )
    requested = 0
    for k, b in enumerate(batches):
        count = ledger["step_batches"][k]
        need(
            type(b["count"]) is int
            and b["count"] == count
            and type(b["service_reply"]) is bool,
            "incorrect batch or service reply",
        )
        need(
            rows <= requested or b["service_reply"],
            "advancing without confirmed service reply",
        )
        requested += count
        stamp = b["pose_ns"]
        need(
            stamp is None
            or (
                type(stamp) is int
                and stamp == requested * case.dt_ns
                and b["service_reply"]
                and rows >= requested
            ),
            "unsubstantiated paused pose endpoint",
        )
        if stamp is None:
            need(b["pose_b64"] is None, "unmatched source packet")
        else:
            need(stamp in endpoints, "missing native endpoint for stock source packet")
            verify_pose_wire(normal, b["pose_b64"], stamp, ledger, endpoints[stamp])
        if k < len(batches) - 1 or r["completed"]:
            need(
                stamp is not None
                and all(
                    a["state"] is not None for a in actions if a["before_batch"] == k
                ),
                "advanced without endpoint or acknowledgement",
            )
    need(rows <= requested, "native simulation advanced beyond requested prefix")
    if r["completed"]:
        need(
            len(batches) == 4
            and r["routes_after"] == goal
            and rows * case.dt_ns == fixtures.HORIZON_NS,
            "incomplete terminal evidence",
        )


def process_outcome(log, proc, receipt, rows, dt):
    for key in ("server_rc", "controller_rc"):
        need(type(proc[key]) is int, "missing process exit code")
    stop = proc["stop_reason"]
    need(
        stop in ("spontaneous_exit", "controller_finished", "controller_timeout"),
        "unknown process end",
    )
    if (
        stop == "controller_finished"
        and proc["controller_rc"] == 0
        and proc["server_rc"] in (0, -2, 130)
        and receipt["completed"]
        and rows * dt == fixtures.HORIZON_NS
        and not re.search(
            r"(?m)^ODE INTERNAL ERROR|^Aborted \(Signal|^Segmentation fault|^Floating point exception",
            log,
        )
        and CONTACT_ABORT not in log
    ):
        return "observed_full_horizon"
    # A signal in a partial stdout alone is not a solver finding: require an
    # independent, non-cleanup termination and the native ODE stack + abort.
    # Server wrapper status alone is not evidence (gz can return 0 after its child
    # aborts). The exact native error, DART frame and abort must follow the final
    # complete observer record in that order, not occur elsewhere in a pasted log.
    last = log.rfind("[duk-passive] ")
    suffix = log[log.find("\n", last) + 1 :] if last >= 0 else ""
    native_error = re.search(
        r"(?m)^ODE INTERNAL ERROR 1: "
        + re.escape(CONTACT_ABORT)
        + r"(?: \[collision_space\.cpp:[0-9]+\])?$",
        suffix,
    )
    stack = re.search(
        r"(?m)^#\d+\s+Object [^\n]*\bin dart::collision::OdeCollisionDetector::collide\(",
        suffix,
    )
    abort = re.search(r"(?m)^Aborted \(Signal [^\n]*\)\s*\Z", suffix)
    if (
        stop == "spontaneous_exit"
        and proc["controller_rc"] in (143, -signal.SIGTERM)
        and not receipt["completed"]
        and rows * dt < fixtures.HORIZON_NS
        and native_error
        and stack
        and abort
        and native_error.end() < stack.start() < abort.start()
    ):
        return "observed_native_ode_abort_after_prefix"
    return "inconclusive_process_or_transport_end"


def try_stop(p, sig):
    if p.poll() is None:
        try:
            os.killpg(p.pid, sig)
        except ProcessLookupError:
            pass
    try:
        p.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL)
        p.wait(timeout=5)


def capture(normal, root, case, ledger, folder, lib, home):
    env = {
        **os.environ,
        "GZ_PARTITION": "duk_isolation_" + uuid.uuid4().hex,
        "HOME": str(home),
        "GZ_SIM_SYSTEM_PLUGIN_PATH": os.pathsep.join(
            filter(None, (str(lib), os.getenv("GZ_SIM_SYSTEM_PLUGIN_PATH")))
        ),
    }
    child = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--control",
        str(folder),
        "--case",
        case.name,
        "--source-root",
        str(root),
    ]

    def cap_control():
        resource.setrlimit(resource.RLIMIT_FSIZE, (MIB, MIB))

    with (
        (folder / "native.log").open("xb") as out,
        (folder / "control.log").open("xb") as ctl,
    ):
        server = subprocess.Popen(
            ["gz", "sim", "-v", "4", "-s", str(folder / "case.sdf")],
            env=env,
            stdout=out,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            preexec_fn=normal.capped,  # noqa: PLW1509 - single-threaded parent
        )
        try:
            control = subprocess.Popen(
                child,
                env=env,
                stdout=ctl,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                preexec_fn=cap_control,  # noqa: PLW1509 - single-threaded parent
            )
            try:
                deadline = time.monotonic() + 55
                while (
                    time.monotonic() < deadline
                    and server.poll() is None
                    and control.poll() is None
                ):
                    time.sleep(0.05)
                why = (
                    "spontaneous_exit"
                    if server.poll() is not None
                    else "controller_finished"
                    if control.poll() is not None
                    else "controller_timeout"
                )
                if why == "spontaneous_exit":
                    # A fast native abort can precede the gz-service CLI flushing
                    # its successful final request. Give it time to checkpoint
                    # that response, without issuing a single further step.
                    grace = time.monotonic() + 8.5
                    while control.poll() is None and time.monotonic() < grace:
                        try:
                            ck = normal.td.parse(
                                readfile(folder / "controller.json", MIB)
                            )
                            if (
                                ck["batches"]
                                and ck["batches"][-1]["service_reply"] is True
                            ):
                                break
                        except (OSError, ValueError, TypeError, KeyError):
                            pass
                        time.sleep(0.05)
            finally:
                try_stop(control, signal.SIGTERM)
        finally:
            try_stop(server, signal.SIGINT)
    put(
        folder / "process.json",
        {
            "stop_reason": why,
            "server_rc": server.returncode,
            "controller_rc": control.returncode,
        },
    )
    if not (folder / "controller.json").exists():
        put(
            folder / "controller.json",
            {"error": "no checkpoint before controller exit"},
        )


def evaluate(normal, root, out, key, rev):
    ds = normal.td.parse
    result = {
        "schema": SCHEMA,
        "diagnostic_only": True,
        "physical_acceptance": False,
        "run_key": key,
        "revision": rev,
        "source_pins": PINS,
        "diagnostic_sources": {
            n: sha(readfile(HERE / n, MIB))
            for n in ("run_isolation.py", "isolation_fixtures.py")
        },
        "trials": {},
    }
    provdata = readfile(out / "provenance.json", MIB)
    prov = ds(provdata)
    result["provenance_sha256"] = sha(provdata)
    build_log = readfile(out / "build.log", MIB)
    result["build_log_sha256"] = sha(build_log)
    need(prov["run_key"] == key and prov["revision"] == rev, "provenance identity")
    for case in fixtures.cases():
        row = result["trials"][case.name] = {
            "end_reason": "invalid_or_missing_evidence"
        }
        try:
            folder = out / case.name
            need(
                folder.is_dir() and not folder.is_symlink(),
                "missing/linked trial directory",
            )
            data = {f: readfile(folder / f, cap) for f, cap in FILES.items()}
            row["source_bytes_sha256"] = {f: sha(s) for f, s in data.items()}
            sdf, ledger = fixtures.build(case, checkout=root)
            need(
                data["case.sdf"] == sdf.encode()
                and data["ledger.json"] == encoded(ledger),
                "fixture/ledger differs from reconstruction",
            )
            log = data["native.log"].decode()
            proc = ds(data["process.json"])
            row["process"] = proc
            endpoints = {}
            row.update(native_prefix(normal, log, case, ledger, endpoints))
            path = normal.engine(log)
            row["engine"] = normal.imp.check_provenance(prov["dependency"], path)
            row.update(observed_solver(log, case.solver))
            need(
                prov.get("plugin_sha256")
                and re.fullmatch(r"[0-9a-f]{64}", prov["plugin_sha256"])
                and prov["build_ok"] is True
                and check_build_transcript(build_log)
                and prov["host"] == "ubuntu:24.04/ROS:jazzy",
                "missing observer build or host receipt",
            )
            receipt = ds(data["controller.json"])
            check_receipt(normal, case, ledger, receipt, row["rows"], endpoints)
            row["actions_observed"] = receipt["actions"]
            row["end_reason"] = process_outcome(
                log, proc, receipt, row["rows"], case.dt_ns
            )
        except (
            ValueError,
            TypeError,
            AttributeError,
            KeyError,
            IndexError,
            OSError,
            RuntimeError,
            ArithmeticError,
        ) as exc:
            row["error"] = str(exc)[:1200]
    result["complete_diagnostic_matrix"] = all(
        v["end_reason"]
        in ("observed_full_horizon", "observed_native_ode_abort_after_prefix")
        for v in result["trials"].values()
    )
    return result


def host():
    import platform

    vals = platform.freedesktop_os_release()
    need(
        vals.get("ID") == "ubuntu"
        and vals.get("VERSION_ID") == "24.04"
        and os.getenv("ROS_DISTRO") == "jazzy"
        and Path("/opt/ros/jazzy/setup.bash").is_file(),
        "native capture requires the Jazzy Ubuntu 24.04 ROS/Gazebo CI image",
    )
    return "ubuntu:24.04/ROS:jazzy"


def check_build_transcript(data):
    # Standard CMake configure+build records must be present in order in this
    # fresh build; a bare boolean with an empty/truncated log is not evidence.
    markers = (
        b"-- Configuring done",
        b"-- Generating done",
        b"Building CXX object CMakeFiles/duk_passive_angular_observer.dir/PassiveAngularObserver.cc.o",
        b"Linking CXX shared library ",
        b"Built target duk_passive_angular_observer",
    )
    cursor = 0
    for marker in markers:
        found = data.find(marker, cursor)
        if found < 0:
            return False
        cursor = found + len(marker)
    return True


def build_step(normal, cmd, log):
    with tempfile.TemporaryFile() as spool:
        try:
            subprocess.run(
                cmd,
                stdout=spool,
                stderr=subprocess.STDOUT,
                timeout=180,
                check=True,
                preexec_fn=normal.capped,
            )
        finally:
            remaining = MIB - log.tell()
            spool.seek(0)
            data = spool.read(remaining + 1)
            log.write(data[:remaining])
            need(len(data) <= remaining, "oversize build transcript")


def run(normal, root, out, key, rev):
    out.mkdir()
    prov = {"run_key": key, "revision": rev, "build_ok": False, "dependency": {}}
    (out / "build.log").touch()
    try:
        prov["host"] = host()
        with tempfile.TemporaryDirectory(prefix="duk-public-isolation-") as work:
            tmp = Path(work)
            lib = tmp / "lib"
            lib.mkdir()
            with (out / "build.log").open("ab") as log:
                for cmd in (
                    [
                        "cmake",
                        "-S",
                        str(normal.HERE),
                        "-B",
                        str(tmp / "build"),
                        "-DCMAKE_LIBRARY_OUTPUT_DIRECTORY=" + str(lib),
                    ],
                    ["cmake", "--build", str(tmp / "build"), "-j2"],
                ):
                    # RLIMIT_FSIZE covers compiler objects and the final plugin, not
                    # only stdout. Bound the retained transcript independently.
                    build_step(normal, cmd, log)
            prov["plugin_sha256"] = sha(readfile(lib / normal.LIB, 12 * MIB))
            prov["build_ok"] = True
            paths = set()
            for case in fixtures.cases():
                folder = out / case.name
                folder.mkdir()
                home = tmp / ("home-" + case.name)
                home.mkdir()
                sdf, ledger = fixtures.build(case, checkout=root)
                (folder / "case.sdf").write_text(sdf)
                put(folder / "ledger.json", ledger)
                try:
                    capture(normal, root, case, ledger, folder, lib, home)
                    paths.add(
                        normal.engine(
                            readfile(folder / "native.log", 12 * MIB).decode()
                        )
                    )
                except (
                    ValueError,
                    OSError,
                    RuntimeError,
                    subprocess.SubprocessError,
                ) as exc:
                    prov.setdefault("capture_errors", {})[case.name] = str(exc)[:1000]
            need(len(paths) == 1, "missing/ambiguous observed loaded DART library")
            normal.imp.document_dependency(prov["dependency"], paths.pop())
    except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
        prov["setup_error"] = str(exc)[:1000]
    put(out / "provenance.json", prov)
    report = evaluate(normal, root, out, key, rev)
    put(out / "report.json", report)
    return report["complete_diagnostic_matrix"]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    group = ap.add_mutually_exclusive_group(required=True)
    for which in ("run", "verify", "control"):
        group.add_argument(
            "--" + which,
            type=Path,
            metavar="DIRECTORY",
            help=argparse.SUPPRESS
            if which == "control"
            else (
                "capture fresh diagnostic artifacts"
                if which == "run"
                else "replay the captured diagnostic files"
            ),
        )
    ap.add_argument(
        "--source-root",
        required=True,
        type=Path,
        help="checkout with unchanged public benchmark sources from "
        + fixtures.BASE_REV,
    )
    ap.add_argument("--case", help=argparse.SUPPRESS)
    ap.add_argument("--run-key", help="GitHub run_id:attempt")
    ap.add_argument("--revision", help="40-hex diagnostic checkout SHA")
    args = ap.parse_args()
    root = args.source_root.resolve()
    normal = baseline(root)
    if args.control:
        case = next((c for c in fixtures.cases() if c.name == args.case), None)
        need(case is not None, "unregistered control case")

        # Let the capture parent terminate an outstanding pose wait after a spontaneous
        # server exit without losing the last callback error/state checkpoint.
        def stopped(_sig, _frame):
            raise SystemExit(143)

        signal.signal(signal.SIGTERM, stopped)
        controller(
            normal, args.control.resolve(), case, fixtures.build(case, checkout=root)[1]
        )
        return
    need(
        re.fullmatch(r"[1-9][0-9]*:[1-9][0-9]*", args.run_key or "")
        and re.fullmatch("[0-9a-f]{40}", args.revision or ""),
        "invalid run identity",
    )
    if args.run:
        ok = run(normal, root, args.run.resolve(), args.run_key, args.revision)
    else:
        out = args.verify.resolve()
        rep = evaluate(normal, root, out, args.run_key, args.revision)
        need(
            readfile(out / "report.json", 2 * MIB) == encoded(rep),
            "recomputed evidence differs from archived diagnostic report",
        )
        ok = rep["complete_diagnostic_matrix"]
    print(
        "diagnostic matrix archived/replayed; physical_acceptance=false; complete="
        + str(ok)
    )
    if not ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
