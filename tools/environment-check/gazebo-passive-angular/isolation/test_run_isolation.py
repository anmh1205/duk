"""Offline checks. Manufactured messages/logs are not native simulation trials."""

import base64
import copy
import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import isolation_fixtures as fx
import pytest
import run_isolation as runner


@pytest.fixture(scope="module")
def normal():
    return runner.baseline(fx._checkout(None))


def get(mode="cycle", solver="dantzig"):
    return next(
        c
        for c in fx.cases()
        if c.dt_ns == 1000000 and c.solver == solver and c.weld_mode == mode
    )


def source_packet(normal, ledger, t):
    Pose_V = pytest.importorskip("gz.msgs10.pose_v_pb2").Pose_V
    m = Pose_V()
    for n in [normal.MODEL, *(normal.MODEL + "::" + k for k in ledger["links"])]:
        p = m.pose.add()
        p.name = n
        p.position.x = 0.0
        p.orientation.w = 1.0
        p.header.stamp.nsec = t
        for key, value in [
            ("child_frame_id", n),
            ("frame_id", normal.WORLD if n == normal.MODEL else normal.MODEL),
        ]:
            e = p.header.data.add()
            e.key = key
            e.value.append(value)
    return base64.b64encode(m.SerializeToString()).decode()


def receipt(normal, case, complete=True):
    _, ledger = fx.build(case)
    command = [
        {"before_batch": i, "command": cmd, "published": True, "state": cmd + "ed"}
        for i, cmd in enumerate(ledger["commands_before_batch"])
        if cmd
    ]
    bs = []
    total = 0
    for count in ledger["step_batches"]:
        total += count
        t = total * case.dt_ns
        bs.append(
            {
                "count": count,
                "pose_ns": t,
                "pose_b64": source_packet(normal, ledger, t),
                "service_reply": True,
            }
        )
    r = {
        "completed": complete,
        "routes_before": normal.typed_routes(case.weld_mode != "open"),
        "routes_after": normal.typed_routes(case.weld_mode != "open")
        if complete
        else None,
        "batches": bs,
        "actions": command,
        "states": [x["state"] for x in command],
        "callback_errors": [],
    }
    if not complete:
        bs[-1].update(pose_b64=None, pose_ns=None)
    return r, ledger


def stock_endpoints(normal, case, ledger):
    # Independently construct expected poses for identity WORLD->model->link
    # packets in the offline emulator, not a Gazebo observation.
    from scipy.spatial.transform import Rotation

    post = {}
    for n, body in ledger["links"].items():
        pose = body["inertial_pose"]
        x, y, z, w = Rotation.from_euler("xyz", pose[3:]).as_quat().tolist()
        post[n] = {"com": pose[:3], "q": [w, x, y, z]}
    return {
        k * case.dt_ns: copy.deepcopy(post)
        for k in (1, 4, 8, fx.HORIZON_NS // case.dt_ns)
    }


@pytest.mark.parametrize(
    ("solver", "value"),
    [("pgs", "PgsBoxedLcpSolver"), ("dantzig", "DantzigBoxedLcpSolver")],
)
def test_solver_readback_is_observed_and_sgr_safe(solver, value):
    text = f"\x1b[1;32m[Msg] \x1b[0mUsing [\x1b[31m{value}\x1b[0m] solver.\n[Msg] Using [ode] collision detector\n"
    assert runner.observed_solver(text, solver)["solver"] == value
    for bad in (
        text + text,
        "<solver_type>" + solver + "</solver_type>",
        text.replace("ode]", "bullet]"),
        text.replace(value, "NotThisSolver"),
    ):
        with pytest.raises(ValueError):
            runner.observed_solver(bad, solver)


@pytest.mark.parametrize(
    ("mode", "seq"),
    [
        ("held", [32] * 12),
        ("open", [None] * 12),
        ("cycle", [32, 32, None, None, None, None, 33, 33, 33]),
        ("cycle", [32, None]),
        ("cycle", [32, None, None, None]),
        ("cycle", [32] * 3),
    ],
)
def test_prefix_weld_is_an_observation_not_a_required_full_cycle(mode, seq):
    runner.check_weld(seq, mode)


@pytest.mark.parametrize(
    ("mode", "seq"),
    [
        ("held", [32, None]),
        ("held", [True]),
        ("open", [None, 32]),
        ("cycle", [None]),
        ("cycle", [32, None, 32, None]),
        ("cycle", [32] * 4),
        ("cycle", [32, None, None, None, 32]),
        ("cycle", [32, None, None, None, 33, None]),
        ("cycle", [32, None, None, None, None, None, None, None]),
        ("cycle", [32, None, None, None, 33, 34]),
    ],
)
def test_native_identity_must_match_treatment(mode, seq):
    with pytest.raises(ValueError):
        runner.check_weld(seq, mode)


@pytest.mark.parametrize("mode", ["open", "held", "cycle"])
@pytest.mark.parametrize("complete", [False, True])
def test_receipt_joins_routes_source_pose_and_weld_actions(normal, mode, complete):
    case = get(mode)
    r, ledger = receipt(normal, case, complete)
    runner.check_receipt(
        normal,
        case,
        ledger,
        r,
        240 if complete else 63,
        stock_endpoints(normal, case, ledger),
    )


@pytest.mark.parametrize(
    "mutation",
    [
        "wire_stamp",
        "missing_action",
        "extra_action",
        "wrong_before",
        "missing_reply",
        "bare_bool",
        "wrong_ack",
        "wrong_pose",
        "excess_rows",
        "no_wire",
        "extra_state",
    ],
)
def test_contradictory_receipt_fails(normal, mutation):
    case = get()
    r, ledger = receipt(normal, case)
    rows = 240
    if mutation == "wire_stamp":
        r["batches"][0]["pose_b64"] = r["batches"][1]["pose_b64"]
    elif mutation == "missing_action":
        r["actions"].pop()
    elif mutation == "extra_action":
        r["actions"].append(copy.deepcopy(r["actions"][1]))
    elif mutation == "wrong_before":
        r["actions"][0]["before_batch"] = 0
    elif mutation == "missing_reply":
        r["batches"][2]["service_reply"] = False
    elif mutation == "bare_bool":
        r["routes_before"][normal.POSE_TOPIC]["publishers"] = True
    elif mutation == "wrong_ack":
        r["actions"][1]["state"] = "detached"
    elif mutation == "wrong_pose":
        r["batches"][0]["pose_ns"] = 2000000
    elif mutation == "excess_rows":
        rows += 1
    elif mutation == "no_wire":
        r["batches"][1]["pose_b64"] = None
    elif mutation == "extra_state":
        r["states"].append("detached")
    with pytest.raises((ValueError, TypeError)):
        runner.check_receipt(
            normal, case, ledger, r, rows, stock_endpoints(normal, case, ledger)
        )


def row(normal, ledger, n, weld):
    ins = {}
    for name, b in ledger["links"].items():
        xx, xy, xz, yy, yz, zz = b["inertia"]
        ins[name] = {
            "mass": b["mass"],
            "I": [xx, yy, zz, xy, xz, yz],
            "com": b["inertial_pose"][:3],
            "q": normal.q_rpy(b["inertial_pose"][3:]),
        }
    post = {
        name: {
            "q": [1, 0, 0, 0],
            "v": [0, 0, -9.81 * n * 0.001],
            "w": [0, 0, 0],
            "com": [0, 0, 1],
        }
        for name in ins
    }
    return {
        "step": n,
        "dt_ns": 1000000,
        "sim_ns": 1000000 * n,
        "pre": copy.deepcopy(post),
        "post": post,
        "inertials": ins,
        "contacts": [],
        "gravity": ledger["gravity"],
        "weld": weld,
        "topology": "passive",
        "collision_ids": {"wheel": 1, "floor": 2},
    }


def lines(normal, rows):
    return "".join(normal.MARK + json.dumps(r) + "\n" for r in rows)


@pytest.mark.parametrize(
    "mutate",
    [
        "none",
        "gap",
        "bad_dt",
        "bad_contact",
        "bad_mass",
        "missing_link",
        "malformed_marker",
        "duplicate",
        "partial",
        "wrong_topology",
    ],
)
def test_contiguous_prefix_and_physical_input_identity(normal, mutate):
    case = get("held")
    _, ledger = fx.build(case)
    a, b = row(normal, ledger, 1, 32), row(normal, ledger, 2, 32)
    if mutate == "gap":
        b["step"] = 3
    if mutate == "bad_dt":
        b["dt_ns"] = 500000
    if mutate == "bad_contact":
        b["contacts"] = None
    if mutate == "bad_mass":
        b["inertials"]["base_link"]["mass"] += 0.1
    if mutate == "missing_link":
        del b["pre"]["link_0"]
    if mutate == "wrong_topology":
        b["topology"] = "fixed"
    log = lines(normal, [a, b])
    if mutate == "malformed_marker":
        log += "[duk-passive-error] missing observation\n"
    if mutate == "duplicate":
        log += lines(normal, [b])
    if mutate == "partial":
        log = log[:-1]
    if mutate != "none":
        with pytest.raises(ValueError):
            runner.native_prefix(normal, log, case, ledger)
    else:
        out = runner.native_prefix(normal, log, case, ledger)
        assert out["rows"] == 2 and out["rows_with_contact"] == 0
        assert out["first_post_link_departure_above_0p01_m_s_descriptive_only"] is None
        b["post"]["link_0"]["v"][1] = 0.05
        out = runner.native_prefix(normal, lines(normal, [a, b]), case, ledger)
        assert (
            out["first_post_link_departure_above_0p01_m_s_descriptive_only"]["step"]
            == 2
        )


def test_no_ode_finding_from_timeout_alone_or_clean_wrapper_exit(normal):
    case = get()
    abort = f'[duk-passive] {{}}\nODE INTERNAL ERROR 1: {runner.CONTACT_ABORT}\n#5 Object "libdart-collision-ode.so", at 0x23, in dart::collision::OdeCollisionDetector::collide(...)\nAborted (Signal sent by tkill())\n'
    partial = {"completed": False}
    p = {"stop_reason": "spontaneous_exit", "server_rc": 0, "controller_rc": -15}
    assert (
        runner.process_outcome(abort, p, partial, 63, case.dt_ns)
        == "observed_native_ode_abort_after_prefix"
    )
    for changed, log in [
        ({**p, "stop_reason": "controller_timeout"}, abort),
        (p, abort.replace("aabbBound", "other")),
        (p, ""),
        ({**p, "stop_reason": "controller_finished"}, ""),
    ]:
        assert runner.process_outcome(log, changed, partial, 63, case.dt_ns).startswith(
            "inconclusive"
        )
    full = {"stop_reason": "controller_finished", "server_rc": 0, "controller_rc": 0}
    assert (
        runner.process_outcome("", full, {"completed": True}, 240, case.dt_ns)
        == "observed_full_horizon"
    )
    assert runner.process_outcome(
        "", full, {"completed": True}, 239, case.dt_ns
    ).startswith("inconclusive")


def test_evaluate_and_cli_reject_absent_worlds_and_mutation(tmp_path, normal):
    root = fx._checkout(None)
    key = "1:2"
    rev = "a" * 40
    runner.put(tmp_path / "provenance.json", {"run_key": key, "revision": rev})
    (tmp_path / "build.log").touch()
    result = runner.evaluate(normal, root, tmp_path, key, rev)
    assert (
        len(result["trials"]) == 10
        and not result["complete_diagnostic_matrix"]
        and not result["physical_acceptance"]
    )
    runner.put(tmp_path / "report.json", result)
    cmd = [
        sys.executable,
        str(Path(runner.__file__)),
        "--verify",
        str(tmp_path),
        "--source-root",
        str(root),
        "--run-key",
        key,
        "--revision",
        rev,
    ]
    assert subprocess.run(cmd, capture_output=True, check=False).returncode == 1
    (tmp_path / "build.log").write_text("changed")
    res = subprocess.run(cmd, capture_output=True, check=False)
    assert res.returncode != 0 and b"recomputed evidence differs" in res.stderr


def test_pinned_dependency_rejection_before_import(tmp_path):
    rel = next(iter(runner.PINS))
    p = tmp_path / rel
    p.parent.mkdir(parents=True)
    p.write_text("raise AssertionError('not reached')")
    with pytest.raises(ValueError, match="pinned public source changed"):
        runner.baseline(tmp_path)


@pytest.mark.parametrize(
    "mutation",
    [
        "stock_translation",
        "stock_rotation",
        "zero_quat",
        "bad_native_pose",
        "wrong_timestamp_join",
        "missing_endpoint",
        "wrong_order_acks",
        "missing_callback_history",
        "null_callback_history",
        "no_last_reply",
        "bool_reply",
        "false_pose_treatment",
    ],
)
def test_independent_full_and_partial_proof_mutations(normal, mutation):
    from gz.msgs10.pose_v_pb2 import Pose_V

    c = get()
    r, ledger = receipt(normal, c, complete=False)
    endpoints = stock_endpoints(normal, c, ledger)
    if mutation in ("stock_translation", "stock_rotation", "zero_quat"):
        b = r["batches"][1]
        m = Pose_V.FromString(base64.b64decode(b["pose_b64"]))
        target = m.pose[1]
        if mutation == "stock_translation":
            target.position.x += 0.125
        if mutation == "stock_rotation":
            target.orientation.w = 0
            target.orientation.z = 1
        if mutation == "zero_quat":
            target.orientation.w = 0
        b["pose_b64"] = base64.b64encode(m.SerializeToString()).decode()
    if mutation == "bad_native_pose":
        endpoints[c.dt_ns]["base_link"]["com"] = [99, 0, 0]
    if mutation == "wrong_timestamp_join":
        endpoints[c.dt_ns], endpoints[c.dt_ns + 1] = {}, endpoints[c.dt_ns]
    if mutation == "missing_endpoint":
        del endpoints[c.dt_ns]
    if mutation == "wrong_order_acks":
        # Initial attach must not count twice as the commanded reattachment.
        r["states"] = ["attached", "detached"]
    if mutation == "missing_callback_history":
        del r["callback_errors"]
    if mutation == "null_callback_history":
        r["callback_errors"] = None
    if mutation == "no_last_reply":
        r["batches"][-1]["service_reply"] = False
    if mutation == "bool_reply":
        r["batches"][-1]["service_reply"] = 1
    if mutation == "false_pose_treatment":
        r["routes_before"]["/loop/attach"]["subscriber_type"] = "gz.msgs.Empty"
    with pytest.raises((KeyError, ValueError)):
        runner.check_receipt(normal, c, ledger, r, 63, endpoints)


@pytest.mark.parametrize(
    "mutation",
    [
        "null",
        "missing_force",
        "false_normal",
        "same_direction",
        "duplicate_point",
        "bad_quaternion",
        "none_collision",
    ],
)
def test_finite_native_prefix_cannot_certify_malformed_points_or_orientation(
    normal, mutation
):
    c = get("held")
    _, ledger = fx.build(c)
    rec = row(normal, ledger, 1, 32)
    point = {
        "body1": "closed_loop_demo_model::link_4::tire",
        "body2": "ground::body::floor",
        "p": [1, 2, 3],
        "n": [0, 0, 1],
        "f1": [1, -2, 3],
        "f2": [-1, 2, -3],
        "tau1": None,
        "depth": 0.0,
    }
    rec["contacts"] = [point]
    assert (
        runner.native_prefix(normal, lines(normal, [rec]), c, ledger)[
            "rows_with_contact"
        ]
        == 1
    )
    if mutation == "missing_force":
        del point["f1"]
    if mutation == "same_direction":
        point["f2"] = point["f1"]
    if mutation == "duplicate_point":
        rec["contacts"].append(point)
    if mutation == "false_normal":
        point["n"] = [False, 0, 1]
    if mutation == "bad_quaternion":
        rec["pre"]["base_link"]["q"] = [0, 0, 0, 0]
    if mutation == "null":
        rec["contacts"] = [None]
    if mutation == "none_collision":
        rec["collision_ids"] = None
    with pytest.raises(ValueError):
        runner.native_prefix(normal, lines(normal, [rec]), c, ledger)


def test_real_build_step_allows_large_objects_but_not_large_transcript(
    tmp_path, normal
):
    # The compiler's public observer object can exceed 3 MiB irrespective of
    # captured stdout. Reproduce with a subprocess, without compiling on CI.
    obj = tmp_path / "fixture.o"
    logpath = tmp_path / "build.log"
    with logpath.open("wb") as log:
        runner.build_step(
            normal,
            [
                sys.executable,
                "-c",
                "import sys;open(sys.argv[1],'wb').write(b'x'*4000000);print('built')",
                os.fspath(obj),
            ],
            log,
        )
        assert obj.stat().st_size == 4000000
        assert log.tell() == len(b"built\n")
        with pytest.raises(ValueError, match="oversize build transcript"):
            runner.build_step(normal, [sys.executable, "-c", "print('x'*1100000)"], log)
    assert logpath.stat().st_size == runner.MIB


def test_abort_must_follow_last_observation_and_not_be_a_cleanup_or_controller_failure():
    mark = "[duk-passive] {}\n"
    error = (
        "ODE INTERNAL ERROR 1: " + runner.CONTACT_ABORT + " [collision_space.cpp:460]\n"
    )
    stack = '#5 Object "libdart-collision-ode.so.6.13", at 0x123, in dart::collision::OdeCollisionDetector::collide(void*)\n'
    aborted = "Aborted (Signal sent by tkill() 123 456)\n"
    proc = {"stop_reason": "spontaneous_exit", "controller_rc": 143, "server_rc": 0}
    partial = {"completed": False}
    text = mark + error + stack + aborted
    assert (
        runner.process_outcome(text, proc, partial, 63, 1000000)
        == "observed_native_ode_abort_after_prefix"
    )
    for log, change in [
        (text + mark, {}),
        (mark + stack + error + aborted, {}),
        (mark + error + stack, {}),
        (text, {"controller_rc": 1}),
        (text, {"stop_reason": "controller_finished"}),
        (text, {"stop_reason": "controller_timeout"}),
    ]:
        assert runner.process_outcome(
            log, proc | change, partial, 63, 1000000
        ).startswith("inconclusive")


@pytest.mark.parametrize(
    "log", ["", "-- Configuring done\n", "Built target duk_passive_angular_observer\n"]
)
def test_empty_partial_or_uncorroborated_build_log_is_not_a_receipt(log):
    assert not runner.check_build_transcript(log.encode())


@pytest.mark.parametrize("mode", ["open", "held", "cycle"])
def test_controller_runs_real_batch_and_checkpoint_logic_with_emulated_transport(
    normal, mode, monkeypatch, tmp_path
):
    # Emulate only external transport and gz service. Exercise actual subscriptions,
    # command timing, native routes, protobuf pose decode and atomic checkpoints.
    # This tests program order, NOT real server scheduling or physics.
    from gz.msgs10.pose_v_pb2 import Pose_V

    class Empty:
        DESCRIPTOR = SimpleNamespace(full_name="gz.msgs.Empty")

    class StringMsg:
        DESCRIPTOR = SimpleNamespace(full_name="gz.msgs.StringMsg")

        @staticmethod
        def FromString(data):
            return SimpleNamespace(data=data.decode())

    case = get(mode)
    _, ledger = fx.build(case)
    callbacks, local_pubs, local_subs, timeline = {}, {}, {}, []
    initial = mode != "open"
    topics = [normal.POSE_TOPIC, normal.CONTACT_TOPIC]
    if initial:
        topics += [normal.STATE, "/loop/detach", "/loop/attach"]
    goal = normal.typed_routes(initial)

    class Node:
        def subscribe_raw(self, topic, fn, cls, _opts):
            assert topic in topics and topic not in callbacks
            callbacks[topic] = fn
            local_subs[topic] = cls
            return True

        def advertise(self, topic, cls):
            assert topic in topics and topic not in local_pubs
            local_pubs[topic] = cls.DESCRIPTOR.full_name

            def pub(msg):
                assert isinstance(msg, Empty)
                cmd = topic.removeprefix("/loop/")
                timeline.append(cmd)
                callbacks[normal.STATE]((cmd + "ed").encode(), None)
                return True

            return SimpleNamespace(has_connections=lambda: True, publish=pub)

        def topic_info(self, topic):
            if topic not in topics:
                return [], []
            # A real local subscription or command publisher must also exist.
            command = topic in ("/loop/attach", "/loop/detach")
            pub = local_pubs.get(topic) if command else goal[topic]["publisher_type"]
            sub = goal[topic]["subscriber_type"] if command else local_subs.get(topic)
            return (
                [SimpleNamespace(msg_type_name=pub)] if pub else [],
                [SimpleNamespace(msg_type_name=sub)] if sub else [],
            )

    t = 0

    def service(args, text, timeout):
        nonlocal t
        assert args[:9] == [
            "gz",
            "service",
            "-s",
            normal.SERVICE,
            "--reqtype",
            "gz.msgs.WorldControl",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
        ]
        assert args[9:11] == ["5000", "--req"] and text and timeout == 8
        value, count = args[-1].rsplit(" ", 1)
        assert value == "pause: true multi_step:"
        timeline.append(int(count))
        t += int(count) * case.dt_ns
        packet = base64.b64decode(source_packet(normal, ledger, t))
        assert Pose_V.FromString(packet).pose
        callbacks[normal.POSE_TOPIC](packet, None)
        return "data: true\n"

    monkeypatch.setitem(
        sys.modules,
        "gz.transport13",
        SimpleNamespace(Node=Node, SubscribeOptions=object),
    )
    monkeypatch.setitem(
        sys.modules, "gz.msgs10.empty_pb2", SimpleNamespace(Empty=Empty)
    )
    monkeypatch.setitem(
        sys.modules, "gz.msgs10.stringmsg_pb2", SimpleNamespace(StringMsg=StringMsg)
    )
    monkeypatch.setattr(subprocess, "check_output", service)
    monkeypatch.setattr(
        runner,
        "time",
        SimpleNamespace(sleep=lambda _: None, monotonic=runner.time.monotonic),
    )
    (tmp_path / "native.log").touch()
    runner.controller(normal, tmp_path, case, ledger)
    got = json.loads((tmp_path / "controller.json").read_bytes())
    assert got["completed"] is True
    expected = [1, "detach", 3, "attach", 4, 232] if mode == "cycle" else [1, 3, 4, 232]
    assert timeline == expected
    runner.check_receipt(
        normal, case, ledger, got, 240, stock_endpoints(normal, case, ledger)
    )
