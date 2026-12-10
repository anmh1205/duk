"""Offline orchestration controls. Generated rows and packets are not Gazebo evidence."""

import base64
import copy
import gzip
import json
import os
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_passive as r  # noqa: E402

KEY = "123-1"
REV = "7" * 40
ENGINE = (
    r.imp.PREFIX
    / "gz_physics_vendor/lib/gz-physics-7/engine-plugins/libgz-physics-dartsim-plugin.so"
)
LOADED = f"Gazebo Sim Server v\x1b[0m8.15.0\nLoaded [{r.imp.CLASS}] from library [{ENGINE}]\nLoaded system [duk::PassiveAngularObserver] for entity [1]\n"


def select(topo="fixed", ground="near"):
    return next(
        c
        for c in r.CASES
        if c.topology == topo and c.ground == ground and c.dt_ns == 1_000_000
    )


def setup_rows(case):
    _, ledger = r.build_fixture(case)
    props = {}
    post = {}
    for n, b in ledger["links"].items():
        xx, xy, xz, yy, yz, zz = b["inertia"]
        props[n] = {
            "q": r.q_rpy(b["inertial_pose"][3:]),
            "com": b["inertial_pose"][:3],
            "I": [xx, yy, zz, xy, xz, yz],
            "mass": b["mass"],
        }
        post[n] = {
            "q": r.q_rpy(b["inertial_pose"][3:]),
            "com": [
                b["link_pose"][k] + b["inertial_pose"][k] + ledger["model_pose"][k]
                for k in range(3)
            ],
            "v": [0, 0, 0],
            "w": [0, 0, 0],
        }
    rows = []
    for step in range(1, r.HORIZON_NS // case.dt_ns + 1):
        t = step * case.dt_ns
        # This fabricated freely translating geometry only exercises the harness and wire joins.
        p = {
            n: {
                **body,
                "com": [*body["com"][:2], body["com"][2] - 4.905 * (t * 1e-9) ** 2],
            }
            for n, body in post.items()
        }
        rows.append(
            {
                "step": step,
                "sim_ns": t,
                "dt_ns": case.dt_ns,
                "gravity": ledger["gravity"],
                "topology": case.topology,
                "inertials": props,
                "collision_ids": {"wheel": 7, "floor": 4},
                "pre": p,
                "post": p,
                "weld": (
                    None
                    if case.topology == "fixed" or step in (2, 3, 4)
                    else 9
                    if step == 1
                    else 12
                ),
                "contacts": (
                    [
                        {
                            "p": [0.6, 0, 0],
                            "n": [0, 0, 1],
                            "depth": 0.0001,
                            "f1": [0.125, -0.25, 200],
                            "f2": [-0.125, 0.25, -200],
                            "tau1": None,
                        }
                    ]
                    if case.ground == "near" and step == 110
                    else []
                ),
            }
        )
    return rows, ledger


def receipt(case, rows, ledger):
    # This benchmark requires its stock wire schema; a green run with the
    # integration assertions skipped is not a verified archive decoder.
    from gz.msgs10 import contacts_pb2 as con
    from gz.msgs10 import pose_v_pb2 as pos

    def stamp(h, t):
        h.stamp.sec, h.stamp.nsec = divmod(t, 10**9)

    def pose(msg, t, parent, child, p):
        x = msg.pose.add()
        x.name = child
        stamp(x.header, t)
        for k, v in (("frame_id", parent), ("child_frame_id", child)):
            x.header.data.add(key=k, value=[v])
        x.position.x, x.position.y, x.position.z = p
        x.orientation.w = 1

    def encoded(m):
        return base64.b64encode(m.SerializeToString()).decode()

    buf = {}
    for t in r.snapshot_stamps(case.dt_ns):
        msg = pos.Pose_V()
        stamp(msg.header, t)
        row = rows[t // case.dt_ns - 1]
        pose(
            msg,
            t,
            r.WORLD,
            r.MODEL,
            [0, 0, ledger["model_pose"][2] - 4.905 * (t * 1e-9) ** 2],
        )
        for n, b in ledger["links"].items():
            pose(msg, t, r.MODEL, r.MODEL + "::" + n, b["link_pose"][:3])
        assert len(row["post"]) == 7
        buf[str(t)] = encoded(msg)
    data = None
    if case.ground == "near":
        row = next(s for s in rows if s["contacts"])
        t = row["sim_ns"]
        msg = con.Contacts()
        stamp(msg.header, t)
        c = msg.contact.add()
        stamp(c.header, t)
        c.collision1.id = 7
        c.collision2.id = 4
        for pt in row["contacts"]:
            p = c.position.add()
            p.x, p.y, p.z = pt["p"]
            n = c.normal.add()
            n.x, n.y, n.z = pt["n"]
            c.depth.append(pt["depth"])
            w = c.wrench.add()
            for f, obs in (
                (w.body_1_wrench.force, pt["f1"]),
                (w.body_2_wrench.force, pt["f2"]),
            ):
                f.x, f.y, f.z = obs
        data = encoded(msg)
    goal = r.typed_routes(case.topology == "passive")
    return {
        "before": goal,
        "after": goal,
        "batches": r.batches(case),
        "transitions": ["detached", "attached"] if case.topology == "passive" else [],
        "poses_b64": buf,
        "first_contact_b64": data,
    }


@pytest.mark.parametrize("topo", ["passive", "fixed"])
@pytest.mark.parametrize("ground", ["near", "offset"])
def test_synthetic_ledger_and_wire(topo, ground):
    c = select(topo, ground)
    rows, ledger = setup_rows(c)
    r.validate_native(rows, c, ledger)
    fall = r.fall_control(rows, c, ledger)
    assert 0.031 < fall["initial_to_80ms_com_drop_m"] < 0.032
    if ground == "offset":
        assert fall["min_wheel_bounding_sphere_to_declared_floor_lateral_gap_m"] > 1.8
    rec = receipt(c, rows, ledger)
    result = r.verify_wire(rec, rows, c, ledger)
    assert result["first_stock_positive_ns"] == (
        110_000_000 if ground == "near" else None
    )
    assert result["max_com_position_difference_m"] < 1e-13
    assert result["links_per_snapshot"] == 7


@pytest.mark.parametrize(
    "what",
    [
        "inertia",
        "local_com",
        "local_q",
        "hidden_weld",
        "weld_reuse",
        "contact",
        "world_id",
        "fly",
        "ghost_floor",
        "shape",
    ],
)
def test_declared_native_corruption(what):
    c = select("passive", "offset")
    rows, ledger = setup_rows(c)
    if what in ("inertia", "local_com", "local_q"):
        p = copy.deepcopy(rows[132]["inertials"])
        rows[132]["inertials"] = p
        a = p["link_4"]
        if what == "inertia":
            a["I"][4] *= -1
        if what == "local_com":
            a["com"][2] += 0.1
        if what == "local_q":
            a["q"] = [0, 0, 1, 0]
    elif what == "hidden_weld":
        for x in rows:
            x["weld"] = 7
    elif what == "weld_reuse":
        for x in rows[4:]:
            x["weld"] = rows[0]["weld"]
    elif what == "contact":
        rows[-1]["contacts"] = [{}]
    elif what == "world_id":
        rows[-1]["collision_ids"] = {"wheel": 7, "floor": 6}
    elif what == "shape":
        rows[-1]["post"].pop("base_link")
    elif what == "fly":
        rows[79]["post"] = rows[0]["post"]
    elif what == "ghost_floor":
        rows[-1]["post"]["link_4"]["com"][1] = 3.0
    with pytest.raises(ValueError):
        r.validate_native(rows, c, ledger)
        r.fall_control(rows, c, ledger)


@pytest.mark.parametrize(
    "what",
    [
        "no_bytes",
        "phase",
        "point",
        "pose_frame",
        "missing_snapshot",
        "mutated_pose",
        "route",
        "command",
        "negative_has_packet",
        "corrupt",
        "sub_stamp",
    ],
)
def test_stock_native_disagreement(what):
    c = select("passive", "offset" if what == "negative_has_packet" else "near")
    rows, ledger = setup_rows(c)
    rec = receipt(c, rows, ledger)
    ps = str(80_000_000)
    from gz.msgs10.contacts_pb2 import Contacts
    from gz.msgs10.pose_v_pb2 import Pose_V

    if what == "no_bytes":
        rec["first_contact_b64"] = None
    elif what == "negative_has_packet":
        rec["first_contact_b64"] = "AQ=="
    elif what == "missing_snapshot":
        del rec["poses_b64"][ps]
    elif what == "route":
        rec["after"] = {}
    elif what == "command":
        rec["transitions"] = ["attached"]
    elif what == "corrupt":
        rec["poses_b64"][ps] = "////"
    elif what in ("pose_frame", "mutated_pose"):
        pkt = Pose_V.FromString(r.unpack(rec["poses_b64"][ps]))
        p = pkt.pose[-1]
        if what == "pose_frame":
            p.header.data[0].value[0] = "some_other_frame"
        else:
            p.position.z += 0.2
        rec["poses_b64"][ps] = base64.b64encode(pkt.SerializeToString()).decode()
    else:
        pkt = Contacts.FromString(r.unpack(rec["first_contact_b64"]))
        body = pkt.contact[0]
        if what == "phase":
            pkt.header.stamp.nsec += c.dt_ns
        if what == "sub_stamp":
            body.header.stamp.nsec += c.dt_ns
        if what == "point":
            body.position[0].x *= -1
        rec["first_contact_b64"] = base64.b64encode(pkt.SerializeToString()).decode()
    with pytest.raises(ValueError):
        r.verify_wire(rec, rows, c, ledger)


@pytest.mark.parametrize(
    "damage",
    [
        "error",
        "partial",
        "mixed",
        "nan",
        "duplicate_keys",
        "truncated",
        "swapped",
        "duplicated",
        "wrong_step_type",
        "wrong_dt",
    ],
)
def test_log_parser(damage):
    case = select()
    n = r.HORIZON_NS // case.dt_ns
    lines = [
        r.MARK
        + json.dumps({"step": i, "sim_ns": i * case.dt_ns, "dt_ns": case.dt_ns})
        + "\n"
        for i in range(1, n + 1)
    ]
    assert len(r.rows_from("".join(lines), case)) == n
    if damage == "error":
        lines.append("[duk-passive-error] bad\n")
    if damage == "partial":
        lines[-1] = lines[-1][:-1]
    if damage == "mixed":
        lines[-1] = "console" + lines[-1]
    if damage == "nan":
        lines[3] = r.MARK + '{"step":NaN}\n'
    if damage == "duplicate_keys":
        lines[3] = r.MARK + '{"step":4,"step":5}\n'
    if damage == "truncated":
        lines.pop()
    if damage == "swapped":
        lines[1], lines[2] = lines[2], lines[1]
    if damage == "duplicated":
        lines.append(lines[-1])
    if damage == "wrong_step_type":
        lines[0] = lines[0].replace('"step": 1', '"step": true')
    if damage == "wrong_dt":
        lines[0] = lines[0].replace('"dt_ns": 1000000', '"dt_ns": 500000')
    with pytest.raises(ValueError):
        r.rows_from("".join(lines), case)


@pytest.mark.parametrize("damage", ["version", "double", "plugin_missing", "path"])
def test_actual_server_version_and_backend(damage):
    assert r.engine(LOADED) == str(ENGINE)
    value = {
        "version": LOADED.replace("8.15.0", "8.14.0"),
        "double": LOADED * 2,
        "plugin_missing": LOADED.split("Loaded system")[0],
        "path": LOADED.replace("/opt/ros/jazzy", "/tmp"),
    }[damage]
    with pytest.raises(ValueError):
        r.engine(value)


def failed_archive(monkeypatch, tmp_path):
    def fail(raw, tmp):
        raise RuntimeError("simulated setup rejection, not a native run")

    monkeypatch.setattr(r, "collect", fail)
    out = tmp_path / f"public-passive-{KEY}"
    with pytest.raises(ValueError, match="did not pass"):
        r.run(out, KEY, REV)
    return out


@pytest.mark.parametrize(
    "bad",
    [
        "none",
        "revision",
        "wrong_verdict",
        "report",
        "raw",
        "source",
        "truncated",
        "stale",
        "wrong_directory",
    ],
)
def test_rejected_evidence_replays_and_is_not_promoted(monkeypatch, tmp_path, bad):
    out = failed_archive(monkeypatch, tmp_path)
    if bad == "none":
        report = r.verify(out, KEY, REV, False)
        assert not report["accepted"] and len(report["trials"]) == 16
        assert "simulated" in report["setup_error"]
        return
    if bad == "stale":
        with pytest.raises(FileExistsError):
            r.run(out, KEY, REV)
        return
    if bad == "wrong_directory":
        dst = out.with_name("wrong")
        out.rename(dst)
        out = dst
    if bad == "report":
        x = json.loads((out / r.REPORT).read_text())
        x["accepted"] = True
        (out / r.REPORT).write_bytes(r.fields(x))
    if bad in ("raw", "truncated"):
        (out / r.RAW).write_bytes(b"truncated")
    if bad == "source":
        p = out / r.RAW
        raw = json.loads(gzip.decompress(p.read_bytes()))
        raw["source_sha256"] = {}
        data = gzip.compress(r.fields(raw))
        p.write_bytes(data)
        q = out / r.REPORT
        x = json.loads(q.read_text())
        x["raw_archive"] = r.digest(data)
        q.write_bytes(r.fields(x))
    with pytest.raises(ValueError):
        r.verify(
            out, KEY, "a" * 40 if bad == "revision" else REV, bad == "wrong_verdict"
        )


def test_bound_exceeded(tmp_path):
    p = tmp_path / "log"
    p.write_bytes(b"0123")
    with pytest.raises(ValueError):
        r.limited(p, 3)
    with pytest.raises(ValueError):
        r.unpack(base64.b64encode(b"." * (r.MAX_WIRE + 1)).decode())


def test_boolean_in_unchanged_native_coordinate_is_not_numeric():
    c = select()
    rows, ledger = setup_rows(c)
    p = copy.deepcopy(rows[100]["inertials"])
    assert p["link_4"]["com"][1] == 0.0
    p["link_4"]["com"][1] = False
    assert p == rows[99]["inertials"]  # Python equality conceals the type change.
    rows[100]["inertials"] = p
    with pytest.raises(ValueError, match="inertial"):
        r.validate_native(rows, c, ledger)


@pytest.mark.parametrize("case", ["fifo", "file_link", "directory_link"])
def test_no_indirect_or_blocking_evidence(monkeypatch, tmp_path, case):
    if case == "directory_link":
        parent = tmp_path / "original"
        parent.mkdir()
        orig = failed_archive(monkeypatch, parent)
        alias = tmp_path / orig.name
        alias.symlink_to(orig, target_is_directory=True)
        with pytest.raises(ValueError, match="directory"):
            r.verify(alias, KEY, REV, False)
        return
    p = tmp_path / "evidence"
    if case == "fifo":
        os.mkfifo(p)
    else:
        target = tmp_path / "some_other_run"
        target.write_bytes(b"not from this run")
        p.symlink_to(target)
    with pytest.raises((ValueError, OSError)):
        r.limited(p, 100)


@pytest.mark.parametrize(
    "damage",
    [
        "dropped_normal",
        "depth",
        "f1_x",
        "f2_z",
        "alternate_point",
        "extra_couple",
        "wrong_collision",
        "wrong_wrench_body",
        "other_frame",
    ],
)
def test_first_stock_packet_cannot_disagree_with_native_manifold(damage):
    from gz.msgs10.contacts_pb2 import Contacts

    case = select()
    rows, ledger = setup_rows(case)
    rec = receipt(case, rows, ledger)
    msg = Contacts.FromString(r.unpack(rec["first_contact_b64"]))
    c = msg.contact[0]
    if damage == "dropped_normal":
        del c.normal[:]
    elif damage == "depth":
        c.depth[0] = 0
    elif damage == "f1_x":
        c.wrench[0].body_1_wrench.force.x *= -1
    elif damage == "f2_z":
        c.wrench[0].body_2_wrench.force.z *= -1
    elif damage == "alternate_point":
        c.wrench[0].body_1_wrench.force_offset.x = 1
    elif damage == "extra_couple":
        c.wrench[0].body_2_wrench.torque.z = 0.3
    elif damage == "wrong_collision":
        c.collision2.name = ledger["wheel_collision"]
    elif damage == "wrong_wrench_body":
        c.wrench[0].body_2_id = c.collision1.id
    elif damage == "other_frame":
        c.header.data.add(key="frame_id", value=["other"])
    rec["first_contact_b64"] = base64.b64encode(msg.SerializeToString()).decode()
    with pytest.raises(ValueError):
        r.verify_wire(rec, rows, case, ledger)


@pytest.mark.parametrize(
    "step,replacement", [(3, 9), (3, 12), (6, None), (6, 13), (5, True)]
)
def test_cycle_hidden_inside_native_handshake(step, replacement):
    case = select("passive", "offset")
    rows, ledger = setup_rows(case)
    rows[step - 1]["weld"] = replacement
    with pytest.raises(ValueError, match="weld"):
        r.validate_native(rows, case, ledger)


def test_unrecognized_observer_line_not_silently_discarded():
    with pytest.raises(ValueError, match="non-object"):
        r.check_line(r.MARK + "null\n")


def test_invalid_boolean_discovery_count():
    case = select()
    rows, ledger = setup_rows(case)
    rec = receipt(case, rows, ledger)
    rec["before"][r.POSE_TOPIC]["publishers"] = True
    with pytest.raises(ValueError, match="receipt"):
        r.verify_wire(rec, rows, case, ledger)


def test_evaluate_keeps_closure_rejection_even_with_other_gate_pass(monkeypatch):
    """Manufactured diagnostics routing only, never a native trial."""
    import closure_gate
    import passive_gate

    case = next(c for c in r.CASES if c.name == r.CAL)
    rows, ledger = setup_rows(case)
    sdf, _ = r.build_fixture(case)
    raw = {
        "revision": REV,
        "run_key": KEY,
        "source_sha256": r.sources(),
        "trials": {
            r.CAL: {
                "sdf": sdf,
                "server_log": LOADED,
                "receipt": receipt(case, rows, ledger),
            }
        },
    }
    monkeypatch.setattr(r, "rows_from", lambda *unused: rows)

    def bad(*_, **__):
        raise closure_gate.ClosureFailure(
            {
                "accepted": True,
                "failures": ["point speed"],
                "pair_maxima": {"v_m_s": 0.09},
            }
        )

    monkeypatch.setattr(closure_gate, "score_closure", bad)
    monkeypatch.setattr(passive_gate, "calibrate", lambda *_, **__: 1)
    monkeypatch.setattr(passive_gate, "score_case", lambda *_, **__: {"accepted": True})
    report = r.evaluate(raw)
    trial = report["trials"][r.CAL]
    assert not report["accepted"] and not trial["accepted"]
    assert trial["closure"] == {
        "accepted": False,
        "failures": ["point speed"],
        "error": "closure: point speed",
        "pair_maxima": {"v_m_s": 0.09},
    }
    assert trial["momentum"]["accepted"] is True


def discovery_fixture(passive=True):
    # Recreate stock endpoint *roles*, not a measured graph: DetachableJoint
    # accepts any protobuf only on the attach listener; the command is Empty.
    graph = {
        r.POSE_TOPIC: (["gz.msgs.Pose_V"], ["gz.msgs.Pose_V"]),
        r.CONTACT_TOPIC: (["gz.msgs.Contacts"], ["gz.msgs.Contacts"]),
        r.STATE: (["gz.msgs.StringMsg"], ["gz.msgs.StringMsg"])
        if passive
        else ([], []),
        "/loop/detach": (["gz.msgs.Empty"], ["gz.msgs.Empty"]) if passive else ([], []),
        "/loop/attach": (["gz.msgs.Empty"], ["google.protobuf.Message"])
        if passive
        else ([], []),
    }
    from types import SimpleNamespace as NS

    def info(topic):
        return tuple([NS(msg_type_name=t) for t in side] for side in graph[topic])

    pubs = (
        {key: NS(has_connections=lambda: True) for key in ("detach", "attach")}
        if passive
        else {}
    )
    return graph, NS(topic_info=info), pubs


@pytest.mark.parametrize("passive", [True, False])
def test_stock_discovery_roles_pass(passive):
    _, node, pubs = discovery_fixture(passive)
    assert r.observed_routes(node, passive, pubs) == r.typed_routes(passive)


@pytest.mark.parametrize(
    "topic,side,new",
    [
        ("/loop/attach", 0, ["google.protobuf.Message"]),
        ("/loop/attach", 1, ["gz.msgs.Empty"]),  # old impossible stock contract
        ("/loop/attach", 1, ["gz.msgs.StringMsg"]),
        ("/loop/attach", 1, ["*"]),
        ("/loop/attach", 1, []),
        ("/loop/attach", 1, ["google.protobuf.Message"] * 2),
        ("/loop/detach", 1, ["google.protobuf.Message"]),
        (r.STATE, 1, ["google.protobuf.Message"]),
        (r.POSE_TOPIC, 1, ["google.protobuf.Message"]),
        (r.CONTACT_TOPIC, 1, ["google.protobuf.Message"]),
    ],
)
def test_route_mutations_rejected_by_discovery_and_archive(topic, side, new):
    graph, node, pubs = discovery_fixture()
    graph[topic][side][:] = new
    observed = r.observed_routes(node, True, pubs)
    assert observed != r.typed_routes(True)
    case = select("passive")
    rows, ledger = setup_rows(case)
    rec = receipt(case, rows, ledger)
    rec["before"] = rec["after"] = observed
    with pytest.raises(ValueError, match="receipt"):
        r.verify_wire(rec, rows, case, ledger)


def test_visible_but_disconnected_attach_publisher_and_stray_fixed_listener():
    _, node, pubs = discovery_fixture()
    pubs["attach"].has_connections = lambda: False
    assert r.observed_routes(node, True, pubs) != r.typed_routes(True)
    graph, node, pubs = discovery_fixture(False)
    graph["/loop/attach"][1].append("google.protobuf.Message")
    assert r.observed_routes(node, False, pubs) != r.typed_routes(False)


def test_legacy_discovery_receipt_cannot_be_relabelled_as_v2():
    case = select()
    rows, ledger = setup_rows(case)
    rec = receipt(case, rows, ledger)
    old = {
        topic: {"publishers": 1, "subscribers": 1, "type": t}
        for topic, t in [
            (r.POSE_TOPIC, "gz.msgs.Pose_V"),
            (r.CONTACT_TOPIC, "gz.msgs.Contacts"),
        ]
    }
    rec["before"] = rec["after"] = old
    with pytest.raises(ValueError, match="receipt"):
        r.verify_wire(rec, rows, case, ledger)


def test_timeout_reports_last_rejected_endpoint_sample_without_requery():
    target = {"attach": "google.protobuf.Message"}
    snapshots = iter([{"attach": "wrong"}, target])

    def timeout(check, name):
        assert not check()
        raise TimeoutError(name)

    with pytest.raises(TimeoutError, match='"attach":"wrong"'):
        r.wait_routes(lambda: next(snapshots), target, timeout)
    assert next(snapshots) == target


def test_route_stabilization_reports_which_snapshot_and_observed_type():
    expected = r.typed_routes(True)
    from copy import deepcopy

    observed = deepcopy(expected)
    observed["/loop/detach"]["subscriber_type"] = "gz.msgs.StringMsg"
    for stage in ("before advancing", "after advancing"):
        with pytest.raises(
            ValueError, match=stage + ".*unstable native endpoints"
        ) as exc:
            r.require_routes(observed, expected, stage)
        assert r.fields(observed).decode() in str(exc.value)
        r.require_routes(expected, expected, stage)
