"""Offline orchestration controls. Generated rows and packets are not Gazebo evidence."""

import base64
import copy
import gzip
import json
import os
import signal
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
# Stock line grammar seen in 48648858405; these tiny strings are manufactured
# unit fixtures, not a contact run. In particular no per-step solver is reported.
SOLVER = "[Msg] Using [PgsBoxedLcpSolver] solver.\n"
COLLISION = "[Msg] Using [ode] collision detector\n"
LOADED = (
    "[Msg] Gazebo Sim Server v\x1b[0m8.15.0\n"
    f"[Dbg] [Physics.cc:1004] Loaded [{r.imp.CLASS}] from library [{ENGINE}]\n"
    "[Dbg] [SystemManager.cc:80] Loaded system [duk::PassiveAngularObserver] for entity [1]\n"
    + COLLISION
    + SOLVER
)
DECLARED = {"requested_primary_solver": "pgs", "requested_collision_detector": "ode"}
CLEAN_PROCESS = {
    "controller_status": 0,
    "server_before_stop": None,
    "server_after_stop": 0,
}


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
    assert r.physics_startup(LOADED, DECLARED)["loaded_plugin"] == str(ENGINE)
    value = {
        "version": LOADED.replace("8.15.0", "8.14.0"),
        "double": LOADED * 2,
        "plugin_missing": LOADED.split("Loaded system")[0],
        "path": LOADED.replace("/opt/ros/jazzy", "/tmp"),
    }[damage]
    with pytest.raises(ValueError):
        r.physics_startup(value, DECLARED)


@pytest.mark.parametrize(
    "bad",
    [
        "absent_solver",
        "absent_detector",
        "twice",
        "contradiction",
        "wrong_case",
        "other_detector",
        "prefixed",
        "unrecognized_suffix",
        "wrong_level",
        "first_tick_at_zero",
        "after_tick",
        "duplicate_after_tick",
        "ignored_feature",
        "unknown_backend",
        "nonstock_server",
        "nonstock_observer",
        "nonstock_backend",
        "wrong_declared_solver",
        "wrong_declared_detector",
    ],
)
def test_unique_stock_pgs_startup(bad):
    ansi = LOADED.replace("[Pgs", "[\x1b[0m\x1b[1;32mPgs")
    readback = r.physics_startup(ansi, DECLARED)
    assert readback == {
        "gazebo_sim": "8.15.0",
        "class": r.imp.CLASS,
        "loaded_plugin": str(ENGINE),
        **DECLARED,
        "observed_primary_solver": "PgsBoxedLcpSolver",
        "observed_collision_detector": "ode",
    }
    log = {
        "absent_solver": LOADED.replace(SOLVER, ""),
        "absent_detector": LOADED.replace(COLLISION, ""),
        "twice": LOADED + SOLVER,
        "contradiction": LOADED + SOLVER.replace("Pgs", "Dantzig"),
        "wrong_case": LOADED.replace("Pgs", "pgs"),
        "other_detector": LOADED + COLLISION.replace("ode", "fcl"),
        "prefixed": LOADED.replace(SOLVER, "echo: " + SOLVER),
        "unrecognized_suffix": LOADED + SOLVER.replace("solver.", "solver. BAD"),
        "wrong_level": LOADED.replace("[Msg] Using", "[Dbg] Using"),
        "first_tick_at_zero": r.MARK + "{}\n" + LOADED,
        "after_tick": LOADED.replace(SOLVER, r.MARK + "{}\n" + SOLVER),
        "duplicate_after_tick": LOADED + r.MARK + "{}\n" + COLLISION,
        "ignored_feature": LOADED + "[SolverFeature]. Options will be ignored\n",
        "unknown_backend": LOADED
        + "[Dbg] [Physics.cc:1004] Loaded [other] from library [/other]\n",
        "nonstock_server": "echo " + LOADED,
        "nonstock_observer": LOADED.replace("SystemManager.cc", "Custom.cc"),
        "nonstock_backend": LOADED.replace("Physics.cc", "Custom.cc"),
    }.get(bad, LOADED)
    decl = dict(DECLARED)
    if bad == "wrong_declared_solver":
        decl["requested_primary_solver"] = "dantzig"
    if bad == "wrong_declared_detector":
        decl["requested_collision_detector"] = True
    with pytest.raises(ValueError):
        r.physics_startup(log, decl)


@pytest.mark.parametrize(
    "key,value",
    [
        ("controller_status", False),
        ("controller_status", None),
        ("controller_status", 1),
        ("server_before_stop", False),
        ("server_before_stop", 0),
        ("server_after_stop", False),
        ("server_after_stop", None),
        ("server_after_stop", -6),
    ],
)
def test_process_status_is_observed_and_typed(key, value):
    for status in (0, -signal.SIGINT, 128 + signal.SIGINT):
        r.clean_process({**CLEAN_PROCESS, "server_after_stop": status})
    with pytest.raises(ValueError):
        r.clean_process({**CLEAN_PROCESS, key: value})
    with pytest.raises(ValueError):
        r.clean_process({k: v for k, v in CLEAN_PROCESS.items() if k != key})


@pytest.mark.parametrize("outcome", ["clean", "aborted", "partial_receipt"])
def test_capture_real_subprocess_status_without_gazebo(monkeypatch, tmp_path, outcome):
    """Real child exit status, signals and shared regular log, but no Gazebo/transport."""

    def script(name, body):
        p = tmp_path / name
        p.write_text("#!" + sys.executable + "\n" + body)
        p.chmod(0o700)
        return str(p)

    aborted = outcome == "aborted"
    ready = tmp_path / "ready"
    script(
        "gz",
        "import signal, sys, time\nfrom pathlib import Path\n"
        "signal.signal(signal.SIGINT, lambda *_: sys.exit(0))\n"
        f"print({LOADED!r}, end='', flush=True)\n"
        f"Path({str(ready)!r}).touch()\n"
        + ("sys.exit(17)\n" if aborted else "time.sleep(15)\n"),
    )
    controller = script(
        "controller",
        "import sys, time\nfrom pathlib import Path\n"
        "for _ in range(250):\n"
        f"    if Path({str(ready)!r}).exists(): break\n"
        "    time.sleep(0.01)\n"
        "else: sys.exit(4)\n"
        + (
            "time.sleep(0.15)\nprint('method-control failed')\nsys.exit(9)\n"
            if aborted
            else f"Path(sys.argv[4]).write_bytes({b'{partial' if outcome == 'partial_receipt' else b'{}'!r})\n"
        ),
    )
    monkeypatch.setattr(sys, "executable", controller)
    monkeypatch.setenv("PATH", str(tmp_path) + os.pathsep + os.environ["PATH"])
    rec = {}
    if aborted:
        with pytest.raises(RuntimeError, match="Gazebo exited"):
            r.capture(tmp_path, tmp_path, select(), rec)
        assert rec["process"] == {
            "controller_status": 9,
            "controller_output_bytes": len("method-control failed\n"),
            "controller_tail": "method-control failed\n",
            "server_before_stop": 17,
            "server_after_stop": 17,
        }
    else:
        if outcome == "partial_receipt":
            with pytest.raises(ValueError):
                r.capture(tmp_path, tmp_path, select(), rec)
            assert (
                base64.b64decode(rec["invalid_receipt_b64"], validate=True)
                == b"{partial"
            )
            assert "receipt" not in rec
        else:
            r.capture(tmp_path, tmp_path, select(), rec)
            assert rec["receipt"] == {}
        assert rec["process"] == CLEAN_PROCESS
    assert rec["server_log"] == LOADED


@pytest.mark.parametrize("valid_receipt", [False, True])
def test_truncated_native_utf8_preserves_both_raw_inputs(tmp_path, valid_receipt):
    server, receipt = tmp_path / "server.log", tmp_path / "receipt.json"
    log = LOADED.encode() + b"partial utf8: \xc3"
    wire = b'{"ok":true}' if valid_receipt else b'{"ok":'
    server.write_bytes(log)
    receipt.write_bytes(wire)
    rec = {}
    with pytest.raises(ValueError, match="server_log"):
        r.archive_capture_files(server, receipt, rec)
    assert "server_log" not in rec
    assert base64.b64decode(rec["invalid_server_log_b64"], validate=True) == log
    if valid_receipt:
        assert rec["receipt"] == {"ok": True}
    else:
        assert "receipt" not in rec
        assert base64.b64decode(rec["invalid_receipt_b64"], validate=True) == wire


@pytest.mark.parametrize("mode", ["timeout", "oversize"])
def test_controller_preserves_bounded_failure_observations(mode):
    # Actual process and output, not a native Gazebo trial. Don't invent a
    # status code when terminating; also reject excessive output with exit 0.
    payload = (
        "import os,time; os.write(1,b'ready\\n'); time.sleep(30)"
        if mode == "timeout"
        else (f"import os; os.write(1,b'x'*{r.MIB + 8192}+b'END')")
    )
    proc = {}
    with pytest.raises(ValueError, match="controller"):
        r.run_controller(
            [sys.executable, "-c", payload],
            os.environ.copy(),
            proc,
            timeout=0.5 if mode == "timeout" else 10,
        )
    if mode == "timeout":
        assert proc == {
            "controller_timeout": True,
            "controller_status": -signal.SIGKILL,
            "controller_output_bytes": 6,
            "controller_tail": "ready\n",
        }
    else:
        assert proc == {
            "controller_status": 0,
            "controller_output_bytes": r.MIB + 8195,
            "controller_tail": "x" * 1397 + "END",
        }
    with pytest.raises(ValueError):
        r.clean_process({**CLEAN_PROCESS, **proc})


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
        "legacy_v2",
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
    if bad in ("source", "legacy_v2"):
        p = out / r.RAW
        raw = json.loads(gzip.decompress(p.read_bytes()))
        if bad == "legacy_v2":
            raw["schema"] = "duk.public.passive-angular.raw.v2"
        else:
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
        "schema": r.RAW_SCHEMA,
        "revision": REV,
        "run_key": KEY,
        "source_sha256": r.sources(),
        "trials": {
            r.CAL: {
                "sdf": sdf,
                "server_log": LOADED,
                "process": CLEAN_PROCESS,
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


@pytest.mark.parametrize(
    "bad", ["none", "dantzig", "no_process", "capture_error", "conflicting_raw"]
)
def test_candidate_requires_all_startup_receipts_independent_of_mechanics(
    monkeypatch, bad
):
    """Route-only controls: deliberately stub mechanics and package provenance."""
    import closure_gate
    import passive_gate

    raw = {
        "schema": r.RAW_SCHEMA,
        "revision": REV,
        "run_key": KEY,
        "source_sha256": r.sources(),
        "plugin_sha256": "a" * 64,
        "dependency": {},
        "trials": {
            c.name: {
                "sdf": r.build_fixture(c)[0],
                "server_log": LOADED,
                "process": CLEAN_PROCESS.copy(),
                "receipt": {},
            }
            for c in r.CASES
        },
    }
    target = r.CASES[-1].name
    assert target != r.CAL
    rec = raw["trials"][target]
    if bad == "dantzig":
        rec["server_log"] = LOADED.replace("Pgs", "Dantzig")
    if bad == "conflicting_raw":
        rec["invalid_server_log_b64"] = "ww=="
    if bad == "no_process":
        del rec["process"]
    if bad == "capture_error":
        rec.update(
            capture_error="premature native exit", process={"server_before_stop": -6}
        )
    for f in ("validate_native", "fall_control", "verify_wire"):
        monkeypatch.setattr(r, f, lambda *_: {})
    monkeypatch.setattr(
        closure_gate, "score_closure", lambda *_, **__: {"accepted": True}
    )
    calibration = []
    scores = []

    def calibrate(rows, **kw):
        calibration.append((rows, kw["dt_ns"]))
        return -1

    def score(rows, **kw):
        scores.append((rows, kw["force_sign"]))
        return {"accepted": True}

    monkeypatch.setattr(r, "rows_from", lambda _, case: [case.name])
    monkeypatch.setattr(passive_gate, "calibrate", calibrate)
    monkeypatch.setattr(passive_gate, "score_case", score)
    monkeypatch.setattr(r.imp, "check_provenance", lambda *_: {})
    report = r.evaluate(raw)
    assert calibration == [(["fixed-0.001-near-ground_first"], 1_000_000)]
    assert scores == [
        ([k], -1)
        for k in (r.CAL, *(c.name for c in r.CASES if c.name != r.CAL))
        if bad == "none" or k != target
    ]
    assert report["accepted"] is (bad == "none")
    assert sum(t["accepted"] for t in report["trials"].values()) == (
        16 if bad == "none" else 15
    )
    trial = report["trials"][target]
    assert ("physics_startup" in trial) == (bad != "dantzig")
    if bad == "capture_error":
        assert (
            trial["capture_error"] == "premature native exit"
            and trial["process"] == rec["process"]
        )
    assert ("momentum" in trial) == (bad == "none")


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
