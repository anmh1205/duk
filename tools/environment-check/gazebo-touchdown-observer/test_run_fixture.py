"""World structure and orchestration failure-path checks. No native simulation."""

import gzip
import hashlib
import importlib.util
import json
import sys
import types
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import pytest

spec = importlib.util.spec_from_file_location(
    "duk_public_td_runner", Path(__file__).with_name("run_fixture.py")
)
r = importlib.util.module_from_spec(spec)
spec.loader.exec_module(r)
REGISTERED = 'DUK_TOUCHDOWN_SUBSCRIBED {"contact":"/duk_touchdown/contact","pose":"/model/wheel/pose"}\n'


@pytest.mark.parametrize("name,dt,w,off", r.TRIALS)
def test_world_inputs(name, dt, w, off):
    root = ET.fromstring(r.world_bytes((r.HERE / "world.sdf").read_bytes(), dt, w, off))
    world = root.find("world")
    assert world.get("name") == "touchdown"
    assert world.findtext("gravity") == "0 0 -9.81"
    assert float(world.findtext("physics/max_step_size")) == dt / 1e9
    assert world.findtext("physics/dart/collision_detector") == "ode"
    assert world.findtext("physics/dart/solver/solver_type") == "dantzig"
    assert world.findtext("plugin/engine/filename") == "gz-physics-dartsim-plugin"
    assert {m.get("name") for m in world.findall("model")} == {"wheel", "ground"}
    wheel = world.find("model[@name='wheel']")
    tire = wheel.find("link/collision[@name='tire']")
    assert wheel.findtext("pose") == "0 0 0.17 0 0 0"
    assert (
        tire.findtext("pose") == "0 0 0 -80 0 0"
        and tire.find("pose").get("degrees") == "true"
    )
    assert float(tire.findtext("geometry/cylinder/length")) == w
    assert float(tire.findtext("geometry/cylinder/radius")) == 0.12
    assert float(wheel.findtext("link/inertial/inertia/ixx")) == pytest.approx(
        (0.0432 + w * w) / 12
    )
    assert wheel.findtext("link/sensor/contact/collision") == "tire"
    box = world.find("model[@name='ground']")
    assert float(box.findtext("pose").split()[0]) == (3 if off else 0)
    assert box.findtext("link/collision/geometry/box/size") == "2 2 0.1"


def test_poll_may_see_partial_record_but_final_parser_must_not_ignore_it():
    line = 'DUK_TOUCHDOWN_POSE {"ns":120000000,"z_m":0.1}'
    assert r.completed_rows(REGISTERED + line[:24])["poses"] == []
    with pytest.raises(ValueError):
        r.decode(REGISTERED + line[:24])
    assert r.completed_rows(REGISTERED + line + "\n")["poses"] == [
        {"ns": 120000000, "z_m": 0.1}
    ]


@pytest.mark.parametrize(
    "bad",
    [
        "DUK_TOUCHDOWN_ERROR unexpected",
        "DUK_TOUCHDOWN_UNUSED {}",
        'DUK_TOUCHDOWN_POSE {"ns":1,"ns":2}',
        'DUK_TOUCHDOWN_ECM {"z":1e888}',
        'DUK_TOUCHDOWN_ECM {"x":NaN}',
        REGISTERED,
    ],
)
def test_bad_native_log_is_not_partial_success(bad):
    with pytest.raises(ValueError):
        r.decode(REGISTERED + bad)


def test_wrong_or_duplicate_native_discovery_never_releases():
    for pubs, subs in ((1, 0), (1, 2), (0, 1), (2, 1)):

        class Bad:
            def topic_info(self, topic):
                ep = SimpleNamespace(msg_type_name=r.TOPICS[topic])
                return [ep] * pubs, [ep] * subs

        assert r.routes(Bad()) is None


@pytest.mark.parametrize("failing", [None, "wide_1000us", "suite"])
def test_dry_orchestration_keeps_partial_archive_and_never_promotes_failure(
    tmp_path, monkeypatch, failing
):
    # Explicitly stub build, capture and scorer; this only checks file handling,
    # matrix completeness and CLI exit status.
    def build(args, **kwargs):
        if args[1] == "--build":
            b = Path(args[2])
            b.mkdir()
            (b / "libduk_touchdown_observer.so").write_bytes(b"not-a-plugin")

    def capture(work, build, dt, raw):
        raw.update(
            routes={"mock": True}, loaded_engine_class="not-native", server_log="mock"
        )
        if work.name == failing:
            raise TimeoutError("fabricated missing last tick")
        return dict(ecm=[], contacts=[], poses=[])

    gate = types.ModuleType("touchdown_gate")
    gate.score_case = lambda **kw: {"accepted": True}
    gate.score_suite = lambda cases: {"accepted": failing != "suite", "n": len(cases)}
    monkeypatch.setitem(sys.modules, "touchdown_gate", gate)
    monkeypatch.setattr(r.subprocess, "run", build)
    monkeypatch.setattr(r, "capture", capture)
    out, raw = tmp_path / "out.json", tmp_path / "raw.json.gz"
    monkeypatch.setattr(
        sys, "argv", ["run_fixture", "--out", str(out), "--raw-out", str(raw)]
    )
    if failing:
        with pytest.raises(RuntimeError):
            r.main()
    else:
        r.main()
    report = json.loads(out.read_text())
    data = raw.read_bytes()
    assert report["accepted"] is (not failing)
    assert report["raw_archive"]["sha256"] == hashlib.sha256(data).hexdigest()
    assert report["raw_archive"]["bytes"] == len(data)
    archive = json.loads(gzip.decompress(data))
    assert len(archive["trials"]) == len(report["trials"]) == 6
    assert all(v["server_log"] == "mock" for v in archive["trials"].values())
    if failing == "wide_1000us":
        assert "suite" not in report
        assert not report["trials"][failing]["accepted"]
        assert sum(t["accepted"] for t in report["trials"].values()) == 5
    with pytest.raises(ValueError, match="fresh"):
        r.main()


@pytest.mark.parametrize(
    "name",
    [
        "/opt/gazebo/libgz-physics-dartsim-plugin.so",
        "/opt/gazebo/libgz-physics7-dartsim-plugin.so.7.5.0",
    ],
)
def test_loaded_backend_evidence_is_the_shared_library(name):
    assert r.loaded_backend(f"Loaded [native] from library [{name}]") == "native"
    with pytest.raises(ValueError):
        r.loaded_backend("Loaded [wrong] from library [/vendor/dartsim/libother.so]")
    line = f"Loaded [native] from library [{name}]"
    with pytest.raises(ValueError):
        r.loaded_backend(line + "\n" + line)
    with pytest.raises(ValueError):
        r.loaded_backend(line + "\nContacts won't be computed")


# Exact SGR boundaries from the native Jazzy / Gazebo Physics.cc load line.
COLORED_DART_LOAD = (
    "\x1b[1;36m[Dbg] [Physics.cc:1004] \x1b[0m\x1b[1;36mLoaded ["
    "\x1b[0m\x1b[1;36mgz::physics::dartsim::Plugin\x1b[0m\x1b[1;36m] from library ["
    "\x1b[0m\x1b[1;36m/opt/ros/jazzy/opt/gz_physics_vendor/lib/gz-physics-7/"
    "engine-plugins/libgz-physics-dartsim-plugin.so\x1b[0m\x1b[1;36m]"
    "\x1b[0m\x1b[1;36m\x1b[0m"
)


def test_loaded_backend_preserves_class_from_real_split_color_line():
    assert r.loaded_backend(COLORED_DART_LOAD) == "gz::physics::dartsim::Plugin"


@pytest.mark.parametrize(
    "log",
    [
        COLORED_DART_LOAD + "\n" + COLORED_DART_LOAD,
        COLORED_DART_LOAD.replace("plugin.so", "plugin.so.other"),
        COLORED_DART_LOAD.replace("plugin.so", "plugin.\x1b[2Jso"),
        COLORED_DART_LOAD + "\nContacts won't \x1b[0m\x1b[1;33mbe computed",
        COLORED_DART_LOAD
        + "\n[CollisionDetectorFeature]. \x1b[33mOptions will be ignored",
        COLORED_DART_LOAD + "\n[SolverFeature]. Options will be \x1b[0mignored",
    ],
)
def test_colored_log_does_not_hide_ambiguity_wrong_library_or_warnings(log):
    with pytest.raises(ValueError):
        r.loaded_backend(log)


@pytest.mark.parametrize(
    "damage", ["none", "digest", "world", "score", "status", "raw_stamp", "routes"]
)
def test_public_archive_replay_detects_stale_or_modified_evidence(tmp_path, damage):
    # One fabricated positive case + incomplete (not qualified) aggregate.
    # Replay of accepted case(s) is still required even for a rejected suite.
    import test_touchdown_gate as fixtures

    name, dt, width, off = r.TRIALS[0]
    e, c, p, kw = fixtures.inputs(dt, width, off)
    score = fixtures.gate.score_case(e, c, p, **kw)
    if damage == "raw_stamp":
        e[0]["ns"] += 1
    elif damage == "score":
        score["first_stock_ns"] += 1
    log = (
        "Loaded [native] from library [/example/libgz-physics-dartsim-plugin.so]\n"
        + REGISTERED
    )
    for prefix, messages in (("ECM", e), ("CONTACT", c), ("POSE", p)):
        log += "".join(
            f"DUK_TOUCHDOWN_{prefix} {json.dumps(row)}\n" for row in messages
        )
    world = r.world_bytes((r.HERE / "world.sdf").read_bytes(), dt, width, off)
    raw = tmp_path / "raw.json.gz"
    endpoint = {
        topic: {"type": typ, "publishers": 1, "subscribers": 1}
        for topic, typ in r.TOPICS.items()
    }
    routes = {
        "before_step": endpoint,
        "after_drain": endpoint,
        "requested_steps": r.END // dt,
    }
    if damage == "routes":
        routes["after_drain"] = {}
    ar = {
        "schema": "duk.public.touchdown.raw.v1",
        "trials": {
            name: {
                "world_sdf": world.decode() + (" " if damage == "world" else ""),
                "server_log": log,
                "routes": routes,
            }
        },
    }
    data = gzip.compress(json.dumps(ar).encode(), mtime=0)
    raw.write_bytes(data)
    rep = {
        "schema": "duk.public.touchdown.v1",
        "accepted": damage == "status",
        "trials": {
            name: {
                "accepted": True,
                "world_sha256": r.sha(world),
                "routes": routes,
                "loaded_engine_class": "native",
                "score": score,
            }
        },
        "raw_archive": {
            "filename": raw.name,
            "bytes": len(data),
            "sha256": "00" * 32 if damage == "digest" else r.sha(data),
        },
    }
    out = tmp_path / "report.json"
    out.write_text(json.dumps(rep))
    if damage == "none":
        r.verify_archive(out, raw, False)
    else:
        with pytest.raises(ValueError):
            r.verify_archive(out, raw, False)


@pytest.mark.parametrize(
    "code,ok", [(0, True), (-2, True), (130, True), (-11, False), (1, False)]
)
def test_crashing_native_shutdown_is_not_qualified(monkeypatch, code, ok):
    p = SimpleNamespace(poll=lambda: None, wait=lambda timeout: code, pid=123)
    monkeypatch.setattr(r.os, "killpg", lambda *_: None)
    if ok:
        r.stop(p)
    else:
        with pytest.raises(RuntimeError, match="crashed"):
            r.stop(p)
