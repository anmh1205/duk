"""Offline harness/replay checks. All solver records and ELF evidence here are fake."""

import base64
import copy
import gzip
import importlib.util
import json
from pathlib import Path

import pytest


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


HERE = Path(__file__).resolve().parent
r = load("duk_test_impulse_runner", HERE / "run_impulse.py")
fabricate = load("duk_test_fixture_impulse", HERE / "test_impulse_gate.py")
KEY, REV = "134-2", "7" * 40
ENGINE = str(
    r.PREFIX
    / "gz_physics_vendor/lib/gz-physics-7/engine-plugins/libgz-physics-dartsim-plugin.so"
)
CORE = str(r.PREFIX / "gz_dartsim_vendor/lib/libdart.so.6.13")
LOADED = f"Loaded [\x1b[32m{r.CLASS}\x1b[0m] from library [{ENGINE}]\n"
REG = 'DUK_TOUCHDOWN_SUBSCRIBED {"contact":"/duk_touchdown/contact","pose":"/model/wheel/pose"}\n'


def fake_dependency():
    d = {"plugin": ENGINE, "ldd": f" libdart.so.6.13 => {CORE} (0xabcd)\n"}
    for key in ("physics", "dart"):
        vendor, config, version = r.VENDORS[key]
        pkg = "ros-jazzy-" + vendor.replace("_", "-")
        filename = (
            (ENGINE if key == "physics" else CORE.rsplit(".6.13", 1)[0]) + "." + version
        )
        cmake = str(r.PREFIX / vendor / "lib" / "cmake" / config)
        d[key] = {
            "resolved": filename,
            "symlink_targets": [Path(filename).name],
            "file_sha256": "e" * 64,
            "owner": f"{pkg}: {filename}",
            "debian_version": "0.0.1-test",
            "cmake_path": cmake,
            "cmake_contents": f'set(PACKAGE_VERSION "{version}")\n',
            "cmake_owner": f"{pkg}: {cmake}",
        }
    return d


@pytest.mark.parametrize("name", list(r.CASES))
def test_exactly_one_added_plugin(name):
    case = r.CASES[name]
    original = r.td.world_bytes((r.TD / "world.sdf").read_bytes(), *case)
    new = r.world(*case)
    assert new.count(r.EXTRA) == 1
    assert new.replace(b"\n    " + r.EXTRA, b"") == original


@pytest.mark.parametrize(
    "damage", ["duplicate", "other_class", "other_path", "unavailable"]
)
def test_wrong_backend_rejected(damage):
    log = {
        "duplicate": LOADED + LOADED,
        "other_class": LOADED.replace(r.CLASS, "not::DART"),
        "other_path": LOADED.replace("/opt/ros/jazzy", "/tmp"),
        "unavailable": LOADED + "Contacts won't be computed",
    }[damage]
    with pytest.raises(ValueError):
        r.engine_path(log)


@pytest.mark.parametrize(
    "damage",
    [
        "symlink",
        "unresolved",
        "ambiguous",
        "foreign",
        "cmake",
        "owner",
        "name",
        "file_version",
        "digest",
    ],
)
def test_exact_linked_provenance_required(damage):
    d = fake_dependency()
    assert (
        r.check_provenance(d, r.engine_path(LOADED))["dart"]["cmake_version"]
        == "6.13.2"
    )
    if damage == "symlink":
        d["dart"]["symlink_targets"] = ["../../../../tmp/nope"]
    elif damage == "unresolved":
        d["ldd"] += "libother.so => not found\n"
    elif damage == "ambiguous":
        d["ldd"] *= 2
    elif damage == "foreign":
        d["ldd"] = d["ldd"].replace(CORE, "/lib/libdart.so.6.13")
    elif damage == "cmake":
        d["dart"]["cmake_contents"] = 'set(PACKAGE_VERSION "6.13.1")\n'
    elif damage == "owner":
        d["dart"]["owner"] = d["dart"]["owner"].replace("ros-jazzy", "fake")
    elif damage == "name":
        d["physics"]["resolved"] = d["physics"]["resolved"].replace(
            "dartsim-plugin", "not-dart"
        )
    elif damage == "digest":
        d["dart"]["file_sha256"] = ""
    else:
        for k in ("resolved", "owner"):
            d["dart"][k] = d["dart"][k].replace(".6.13.2", ".6.13.3")
    with pytest.raises(ValueError):
        r.check_provenance(d, ENGINE)


@pytest.mark.parametrize(
    "marker",
    [
        "DUK_IMPULSE_ERROR failing",
        "DUK_IMPULSE_UNUSED {}",
        'DUK_IMPULSE_ECM {"ns":1,"ns":1}',
        'DUK_IMPULSE_ECM {"f":NaN}',
        "unrelated",
    ],
)
def test_malformed_or_missing_marker(marker):
    with pytest.raises(ValueError):
        r.impulse_rows(marker)


def log(rows, instrumented):
    types = {
        "ecm": "TOUCHDOWN_ECM",
        "poses": "TOUCHDOWN_POSE",
        "contacts": "TOUCHDOWN_CONTACT",
    }
    if instrumented:
        types["impulse"] = "IMPULSE_ECM"
    return (
        LOADED
        + REG
        + "".join(
            "DUK_" + tag + " " + json.dumps(row) + "\n"
            for k, tag in types.items()
            for row in rows[k]
        )
    )


def make_control(control, streams):
    from touchdown_gate import score_case, score_suite

    control.mkdir()
    template = (r.TD / "world.sdf").read_bytes()
    archive, summary, scores = {}, {}, []
    for name, case in r.CASES.items():
        dt, w, off = case
        data = r.td.world_bytes(template, *case)
        event = {k: streams[name][k] for k in ("ecm", "poses", "contacts")}
        s = score_case(**event, dt_ns=dt, width_m=w, camber_deg=10, negative=off)
        receipt = r.routes(dt)
        archive[name] = {
            "world_sdf": data.decode(),
            "server_log": log(streams[name], False),
            "routes": receipt,
        }
        summary[name] = {
            "world_sha256": r.td.sha(data),
            "accepted": True,
            "score": s,
            "routes": receipt,
            "loaded_engine_class": r.CLASS,
        }
        scores.append(s)
    data = gzip.compress(
        r.json_bytes({"schema": "duk.public.touchdown.raw.v1", "trials": archive}),
        mtime=0,
    )
    (control / r.BASE_RAW).write_bytes(data)
    (control / r.BASE_REPORT).write_bytes(
        r.json_bytes(
            {
                "schema": "duk.public.touchdown.v1",
                "accepted": True,
                "source_sha256": r.PINNED,
                "trials": summary,
                "suite": score_suite(scores),
                "raw_archive": {
                    "filename": r.BASE_RAW,
                    "bytes": len(data),
                    "sha256": r.td.sha(data),
                },
            }
        )
    )


@pytest.fixture(scope="module")
def recorded(tmp_path_factory):
    """Exercise the real capture driver with only build, server and OS inventory mocked."""
    base = tmp_path_factory.mktemp("fabricated_evidence")
    control, out = base / f"public-touchdown-{KEY}", base / f"public-impulse-{KEY}"
    streams = fabricate.synthetic()
    make_control(control, streams)
    seen = []

    def build(raw, *cmd):
        for arg in cmd:
            if arg.startswith("-DCMAKE_LIBRARY_OUTPUT_DIRECTORY="):
                for lib in r.LIBS:
                    (Path(arg.split("=", 1)[1]) / lib).write_bytes(b"fabricated ELF")

    def capture(d, libs, dt, rec):
        assert all((libs / name).is_file() for name in r.LIBS)
        assert (d / "world.sdf").read_bytes() == r.world(*r.CASES[d.name])
        seen.append(d.name)
        rec.update(server_log=log(streams[d.name], True), routes=r.routes(dt))

    with pytest.MonkeyPatch.context() as m:
        m.setattr(r, "command", build)
        m.setattr(r.td, "capture", capture)
        m.setattr(r, "document_dependency", lambda d, p: d.update(fake_dependency()))
        r.run(out, control, KEY, REV)
    assert seen == list(r.CASES)
    return out


def test_complete_mock_run_and_replay(recorded):
    s = r.verify(recorded, KEY, REV, True)
    assert all(t["event_accepted"] for t in s["trials"].values())
    assert len(s["impulse"]["trials"]["wide_500us"]["ledger"]) == 80
    assert "ledger" not in r.brief(s)["impulse"]["trials"]["wide_500us"]
    with pytest.raises(FileExistsError):
        r.run(recorded, recorded.with_name(f"public-touchdown-{KEY}"), KEY, REV)


def test_reject_failed_setup_with_honest_verdict(tmp_path):
    out = tmp_path / f"public-impulse-{KEY}"
    with pytest.raises(ValueError, match="did not pass"):
        r.run(out, out.with_name(f"public-touchdown-{KEY}"), KEY, REV)
    assert r.verify(out, KEY, REV, False)["accepted"] is False
    with pytest.raises(ValueError):
        r.verify(out, KEY, REV, True)
    with pytest.raises(ValueError):
        r.run(
            tmp_path / f"public-impulse-{KEY}",
            tmp_path / "public-touchdown-134-1",
            KEY,
            REV,
        )


@pytest.mark.parametrize(
    "change",
    [
        "raw_bytes",
        "revision",
        "case_world",
        "receipt",
        "engine",
        "force",
        "control_bytes",
        "event",
        "ledger",
        "source",
        "verdict",
    ],
)
def test_end_to_end_replay_rejects_modified_archive(recorded, tmp_path, change):
    data = (recorded / r.RAW).read_bytes()
    raw, report = (
        r.td.parse(gzip.decompress(data)),
        r.td.parse((recorded / r.REPORT).read_text()),
    )
    rec = raw["trials"]["wide_1000us"]
    if change == "revision":
        raw["revision"] = "9" * 40
    elif change == "case_world":
        rec["world_sdf"] = rec["world_sdf"].replace("libduk_impulse", "libunknown")
    elif change == "receipt":
        rec["routes"]["requested_steps"] -= 1
    elif change == "engine":
        raw["dependency"]["ldd"] += "other.so => not found\n"
    elif change == "force":
        rec["server_log"] = rec["server_log"].replace(
            "DUK_IMPULSE_ECM", "DUK_IMPULSE_ERROR", 1
        )
    elif change == "control_bytes":
        raw["control"]["compressed_b64"] = base64.b64encode(
            b"not a control archive"
        ).decode()
    elif change == "event":
        report["trials"]["wide_1000us"]["original_event"]["first_stock_ns"] = 1
    elif change == "ledger":
        report["impulse"]["trials"]["wide_1000us"]["ledger"][0]["residual_n_s"] = 2
    elif change == "source":
        raw["source_sha256"][r.HERE.name]["ImpulseObserver.cc"] = "0" * 64
    elif change == "verdict":
        report["accepted"] = 1  # beware bool == int
    data = gzip.compress(r.json_bytes(raw), mtime=0)
    report["raw_archive"] = r.digest(data)
    if change == "raw_bytes":
        data += b"x"
    (tmp_path / r.REPORT).write_bytes(r.json_bytes(report))
    (tmp_path / r.RAW).write_bytes(data)
    with pytest.raises(ValueError):
        r.verify(tmp_path, KEY, REV, True)


def test_wrong_attempt_and_verdict_do_not_replay(recorded):
    with pytest.raises(ValueError):
        r.verify(recorded, "134-1", REV, True)
    with pytest.raises(ValueError):
        r.verify(recorded, KEY, REV, False)


def test_no_missing_or_unknown_pair_marker_on_replay(recorded):
    raw = r.td.parse(gzip.decompress((recorded / r.RAW).read_bytes()))
    for extra in ("DUK_IMPULSE_ERROR undelivered\n", "DUK_IMPULSE_OTHER {}\n"):
        sample = copy.deepcopy(raw)
        sample["trials"]["offset_1000us"]["server_log"] += extra
        report = r.evaluate(sample)
        assert report["accepted"] is False
        assert report["original_event_suite"]["accepted"] is True
        assert "marker" in report["trials"]["offset_1000us"]["error"]
