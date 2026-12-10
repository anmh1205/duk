"""Runner contract tests. Subprocess stand-ins are not live ROS/Gazebo evidence."""

import hashlib
import importlib.util
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

SCRIPT = (
    Path(__file__).resolve().parents[1] / "environment-check/smoke-r42-synthetic.py"
)
SPEC = importlib.util.spec_from_file_location("r42_smoke_runner", SCRIPT)
smoke = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(smoke)


def py(code):
    return [sys.executable, "-c", code]


IDLE = py("import time; time.sleep(20)")


def test_cli_refuses_missing_jazzy_or_existing_evidence(tmp_path):
    env = {**os.environ, "ROS_DISTRO": "wrong"}
    out = tmp_path / "result"
    command = [sys.executable, str(SCRIPT), "--out", str(out)]
    absent = subprocess.run(command, env=env, capture_output=True, text=True)
    assert absent.returncode == 1 and "Jazzy" in absent.stderr and not out.exists()
    out.write_text("existing")
    collision = subprocess.run(command, env=env, capture_output=True, text=True)
    assert collision.returncode == 2 and out.read_text() == "existing"


def test_environment_is_local_and_distinct(monkeypatch, tmp_path):
    untrusted = (
        "ROS_STATIC_PEERS",
        "ROS_LOCALHOST_ONLY",
        "ROS_DISCOVERY_SERVER",
        "GZ_RELAY",
        "IGN_RELAY",
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        "FASTDDS_DEFAULT_PROFILES_FILE",
        "FASTDDS_ENVIRONMENT_FILE",
    )
    for name in untrusted:
        monkeypatch.setenv(name, "inherited")
    env = smoke.smoke_env(tmp_path)
    assert 10 <= int(env["ROS_DOMAIN_ID"]) <= 99
    assert env["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    assert env["GZ_IP"] == "127.0.0.1"
    assert env["GZ_PARTITION"] != smoke.smoke_env(tmp_path)["GZ_PARTITION"]
    assert not set(untrusted) & env.keys()
    assert env["SKIP_DEFAULT_XML"] == "1"


@pytest.mark.parametrize("code", [0, 7])
def test_premature_launch_exit_always_fails(code):
    with pytest.raises(RuntimeError, match=f"launch exited early .code {code}"):
        smoke.supervise(
            py(f"raise SystemExit({code})"), IDLE, os.environ, 4, lambda: False
        )


def test_failed_verifier_rejects_run():
    with pytest.raises(RuntimeError, match="verifier failed .code 11"):
        smoke.supervise(IDLE, py("raise SystemExit(11)"), os.environ, 4, lambda: False)


def test_timeout_kills_owned_descendant(tmp_path):
    pidfile = tmp_path / "child.pid"
    child = (
        "import os, pathlib, signal, time; "
        "signal.signal(signal.SIGINT, signal.SIG_IGN); "
        f"pathlib.Path({str(pidfile)!r}).write_text(str(os.getpid())); time.sleep(20)"
    )
    parent = py(
        f"import subprocess, time; subprocess.Popen({py(child)!r}); time.sleep(20)"
    )
    with pytest.raises(TimeoutError):
        smoke.supervise(parent, IDLE, os.environ, 1, lambda: False)
    stat = Path(f"/proc/{pidfile.read_text()}/stat")
    for _ in range(100):
        try:
            if stat.read_text().split(") ", 1)[1][0] == "Z":
                break
        except FileNotFoundError:
            break
        time.sleep(0.01)
    else:
        pytest.fail("launch descendant survived timeout")


def test_cancel_rejects_run():
    with pytest.raises(InterruptedError):
        smoke.supervise(IDLE, IDLE, os.environ, 10, lambda: True)


def measured(source):
    return {
        "result": "pass",
        "source_urdf_sha256": source,
        "world": "duk_r42_world",
        "model": "duk_r42",
        "scene_service": "/world/duk_r42_world/scene/info",
        "gazebo_clock_topic": "/world/duk_r42_world/clock",
        "reference_tf_edges": 9,
        "cad_visual_meshes": 9,
        "clock_samples_ns": [0, 2000000],
        "position_tolerance_m": 1e-6,
        "max_reference_link_origin_error_m": 1e-15,
    }


@pytest.mark.parametrize(
    "changes",
    [
        {"world": "another_world"},
        {"reference_tf_edges": 8},
        {"cad_visual_meshes": None},
        {"clock_samples_ns": [2, 2]},
        {"clock_samples_ns": [0, True]},
        {"clock_samples_ns": None},
        {"max_reference_link_origin_error_m": float("nan")},
        {"max_reference_link_origin_error_m": 1.1e-6},
        {"position_tolerance_m": 1e-2},
    ],
)
def test_incomplete_report_cannot_be_promoted(changes):
    with pytest.raises(ValueError):
        smoke.check_evidence({**measured("hash"), **changes}, "hash")


def test_bare_pass_and_source_hash_are_not_measurements():
    with pytest.raises(ValueError):
        smoke.check_evidence({"result": "pass", "source_urdf_sha256": "hash"}, "hash")


def test_success_is_scoped_and_bound_to_generated_source(monkeypatch):
    monkeypatch.setattr(smoke, "preflight", lambda: "8.10.2")
    expected = {}

    def observer_stub(launch, verify, env, timeout, cancelled):
        cad = Path(verify[verify.index("--cad-dir") + 1])
        assert f"cad_dir:={cad}" in launch
        assert "gui:=false" in launch and "mode:=static" in launch
        expected["source"] = hashlib.sha256(
            (cad / "fixture-tree.urdf").read_bytes()
        ).hexdigest()
        Path(verify[verify.index("--out") + 1]).write_text(
            json.dumps(measured(expected["source"]))
        )

    monkeypatch.setattr(smoke, "supervise", observer_stub)
    result = smoke.run(1, lambda: False)
    assert result["fixture_kind"] == "synthetic"
    assert result["private_r42_acceptance"] is False
    assert result["source_urdf_sha256"] == expected["source"]
    assert "synthetic" in result["scope"]


def test_evidence_from_another_source_is_rejected(monkeypatch):
    monkeypatch.setattr(smoke, "preflight", lambda: "8.10.2")

    def wrong_hash(launch, verify, env, timeout, cancelled):
        Path(verify[verify.index("--out") + 1]).write_text(
            json.dumps({"result": "pass", "source_urdf_sha256": "0" * 64})
        )

    monkeypatch.setattr(smoke, "supervise", wrong_hash)
    with pytest.raises(ValueError, match="does not match"):
        smoke.run(1, lambda: False)
