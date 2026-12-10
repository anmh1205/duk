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

    def observer_stub(launch, verify, env, timeout, cancelled, snapshot):
        cad = Path(verify[verify.index("--cad-dir") + 1])
        assert f"cad_dir:={cad}" in launch
        assert "gui:=false" in launch and "mode:=static" in launch
        assert timeout == 90
        assert float(verify[verify.index("--timeout") + 1]) == 85
        assert snapshot() == "world_file_prepared=False, verifier_file_present=False"
        expected["source"] = hashlib.sha256(
            (cad / "fixture-tree.urdf").read_bytes()
        ).hexdigest()
        Path(verify[verify.index("--out") + 1]).write_text(
            json.dumps(measured(expected["source"]))
        )

    monkeypatch.setattr(smoke, "supervise", observer_stub)
    result = smoke.run(90, lambda: False)
    assert result["fixture_kind"] == "synthetic"
    assert result["private_r42_acceptance"] is False
    assert result["source_urdf_sha256"] == expected["source"]
    assert "synthetic" in result["scope"]


def test_evidence_from_another_source_is_rejected(monkeypatch):
    monkeypatch.setattr(smoke, "preflight", lambda: "8.10.2")

    def wrong_hash(launch, verify, env, timeout, cancelled, snapshot):
        Path(verify[verify.index("--out") + 1]).write_text(
            json.dumps({"result": "pass", "source_urdf_sha256": "0" * 64})
        )

    monkeypatch.setattr(smoke, "supervise", wrong_hash)
    with pytest.raises(ValueError, match="does not match"):
        smoke.run(1, lambda: False)


@pytest.mark.parametrize(("timeout", "expected"), [(0.1, 0.08), (20, 16), (90, 85)])
def test_verifier_gets_a_positive_budget_inside_hard_deadline(timeout, expected):
    assert smoke.verifier_budget(timeout) == pytest.approx(expected)
    assert 0 < smoke.verifier_budget(timeout) < timeout


def test_watchdog_prints_before_cleanup_and_never_treats_files_as_pass(
    capsys, monkeypatch, tmp_path
):
    import contextlib
    from types import SimpleNamespace

    world = tmp_path / "world"
    part = world / "r42-static-example"
    part.mkdir(parents=True)
    (part / "r42.world.sdf").write_text("prepared, not observed")
    output = tmp_path / "unchecked-result"
    output.write_text("not accepted")
    order = []

    @contextlib.contextmanager
    def owned(cmd, *args, **kwargs):
        try:
            yield SimpleNamespace(poll=lambda: None)
        finally:
            order.append(f"cleanup {cmd}")

    def snapshot():
        order.append("snapshot")
        return smoke.run_snapshot(world, output)

    monkeypatch.setattr(smoke, "owned_process", owned)
    ticks = iter([0.0, 4.0])
    monkeypatch.setattr(smoke.time, "monotonic", lambda: next(ticks))
    with pytest.raises(TimeoutError, match="no result accepted"):
        smoke.supervise("launcher", "observer", {}, 4, lambda: False, snapshot)
    assert order == ["snapshot", "cleanup observer", "cleanup launcher"]
    message = capsys.readouterr().err
    assert "Watchdog before cleanup" in message
    assert "launch_exit=None, verifier_exit=None" in message
    assert "world_file_prepared=True, verifier_file_present=True" in message


def test_fixture_timeout_is_identified_before_starting_live_stack(monkeypatch):
    monkeypatch.setattr(smoke, "preflight", lambda: "8.15.0")

    def timeout(*args, **kwargs):
        raise subprocess.TimeoutExpired("fixture", kwargs["timeout"])

    monkeypatch.setattr(smoke.subprocess, "run", timeout)
    monkeypatch.setattr(
        smoke, "supervise", lambda *a, **kw: pytest.fail("started stack")
    )
    with pytest.raises(
        TimeoutError, match="initialization timed out; live stack not started"
    ):
        smoke.run(90, lambda: False)


@pytest.mark.parametrize("timeout", [5e-324, 1e100])
def test_unrepresentable_watchdog_reserve_cannot_arm_stack(timeout):
    with pytest.raises(ValueError, match="distinct inner and outer"):
        smoke.verifier_budget(timeout)


def test_success_observed_after_deadline_is_rejected_even_when_snapshot_fails(
    capsys, monkeypatch
):
    from contextlib import contextmanager
    from types import SimpleNamespace

    @contextmanager
    def owned(cmd, *args, **kwargs):
        code = 0 if cmd == "observer" else None
        yield SimpleNamespace(returncode=code, poll=lambda: code)

    ticks = iter([0.0, 3.99, 4.01])
    monkeypatch.setattr(smoke, "owned_process", owned)
    monkeypatch.setattr(smoke.time, "monotonic", lambda: next(ticks))

    def inaccessible():
        raise PermissionError("/private/local/fixture")

    with pytest.raises(TimeoutError, match="no result accepted"):
        smoke.supervise("launcher", "observer", {}, 4, lambda: False, inaccessible)
    err = capsys.readouterr().err
    assert "file_snapshot_unavailable" in err and "/private" not in err
