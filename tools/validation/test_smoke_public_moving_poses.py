"""Public recorder contracts and negative controls, not a live Gazebo acceptance."""

import importlib.util
import json
import os
import subprocess
import sys
import time
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import pytest
from scipy.spatial.transform import Rotation

P = (
    Path(__file__).resolve().parents[1]
    / "environment-check/smoke-public-moving-poses.py"
)
SPEC = importlib.util.spec_from_file_location("public_poses", P)
m = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(m)


def fake_capture(n=12, moving=("left", "right"), signed=False):
    frames = []
    for i in range(n):
        poses = {}
        common = Rotation.from_euler("zy", [0.05 * i, 0.07 * i])
        for side in ("left", "right"):
            for link in ("bc", "cd"):
                local = Rotation.from_euler(
                    "y",
                    (1 if side == "left" else -1) * 0.02 * i
                    if link == "cd" and side in moving
                    else 0,
                )
                q = (common * local).as_quat()
                if signed and i % 2:
                    q *= -1
                poses[f"{side}_{link}"] = {
                    "xyz_m": [i, 2 * i, 0],
                    "quat_xyzw": q.tolist(),
                }
        t = 11_000_000 * i
        frames.append({"stamp_ns": t, "time_s": t / 1e9, "poses": poses})
    return {
        "schema": "duk.gazebo.pose-capture.v1",
        "world": m.WORLD,
        "model": m.MODEL,
        "pose_topic": m.TOPIC,
        "frame": "world",
        "partition": "test",
        "message_type": "gz.msgs.Pose_V",
        "quaternion_order": "xyzw",
        "samples": frames,
        "discovery": {
            "checkpoints": ["first_packet", "after_last_packet"],
            "matching_publishers_at_each_check": 1,
            "publisher_identity_verified": False,
            "delivery_completeness_verified": False,
        },
    }


def test_two_moving_legs_common_base_and_measured_timing():
    record = m.aggregate(fake_capture(signed=True), "test", 12)
    assert record["early_to_late_min_relative_rotation_rad"] == pytest.approx(
        {"left": 0.14, "right": 0.14}
    )
    assert (record["observed_min_step_ns"], record["observed_max_step_ns"]) == (
        11_000_000,
        11_000_000,
    )
    assert record["absolute_tick_coverage_verified"] is False
    assert record["private_robot_or_closed_chain_acceptance"] is False
    assert "samples" not in record and "partition" not in record


@pytest.mark.parametrize("moving", [(), ("left",), ("right",)])
def test_welded_or_only_one_leg_fails_even_with_moving_base_and_quaternion_flips(
    moving,
):
    with pytest.raises(ValueError, match="both open-tree joints"):
        m.aggregate(fake_capture(moving=moving, signed=True), "test", 12)


def test_single_angular_spike_is_not_supported_motion():
    d = fake_capture(moving=("left",))
    d["samples"][-1]["poses"]["right_cd"]["quat_xyzw"] = [0, 0, 1, 0]
    with pytest.raises(ValueError, match="both open-tree joints"):
        m.aggregate(d, "test", 12)


@pytest.mark.parametrize(
    "problem", ["kind", "stamp", "roster", "norm", "clock", "partition", "count"]
)
def test_malformed_observation(problem):
    d = fake_capture()
    if problem == "kind":
        d["message_type"] = "gz.msgs.Pose"
    if problem == "stamp":
        d["samples"][2]["stamp_ns"] = d["samples"][1]["stamp_ns"]
    if problem == "roster":
        del d["samples"][1]["poses"]["left_bc"]
    if problem == "norm":
        d["samples"][0]["poses"]["left_cd"]["quat_xyzw"] = [0, 0, 0, 0]
    if problem == "clock":
        d["samples"][1]["time_s"] = 23
    if problem == "partition":
        d["partition"] = "other"
    if problem == "count":
        d["samples"].pop()
    with pytest.raises(ValueError):
        m.aggregate(d, "test", 12)


def test_fixture_is_self_contained_open_tree_with_two_drives():
    world = ET.parse(m.FIXTURE).find("world")
    model = world.find("model")
    assert (world.get("name"), model.get("name")) == (m.WORLD, m.MODEL)
    assert not world.findall(".//mesh") and not world.findall(".//include")
    assert not world.findall(".//uri")
    assert {x.get("name") for x in model.findall("link")} == m.LINKS
    assert [
        p.findtext("initial_velocity")
        for p in model.findall("plugin")
        if p.find("joint_name") is not None
    ] == ["0.6", "-0.9"]
    pub = model.find("plugin[topic]")
    assert (pub.findtext("use_pose_vector_msg"), pub.findtext("topic")) == (
        "true",
        m.TOPIC,
    )
    assert (
        pub.findtext("publish_model_pose"),
        pub.findtext("publish_link_pose"),
        pub.findtext("static_publisher"),
    ) == ("true", "true", "false")


def test_orchestration_order_and_control_ack(tmp_path, monkeypatch):
    calls = []
    observer = SimpleNamespace(returncode=None, poll=lambda: observer.returncode)
    srv = SimpleNamespace(returncode=None, poll=lambda: None)

    @contextmanager
    def child(cmd, env, log):
        if cmd[0] == "gz":
            assert "-s" in cmd and "-r" not in cmd and cmd[-1] == str(m.FIXTURE)
            calls.append("paused")
            yield srv
        else:
            assert "--exact-links" in cmd
            ready = Path(cmd[cmd.index("--ready-path") + 1])
            ready.write_text(json.dumps({"topic": m.TOPIC, "registered": True}))
            calls.append("registered")
            yield observer

    positive = True

    def output(cmd, env, deadline):
        assert calls == ["paused", "registered"]
        assert (
            cmd[2:4] == ["-s", f"/world/{m.WORLD}/control"]
            and cmd[-1] == "pause: false"
        )
        calls.append("request")
        if not positive:
            return "data: false"
        observer.returncode = 0
        (tmp_path / "poses.json").write_text('{"synthetic_test":true}')
        return "data: true"

    monkeypatch.setattr(m, "child", child)
    monkeypatch.setattr(m, "output", output)
    assert m.collect(tmp_path, {"GZ_PARTITION": "test"}, 12, time.monotonic() + 30) == {
        "synthetic_test": True
    }
    calls.clear()
    positive = False
    with pytest.raises(RuntimeError, match="did not acknowledge"):
        m.collect(tmp_path, {"GZ_PARTITION": "test"}, 12, time.monotonic() + 30)


@pytest.mark.parametrize("fail", [False, True])
def test_private_files_removed_and_aggregate_exclusive(monkeypatch, tmp_path, fail):
    seen = []
    out = tmp_path / "aggregate.json"
    monkeypatch.setattr(m, "versions", lambda *_: {"fixture_test": True})

    def collect(tmp, env, n, deadline):
        seen.append(tmp)
        (tmp / "raw.json").write_text("not for evidence")
        data = fake_capture(n, moving=("left",) if fail else ("left", "right"))
        data["partition"] = env["GZ_PARTITION"]
        return data

    monkeypatch.setattr(m, "collect", collect)
    if fail:
        with pytest.raises(ValueError):
            m.run(out, 12, 20)
        assert not out.exists()
    else:
        m.run(out, 12, 20)
        assert json.loads(out.read_text())["source_sha256"].keys() == {
            p.name for p in (m.FIXTURE, m.CAPTURE, m.DECODER, P)
        }
        with pytest.raises(ValueError, match="new file"):
            m.run(out, 12, 20)
    assert len(seen) == 1 and not seen[0].exists()


def test_contained_environment(tmp_path, monkeypatch):
    monkeypatch.setenv("GZ_RELAY", "remote")
    monkeypatch.setenv("IGN_RELAY", "remote")
    monkeypatch.setenv("GZ_SIM_RESOURCE_PATH", "/unrelated")
    env = m.isolated_env(tmp_path)
    assert (
        "GZ_RELAY" not in env
        and "IGN_RELAY" not in env
        and "GZ_SIM_RESOURCE_PATH" not in env
    )
    assert env["GZ_IP"] == "127.0.0.1"
    assert env["GZ_PARTITION"] != m.isolated_env(tmp_path)["GZ_PARTITION"]


def test_terminal_entrypoint_without_jazzy_returns_failure_not_simulated_evidence(
    tmp_path,
):
    out = tmp_path / "evidence.json"
    env = os.environ.copy()
    env.pop("ROS_DISTRO", None)
    result = subprocess.run(
        [sys.executable, str(P), "--out", str(out)],
        capture_output=True,
        text=True,
        env=env,
        timeout=15,
    )
    assert result.returncode == 1 and "ROS Jazzy" in result.stderr and not out.exists()


@pytest.mark.parametrize(
    "problem", ["copied", "swapped", "bool_count", "numeric_flag", "bool_time"]
)
def test_does_not_accept_channel_mixups_or_json_type_aliases(problem):
    capture = fake_capture()
    if problem == "bool_count":
        capture["discovery"]["matching_publishers_at_each_check"] = True
    elif problem == "numeric_flag":
        capture["discovery"]["publisher_identity_verified"] = 0
    elif problem == "bool_time":
        capture["samples"][0]["time_s"] = False
    else:
        for frame in capture["samples"]:
            left, right = frame["poses"]["left_cd"], frame["poses"]["right_cd"]
            frame["poses"]["right_cd"] = left
            if problem == "swapped":
                frame["poses"]["left_cd"] = right
    with pytest.raises(ValueError):
        m.aggregate(capture, "test", 12)


@pytest.mark.parametrize(
    "runtime, status, valid",
    [
        ("8.15.0", "installed", True),
        ("8.14.0", "installed", True),
        ("8.13.0", "installed", False),
        ("8.15.0-rc2", "installed", False),
        ("8.15.0", "config-files", False),
    ],
)
def test_version_provenance_is_installed_release(monkeypatch, runtime, status, valid):
    def fake_output(cmd, env, deadline):
        if cmd[0] == "gz":
            return f"Gazebo Sim, version {runtime}"
        return "\n".join(f"{pkg}\t{status}\t0.0.9-1" for pkg in cmd[3:])

    monkeypatch.setattr(m, "output", fake_output)
    if valid:
        assert m.versions({"ROS_DISTRO": "jazzy"}, 1)["gazebo_sim"] == runtime
    else:
        with pytest.raises(ValueError):
            m.versions({"ROS_DISTRO": "jazzy"}, 1)


def test_sparse_stamps_are_measured_not_certified_as_grid():
    record = fake_capture()
    for i, f in enumerate(record["samples"]):
        f["stamp_ns"] = (i + (i // 3)) * 10_000_000
        f["time_s"] = f["stamp_ns"] / 1_000_000_000
    aggregate = m.aggregate(record, "test", 12)
    assert aggregate["observed_min_step_ns"] == 10_000_000
    assert aggregate["observed_max_step_ns"] == 20_000_000
    assert aggregate["absolute_tick_coverage_verified"] is False
