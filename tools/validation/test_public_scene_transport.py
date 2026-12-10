"""Protocol and CLI process tests, not live Gazebo acceptance."""

import importlib.util
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "environment-check/verify-r42-gazebo.py"
SPEC = importlib.util.spec_from_file_location("public_scene_probe", SCRIPT)
probe = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(probe)
PAYLOAD = b"synthetic-wire-stand-in"


class Decoder:
    def ParseFromString(self, value):
        if value != PAYLOAD:
            raise ValueError("bad stand-in protobuf")
        self.value = value


def frame(raw):
    return probe.SCENE_MAGIC + len(raw).to_bytes(4, "big") + raw


@pytest.fixture
def dummy_transport(tmp_path, monkeypatch):
    """Exercise both processes without any installed live Gazebo binding."""
    package = tmp_path / "gz"
    (package / "msgs10").mkdir(parents=True)
    (package / "__init__.py").touch()
    (package / "msgs10/__init__.py").touch()
    (package / "msgs10/empty_pb2.py").write_text("class Empty: pass\n")
    (package / "msgs10/scene_pb2.py").write_text(
        f"class Scene:\n    def SerializeToString(self): return {PAYLOAD!r}\n"
    )
    (package / "transport13.py").write_text(
        "import os, time\n"
        "from gz.msgs10.empty_pb2 import Empty\n"
        "from gz.msgs10.scene_pb2 import Scene\n"
        "class Node:\n"
        "    def request(self, service, request, req_type, rep_type, budget_ms):\n"
        "        assert service == '/world/duk_r42_world/scene/info'\n"
        "        assert isinstance(request, Empty) and req_type is Empty and rep_type is Scene\n"
        "        assert 0 < budget_ms < 4000\n"
        "        assert os.environ['GZ_PARTITION'] == 'test_only'\n"
        "        mode = os.environ.get('FAKE_GZ_SCENE_MODE')\n"
        "        if mode == 'hang': time.sleep(20)\n"
        "        if mode == 'fail': raise RuntimeError('fake binding failed')\n"
        "        return mode != 'unavailable', Scene()\n"
    )
    monkeypatch.setenv("PYTHONPATH", str(tmp_path))
    monkeypatch.setenv("GZ_PARTITION", "test_only")
    monkeypatch.delenv("FAKE_GZ_SCENE_MODE", raising=False)


def test_worker_cli_and_isolated_parent_roundtrip(dummy_transport):
    cmd = [sys.executable, str(SCRIPT), "--read-live-scene"]
    result = subprocess.run(cmd, capture_output=True, check=True, timeout=4)
    assert result.stdout == frame(PAYLOAD)
    scene, reason = probe._isolated_scene(3, Decoder)
    assert scene.value == PAYLOAD and reason == "received"


@pytest.mark.parametrize("switch", ["--cad-dir", "--out", "--world"])
def test_internal_cli_does_not_allow_extra_file_or_world_arguments(
    dummy_transport, tmp_path, switch
):
    target = tmp_path / "not-created"
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--read-live-scene", switch, str(target)],
        capture_output=True,
        timeout=4,
    )
    assert result.returncode == 2 and not result.stdout and not target.exists()


def test_missing_service_retries_and_worker_error_fails(dummy_transport, monkeypatch):
    monkeypatch.setenv("FAKE_GZ_SCENE_MODE", "unavailable")
    assert probe._isolated_scene(3, Decoder) == (None, "service not ready")
    monkeypatch.setenv("FAKE_GZ_SCENE_MODE", "fail")
    with pytest.raises(RuntimeError, match="helper exited"):
        probe._isolated_scene(3, Decoder)


def test_hung_native_standin_cannot_stall_parent(dummy_transport, monkeypatch):
    monkeypatch.setenv("FAKE_GZ_SCENE_MODE", "hang")
    start = time.monotonic()
    assert probe._isolated_scene(0.2, Decoder) == (None, "helper wall timeout")
    assert time.monotonic() - start < 4


@pytest.mark.parametrize("budget", [0, -1, float("nan"), float("inf")])
def test_invalid_budget_does_not_start_worker(budget, monkeypatch):
    monkeypatch.setattr(subprocess, "run", lambda *a, **k: pytest.fail("spawned"))
    assert probe._isolated_scene(budget, Decoder) == (None, "deadline")


@pytest.mark.parametrize(
    "wire",
    [
        b"",
        b"text message instead of protobuf",
        probe.SCENE_MAGIC + b"\0\0",
        frame(b""),
        probe.SCENE_MAGIC + (probe.SCENE_MAX_BYTES + 1).to_bytes(4, "big"),
        frame(PAYLOAD)[:-1],
        frame(PAYLOAD) + b"\nlib log",
        frame(b"malformed payload"),
    ],
)
def test_short_corrupt_or_overlong_response_never_yields_a_scene(wire, monkeypatch):
    def run(argv, *, stdin, stdout, timeout, check):
        assert argv == [sys.executable, os.fspath(SCRIPT), "--read-live-scene"]
        assert stdin == subprocess.DEVNULL and 0 < timeout <= 4 and not check
        stdout.write(wire)
        return subprocess.CompletedProcess(argv, 0)

    monkeypatch.setattr(subprocess, "run", run)
    with pytest.raises(ValueError):
        probe._isolated_scene(200, Decoder)


@pytest.mark.parametrize("case", ["advance", "queued_ros_reset", "late_geometry"])
def test_run_requires_fresh_post_scene_clock_window(monkeypatch, case):
    """No ROS/Gazebo involved; exercise the real run-loop acceptance ordering."""
    from types import ModuleType, SimpleNamespace

    state = SimpleNamespace(tick=0, now=0.0, reset=False, shutdown=False)
    scenes = []
    callbacks = {}
    node = SimpleNamespace(
        create_subscription=lambda cls, topic, cb, qos: callbacks.setdefault(topic, cb),
        get_publishers_info_by_topic=lambda topic: [
            SimpleNamespace(node_namespace="/duk/r42", node_name="r42_clock_bridge")
        ],
        destroy_node=lambda: None,
    )

    def gz_subscribe(cls, topic, cb):
        callbacks["gz_clock"] = cb
        return True

    def spin(node, timeout_sec):
        state.tick += 1
        state.now += 0.01
        tick = state.tick
        callbacks[f"{probe.REFERENCE}/robot_description"](SimpleNamespace(data="stub"))
        stamp = SimpleNamespace(sec=0, nanosec=tick)
        callbacks["gz_clock"](
            SimpleNamespace(
                sim=SimpleNamespace(sec=0, nsec=tick), HasField=lambda key: key == "sim"
            )
        )
        if case == "queued_ros_reset" and scenes and not state.reset:
            state.reset = True
            stamp = SimpleNamespace(sec=0, nanosec=0)
        callbacks["/clock"](SimpleNamespace(clock=stamp))

    def module(name, **attrs):
        if "." in name:
            parent, _, child = name.rpartition(".")
            if parent not in sys.modules:
                module(parent)
        mod = ModuleType(name)
        mod.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, mod)
        if "." in name:
            monkeypatch.setattr(sys.modules[parent], child, mod, raising=False)

    module("gz.msgs10.clock_pb2", Clock=object)
    module("gz.msgs10.scene_pb2", Scene=object)
    module("gz.transport13", Node=lambda: SimpleNamespace(subscribe=gz_subscribe))
    module(
        "rclpy",
        init=lambda: None,
        create_node=lambda x: node,
        spin_once=spin,
        try_shutdown=lambda: setattr(state, "shutdown", True),
    )
    module(
        "rclpy.qos",
        DurabilityPolicy=SimpleNamespace(TRANSIENT_LOCAL=1),
        ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=2),
        QoSProfile=lambda **k: k,
    )
    module("std_msgs.msg", String=object)
    module("rosgraph_msgs.msg", Clock=object)
    module("tf2_msgs.msg", TFMessage=object)
    monkeypatch.setattr(probe, "source_reference", lambda _: ("synthetic", {}, {}, {}))
    monkeypatch.setattr(probe, "check_description", lambda *a: True)
    monkeypatch.setattr(probe, "time", SimpleNamespace(monotonic=lambda: state.now))

    def receive(budget, cls):
        scenes.append(state.tick)
        return object(), "received"

    def geometry(*args):
        if case == "late_geometry":
            state.now = 1.0
        return 0.0

    monkeypatch.setattr(probe, "_isolated_scene", receive)
    monkeypatch.setattr(probe, "check_scene", geometry)
    if case == "late_geometry":
        with pytest.raises(RuntimeError, match="Timed out"):
            probe.run(None, 1.0)
    else:
        report = probe.run(None, 1.0)
        assert len(scenes) == (2 if case == "queued_ros_reset" else 1)
        assert report["clock_samples_ns"] == [scenes[-1] + 1, scenes[-1] + 2]
    assert state.shutdown
