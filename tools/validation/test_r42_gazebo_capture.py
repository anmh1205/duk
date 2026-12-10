"""Capture contract tests. No live Gazebo server, private CAD, or ROS graph."""

import importlib.util
import json
import struct
from pathlib import Path
from types import SimpleNamespace

import pytest

P = (
    Path(__file__).resolve().parents[1]
    / "environment-check/capture-r42-gazebo-poses.py"
)
SPEC = importlib.util.spec_from_file_location("r42_capture", P)
cap = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(cap)
WORLD, MODEL, PART = "duk_r42_world", "duk_r42", "duk_test_run"
TOPIC = f"/world/{WORLD}/model/{MODEL}/pose"


class Node:
    def __init__(self, packets, pubs=None, kind=None):
        # Most contract tests run without Gazebo-generated protobufs. Real
        # serialized payloads are exercised separately below when available.
        if kind is None:
            self.kind = SimpleNamespace(
                FromString=lambda wire: packets[struct.unpack("!I", wire)[0]]
            )
            self.wires = [struct.pack("!I", i) for i in range(len(packets))]
        else:
            self.kind, self.wires = kind, packets
        pub = SimpleNamespace(msg_type_name="gz.msgs.Pose_V", ctrl="unused")
        self.pubs = iter(pubs if pubs is not None else [[pub], [pub]])
        self.closed = []

    def subscribe_raw(self, topic, cb, msg_type, options):
        assert topic == TOPIC and msg_type == cap.POSE_TYPE and options is not None
        for wire in self.wires:
            cb(wire, object())
        return True

    def topic_info(self, topic):
        assert topic == TOPIC
        return next(self.pubs), []

    def unsubscribe(self, topic):
        self.closed.append(topic)
        return True


def packets(moving=True, stamps=(0, 1000000, 2000000, 3000000)):
    # Use the same stamped, flat PosePublisher wire contract as the decoder tests.
    from test_r42_gazebo_poses import packet

    out = []
    for i, stamp in enumerate(stamps):
        p = packet(stamp, offset=(i / 10, 0, 0), angle=13 * i)
        if moving:
            p.pose[0].position.y += 0.001 * i
        out.append(p)
    return out


@pytest.fixture
def app(monkeypatch, tmp_path):
    monkeypatch.setenv("GZ_PARTITION", PART)
    monkeypatch.delenv("GZ_RELAY", raising=False)
    monkeypatch.delenv("IGN_RELAY", raising=False)
    out = tmp_path / "report.json"
    args = [
        "--world",
        WORLD,
        "--model",
        MODEL,
        "--partition",
        PART,
        "--out",
        str(out),
        "--samples",
        "4",
        "--timeout",
        "1",
    ]

    def run(node, *override):
        monkeypatch.setattr(cap, "live_bindings", lambda: (node, node.kind, object()))
        return cap.main([*args, *override])

    return run, out


def test_capture_packet_identity_units_and_private_file(app):
    run, out = app
    node = Node(packets())
    assert run(node) == 0
    data = json.loads(out.read_text())
    assert data["pose_topic"] == TOPIC and data["frame"] == "world"
    assert data["message_type"] == "gz.msgs.Pose_V"
    assert [s["stamp_ns"] for s in data["samples"]] == [0, 1000000, 2000000, 3000000]
    assert all(len(s["poses"]) == 4 for s in data["samples"])
    assert data["discovery"] == {
        "checkpoints": ["first_packet", "after_last_packet"],
        "matching_publishers_at_each_check": 1,
        "publisher_identity_verified": False,
        "delivery_completeness_verified": False,
    }
    assert "passed" not in data and out.stat().st_mode & 0o777 == 0o600
    assert node.closed == [TOPIC]


@pytest.mark.parametrize(
    "problem",
    [
        "welded",
        "reset",
        "partial",
        "changed_discovery_metadata",
        "same_name_two_publishers",
        "wrong_type",
        "oversized",
        "backlog",
        "missing",
    ],
)
def test_failure_writes_nothing_and_unsubscribes(app, problem):
    run, out = app
    pp = packets(
        moving=problem != "welded",
        stamps=(0, 2, 1, 3) if problem == "reset" else (0, 1, 2, 3),
    )
    flags = []
    if problem == "partial":
        pp[-1].pose.pop()
    if problem == "backlog":
        pp = [pp[0]] * (cap.BUFFER + 1)
        flags = ["--samples", str(cap.BUFFER + 1)]
    if problem == "missing":
        pp = []
        flags = ["--timeout", "0.01"]
    pub = SimpleNamespace(msg_type_name="gz.msgs.Pose_V", ctrl="endpoint-1")
    pubs = {
        "changed_discovery_metadata": [
            [pub],
            [SimpleNamespace(msg_type_name=pub.msg_type_name, ctrl="other")],
        ],
        "same_name_two_publishers": [[pub, pub]],
        "wrong_type": [
            [SimpleNamespace(msg_type_name="gz.msgs.Pose", ctrl="endpoint-1")]
        ],
    }.get(problem)
    node = Node(pp, pubs)
    if problem == "oversized":
        node.wires[0] = bytes(cap.MAX_PACKET_BYTES + 1)
    assert run(node, *flags) == 1
    assert not out.exists() and node.closed == [TOPIC]


@pytest.mark.parametrize(
    "args",
    [
        ("--samples", "3"),
        ("--samples", "10001"),
        ("--timeout", "nan"),
        ("--timeout", "301"),
        ("--partition", "other"),
        ("--model", "foreign/model"),
        ("--world", "../world"),
    ],
)
def test_fail_closed_configuration_without_subscription(app, args):
    run, out = app
    assert run(None, *args) == 1 and not out.exists()


def test_refuses_relay(app, monkeypatch):
    run, out = app
    monkeypatch.setenv("GZ_RELAY", "old")
    assert run(None) == 1 and not out.exists()


def test_existing_output_preserved_and_unlinked_partial(tmp_path):
    target = tmp_path / "report.json"
    with pytest.raises(ValueError):
        cap.save_private({"a": float("nan")}, target)
    assert list(tmp_path.iterdir()) == []
    target.write_text("keep")
    with pytest.raises(FileExistsError):
        cap.save_private({"new": 1}, target)
    assert target.read_text() == "keep" and list(tmp_path.iterdir()) == [target]


@pytest.mark.parametrize("corrupt", [False, True])
@pytest.mark.parametrize("windowed", [False, True])
def test_gz10_wire_capture_with_simulated_publisher(app, corrupt, windowed):
    """Real gz-msgs10 serialization + runner; the transport graph is simulated."""
    kind = pytest.importorskip("gz.msgs10.pose_v_pb2").Pose_V
    assert kind.DESCRIPTOR.full_name == cap.POSE_TYPE
    wires = []
    start = int(windowed)
    for i in range(start + 4):
        msg = kind()
        for link in (None, "left_bc", "left_cd", "right_bc", "right_cd"):
            pose = msg.pose.add()
            parent = MODEL if link else WORLD
            pose.name = f"{MODEL}::{link}" if link else MODEL
            pose.header.data.add(key="frame_id", value=[parent])
            pose.header.data.add(key="child_frame_id", value=[pose.name])
            pose.header.stamp.nsec = i * 1_000_000
            pose.position.x = i / 1000 if link == "left_cd" else 0
            pose.orientation.w = 1
        wires.append(msg.SerializeToString())
    if corrupt:
        wires.insert(1, b"\xff")
    run, out = app
    node = Node(wires, kind=kind)
    opts = _window(first=10**6, last=4 * 10**6, period=10**6) if windowed else []
    assert run(node, *opts) == int(corrupt)
    assert node.closed == [TOPIC] and out.exists() != corrupt
    if not corrupt:
        result = json.loads(out.read_text())
        assert [f["stamp_ns"] for f in result["samples"]] == [
            i * 10**6 for i in range(start, start + 4)
        ]
        assert result["samples"][-1]["poses"]["left_cd"]["xyz_m"] == [
            (start + 3) / 1000,
            0,
            0,
        ]


def test_slow_native_cleanup_does_not_publish_late_capture(app, monkeypatch):
    t = [0]
    monkeypatch.setattr(cap.time, "monotonic", lambda: t[0])
    node = Node(packets())

    def unsubscribe(topic):
        t[0] += 2
        node.closed.append(topic)
        return True

    monkeypatch.setattr(node, "unsubscribe", unsubscribe)
    run, out = app
    assert run(node) == 1 and not out.exists() and node.closed == [TOPIC]


def test_unsuccessful_native_unsubscribe_rejects_capture(app, monkeypatch):
    run, out = app
    node = Node(packets())
    monkeypatch.setattr(node, "unsubscribe", lambda topic: False)
    assert run(node) == 1 and not out.exists()


def test_relative_geometry_overflow_is_not_motion():
    def pose(x):
        return {"xyz_m": [x, 0, 0], "quat_xyzw": [0, 0, 0, 1]}

    sample = {
        "poses": {
            f"{side}_{link}": pose(-1e308 if link == "bc" else 1e308)
            for side in ("left", "right")
            for link in ("bc", "cd")
        }
    }
    with pytest.raises(ValueError, match="relative position"):
        cap.relative_poses(sample)


def _window(first=10, last=16, period=2):
    return [
        "--first-stamp-ns",
        str(first),
        "--last-stamp-ns",
        str(last),
        "--sample-period-ns",
        str(period),
    ]


def test_window_captures_absolute_ticks_only(app):
    run, out = app
    # Irregular, increasing pre-roll is valid. Trailing buffered messages do
    # not belong to the selected interval, even if they overflow the queue.
    node = Node(packets(stamps=[1, 3, 8, 10, 12, 14, 16] + [25] * cap.BUFFER))
    assert run(node, *_window()) == 0 and node.closed == [TOPIC]
    result = json.loads(out.read_text())
    assert [s["stamp_ns"] for s in result["samples"]] == [10, 12, 14, 16]
    assert not result["discovery"]["delivery_completeness_verified"]
    assert out.stat().st_mode & 0o777 == 0o600


@pytest.mark.parametrize(
    "stamps",
    [
        (6, 8, 12, 14, 16),  # missed first tick
        (10, 12, 16, 18),  # missed interior tick
        (8, 10, 12, 14, 18),  # missed last tick
        (8, 10, 11, 12, 14, 16),  # unexpected in-window intermediate packet
        (3, 2, 10, 12, 14, 16),  # pre-roll reset
        (2, 2, 10, 12, 14, 16),  # pre-roll duplicate
        (8, 10, 12, 11, 14, 16),  # in-window regression
    ],
)
def test_window_protocol_failure_leaves_no_file(app, stamps):
    run, out = app
    node = Node(packets(stamps=stamps))
    assert run(node, *_window()) == 1 and node.closed == [TOPIC]
    assert not out.exists()


def test_window_incomplete_on_timeout(app):
    run, out = app
    node = Node(packets(stamps=[7, 10, 12, 14]))
    assert run(node, *_window(), "--timeout", "0.05") == 1
    assert not out.exists() and node.closed == [TOPIC]


def test_window_checks_preroll_payload(app):
    run, out = app
    pp = packets(stamps=[7, 10, 12, 14, 16])
    pp[0].pose.pop()
    node = Node(pp)
    assert run(node, *_window()) == 1 and node.closed == [TOPIC]
    assert not out.exists()


def test_window_preroll_motion_does_not_pass_static_window(app):
    run, out = app
    node = Node(
        packets(stamps=[1, 3, 6]) + packets(moving=False, stamps=[10, 12, 14, 16])
    )
    assert run(node, *_window()) == 1 and node.closed == [TOPIC]
    assert not out.exists()


def test_window_preroll_backlog_invalidates_capture(app):
    run, out = app
    node = Node(packets(stamps=range(cap.BUFFER + 5)))
    assert run(node, *_window(first=cap.BUFFER, last=cap.BUFFER + 3, period=1)) == 1
    assert not out.exists() and node.closed == [TOPIC]


@pytest.mark.parametrize(
    "opts",
    [
        ("--first-stamp-ns", "10"),
        ("--first-stamp-ns", "10", "--sample-period-ns", "2"),
        _window(first=-1),
        _window(last=19),
        _window(period=0),
        _window(period=-1),
        _window(first=20),
        _window(first=cap.MAX_STAMP_NS - 5, last=cap.MAX_STAMP_NS + 1),
    ],
)
def test_invalid_window_does_not_open_transport(app, opts):
    run, out = app
    assert run(None, *opts) == 1 and not out.exists()


def test_decimal_nanoseconds_not_coerced_to_integer(app):
    run, out = app
    with pytest.raises(SystemExit) as error:
        run(None, *_window(period="2.5"))
    assert error.value.code == 2 and not out.exists()


def test_interior_tick_alias_rejected_before_opening_any_transport(app, monkeypatch):
    # First two binary64 seconds are distinct; the third aliases the second.
    first = 2**53 + 1
    seconds = [(first + i) / 1_000_000_000 for i in range(4)]
    assert seconds[0] < seconds[1] == seconds[2] < seconds[3]
    called = []
    monkeypatch.setattr(cap, "live_bindings", lambda: called.append(True))
    _, out = app
    import sys

    opts = [
        "--world",
        WORLD,
        "--model",
        MODEL,
        "--partition",
        PART,
        "--samples",
        "4",
        "--out",
        str(out),
        *_window(first, first + 3, 1),
    ]
    monkeypatch.setattr(sys, "argv", [str(P), *opts])
    assert cap.main() == 1 and not called and not out.exists()


def test_discovery_surrounds_retained_ticks_not_discarded_preroll(app):
    run, out = app
    pp = packets(stamps=[1, 8, 10, 12, 14, 16])
    node = Node(pp)
    parsed = []
    snapshots = []
    real_parse = node.kind.FromString
    real_info = node.topic_info

    def parse(wire):
        p = real_parse(wire)
        parsed.append(p.pose[0].header.stamp.nsec)
        return p

    def info(topic):
        snapshots.append(parsed[-1] if parsed else None)
        return real_info(topic)

    node.kind.FromString = parse
    node.topic_info = info
    assert run(node, *_window()) == 0 and out.exists()
    assert snapshots == [10, 16]


def test_readiness_only_after_registered_and_typed_publisher(app, tmp_path):
    run, out = app
    ready = tmp_path / "ready.json"
    pub = SimpleNamespace(msg_type_name=cap.POSE_TYPE, ctrl="unused")
    node = Node(packets(), pubs=[[], [pub], [pub], [pub]])
    assert run(node, "--ready-path", str(ready)) == 0
    assert json.loads(ready.read_text()) == {"topic": TOPIC, "registered": True}
    assert out.is_file()


def test_wrong_publisher_cannot_release_unpause(app, tmp_path):
    run, out = app
    ready = tmp_path / "ready.json"
    pub = SimpleNamespace(msg_type_name="gz.msgs.Pose", ctrl="unused")
    node = Node(packets(), pubs=[[pub]])
    assert run(node, "--ready-path", str(ready)) == 1
    assert not ready.exists() and not out.exists()
    assert node.closed == [TOPIC]
