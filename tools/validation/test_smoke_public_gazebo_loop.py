"""Contract and fault-injection tests, NOT evidence of a running Gazebo solver."""

import importlib.util
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

script = (
    Path(__file__).resolve().parents[1]
    / "environment-check/smoke-public-gazebo-loop.py"
)
spec = importlib.util.spec_from_file_location("loop", script)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
STATES = ["detached", "attached", "detached"]


def test_public_offline_true_loop_and_solver():
    world = ET.fromstring(m.world_bytes()).find("world")
    assert world.get("name") == m.WORLD
    assert not world.findall(".//include") and not world.findall(".//uri")
    assert world.findtext("plugin/engine/filename") == "gz-physics-dartsim-plugin"
    assert world.findtext("physics/dart/solver/solver_type") == "pgs"
    assert float(world.findtext("physics/max_step_size")) == 0.001
    model = world.find("model")
    assert model.get("name") == m.MODEL
    links = {n.get("name") for n in model.findall("link")}
    assert links == m.NAMES
    # Detect the path in the tree BEFORE the same-model weld, so a two-body
    # attach/detach demo cannot pass as a four-bar calibration.
    edges = {
        (j.findtext("parent"), j.findtext("child")): j.get("type")
        for j in model.findall("joint")
    }
    assert edges == {
        ("world", "base_link"): "fixed",
        ("base_link", "link_0"): "fixed",
        ("link_0", "link_1"): "revolute",
        ("link_1", "link_2"): "revolute",
        ("link_0", "link_3"): "revolute",
        ("link_3", "link_4"): "revolute",
        ("link_4", "dummy_link"): "revolute",
    }
    weld = model.find("plugin[@name='gz::sim::systems::DetachableJoint']")
    assert [
        weld.findtext(k)
        for k in ("parent_link", "child_model", "child_link", "output_topic")
    ] == ["link_2", m.MODEL, "dummy_link", "loop/state"]
    assert (
        model.findtext("plugin[@name='gz::sim::systems::PosePublisher']/topic")
        == m.TOPIC
    )
    assert "Copyright (c) 2025 wiartallajan" in (m.SRC / "LICENSE").read_text()


def trace():
    samples = {}
    for i in range(1, 61):
        a = R.from_euler("y", i * 0.01)
        r = R.from_euler("y", i * 0.025)
        p = np.array([0.06 * i, 0.05, -0.16])
        offset = r.apply([0, 0, -0.25])
        gap = [(0.03 if i > 20 else 0), 0, 0]
        samples[i * m.TICK] = {
            "link_0": (p, R.identity()),
            "link_1": (p, a),
            "link_2": (p, r),
            "dummy_link": (p + offset + gap, r),
        }
    return samples


def test_aggregates_are_on_exact_sim_clock_and_mechanism_frame():
    report = m.metrics(trace(), STATES)
    assert report["closed"]["max_gap_m"] < 1e-12
    assert report["detached"]["min_final_two_gaps_m"] == pytest.approx(0.03)
    assert report["closed"]["samples"] == len(m.CLOSED)


@pytest.mark.parametrize(
    "fault",
    [
        "missed_sample",
        "unexpected_sample",
        "static_arm",
        "rigid_square",
        "middle_gap",
        "middle_twist",
        "one_spike",
        "wrong_state",
        "nan",
    ],
)
def test_fails_closed(fault):
    samples = trace()
    states = list(STATES)
    if fault == "missed_sample":
        del samples[10 * m.TICK]
    if fault == "unexpected_sample":
        samples[m.TICK + 1] = samples[m.TICK]
    if fault == "wrong_state":
        states[-1] = "attached"
    if fault == "middle_gap":
        samples[12 * m.TICK]["dummy_link"][0][0] += 0.03
    if fault == "middle_twist":
        p, r = samples[12 * m.TICK]["dummy_link"]
        samples[12 * m.TICK]["dummy_link"] = p, r * R.from_euler("y", 0.15)
    if fault == "one_spike":
        samples[59 * m.TICK]["dummy_link"][0][0] -= 0.03
    if fault == "nan":
        samples[24 * m.TICK]["dummy_link"][0][0] = np.nan
    if fault in ("static_arm", "rigid_square"):
        for b in samples.values():
            b["link_1"] = b["link_0" if fault == "static_arm" else "link_2"]
    with pytest.raises(ValueError):
        m.metrics(samples, states)


@pytest.mark.parametrize("outlier_tick", [3, 11, 20])
def test_one_bad_attitude_cannot_prove_articulation(outlier_tick):
    samples = trace()
    for t in m.CLOSED:
        # Freeze all four frames, then corrupt the one shared orientation
        # that changes both apparent relative hinge displacements.
        samples[t] = dict(samples[m.CLOSED.start])
    p, r = samples[outlier_tick * m.TICK]["link_1"]
    samples[outlier_tick * m.TICK]["link_1"] = (p, r * R.from_euler("y", 0.12))
    with pytest.raises(ValueError, match="closed loop check failed"):
        m.metrics(samples, STATES)


def pose_packet():
    def edge(parent, child):
        xyz = NS(x=0.0, y=0.0, z=0.0, HasField=lambda k: False)
        quat = NS(x=0.0, y=0.0, z=0.0, w=1.0, HasField=lambda k: False)
        hdr = NS(
            stamp=NS(sec=0, nsec=m.TICK),
            HasField=lambda k: k == "stamp",
            data=[
                NS(key="frame_id", value=[parent]),
                NS(key="child_frame_id", value=[child]),
            ],
        )
        return NS(
            header=hdr,
            name=child,
            position=xyz,
            orientation=quat,
            HasField=lambda key: True,
        )

    return NS(
        pose=[
            edge(m.WORLD, m.MODEL),
            *(edge(m.MODEL, m.MODEL + "::" + k) for k in sorted(m.NAMES)),
        ],
        HasField=lambda k: False,
    )


@pytest.mark.parametrize(
    "fault", ["", "clock", "duplicate", "frame", "incomplete", "zero_quat", "bad_world"]
)
def test_mixed_or_incomplete_frames_rejected(fault):
    packet = pose_packet()
    if fault == "clock":
        packet.pose[-1].header.stamp.nsec += 1
    if fault == "duplicate":
        packet.pose.append(packet.pose[-1])
    if fault == "frame":
        packet.pose[-1].header.data[0].value = [m.WORLD]
    if fault == "incomplete":
        packet.pose.pop()
    if fault == "zero_quat":
        packet.pose[-1].orientation.w = 0.0
    if fault == "bad_world":
        packet.pose[0].header.data[0].value = ["other"]
    if fault:
        with pytest.raises(ValueError):
            m.unpack(packet)
    else:
        ns, links = m.unpack(packet)
        assert ns == m.TICK and links.keys() == m.NAMES


def test_existing_aggregate_never_overwritten(tmp_path):
    out = tmp_path / "previous.json"
    out.write_text("kept")
    with pytest.raises(ValueError, match="new file"):
        m.run(out)
    assert out.read_text() == "kept"


def test_server_exit_rejects_even_completed_observer(tmp_path, monkeypatch):
    @contextmanager
    def child(cmd, _env, log):
        server = cmd[:2] == ["gz", "sim"]
        log.write_text("injected server exit")
        if not server:
            # Completion and an apparent result are insufficient on their own.
            Path(cmd[cmd.index("--observe") + 1]).write_text("{}")
        code = 37 if server else 0
        yield NS(poll=lambda: code, returncode=code)

    monkeypatch.setattr(m.h, "versions", lambda *_: {"debian_packages": {}})
    monkeypatch.setattr(m.h, "output", lambda *_: "installed\t1")
    monkeypatch.setattr(m.h, "child", child)
    out = tmp_path / "no-evidence.json"
    with pytest.raises(RuntimeError, match="server exited 37"):
        m.run(out)
    assert not out.exists()


def test_real_gz_msgs10_wire_pose_contract_when_installed():
    Pose_V = pytest.importorskip("gz.msgs10.pose_v_pb2").Pose_V
    packet = Pose_V()
    for parent, name in [
        (m.WORLD, m.MODEL),
        *((m.MODEL, m.MODEL + "::" + n) for n in m.NAMES),
    ]:
        p = packet.pose.add()
        p.name = name
        p.header.stamp.nsec = m.TICK
        for k, v in [("frame_id", parent), ("child_frame_id", name)]:
            d = p.header.data.add()
            d.key = k
            d.value.append(v)
        p.position.x = 0.01
        p.orientation.w = 1.0
    ns, links = m.unpack(Pose_V.FromString(packet.SerializeToString()))
    assert ns == m.TICK and set(links) == m.NAMES
