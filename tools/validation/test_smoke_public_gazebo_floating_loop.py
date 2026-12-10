"""Portable adversarial tests; never evidence that Gazebo ran."""

import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

spec = importlib.util.spec_from_file_location(
    "floating",
    Path(__file__).resolve().parents[1]
    / "environment-check/smoke-public-gazebo-floating-loop.py",
)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
STATES = ["detached", "attached"]


def test_world_delta_and_com_parameters_pinned():
    a = ET.fromstring(m.loop.world_bytes())
    b = ET.fromstring(m.world_bytes())
    ma, mb = a.find("world/model"), b.find("world/model")
    ma.remove(ma.find("joint[@name='fix_base_to_world']"))
    system = mb.find("plugin[@name='gz::sim::systems::ApplyJointForce']")
    assert system.get("filename") == "gz-sim-apply-joint-force-system"
    assert system.findtext("joint_name") == "joint_A"
    assert m.FORCE_TOPIC == f"/model/{m.loop.MODEL}/joint/joint_A/cmd_force"
    mb.remove(system)
    assert ET.tostring(a) == ET.tostring(b)
    assert not b.findall(".//collision") and not b.findall(".//static")
    assert len(b.findall(".//model")) == 1
    for link in mb.findall("link"):
        n = link.get("name")
        assert m.MASS[n] == float(link.findtext("inertial/mass"))
        center = list(
            map(float, link.findtext("inertial/pose", "0 0 0 0 0 0").split())
        )[:3]
        assert center == [0, 0, 0.035 if n == "base_link" else 0]


def trace(angle=None, gravity=-9.81):
    samples = {}
    for i in range(1, 41):
        t = i / 100
        theta = angle(i) if angle else max(t - 0.1, 0.0) ** 2 * 4
        r, eye = R.from_euler("y", theta), R.identity()
        zero, A = np.zeros(3), np.array([0.5, 0, 0])
        B = r.apply([0, 0, -0.5])
        bodies = {
            "base_link": (zero, eye),
            "link_0": (zero, eye),
            "link_1": (A / 2, eye),
            "link_2": (A + B / 2, r),
            "link_3": (B / 2, r),
            "link_4": (B + A / 2, eye),
            "dummy_link": (A + B, r),
        }
        # Construct a coherent, synthetic kinematic trace with ballistic COM.
        center = (
            sum(m.MASS[n] * p for n, (p, _) in bodies.items())
            + np.array([0, 0, 0.035]) * m.MASS["base_link"]
        ) / sum(m.MASS.values())
        shift = np.array([0, 0, 0.5 * gravity * t * t]) - center
        samples[i * m.TICK] = {n: (p + shift, r) for n, (p, r) in bodies.items()}
    return samples


def test_aggregate_contract():
    result = m.metrics(trace(), STATES)
    assert result["signed_internal_hinge_sweep_rad"] > 0.3
    assert result["opposite_hinge_sweep_toward_negative_y_rad"] > 0.3
    assert result["min_both_hinge_response_by_200ms_rad"] > 0.01
    assert "not runtime inertia telemetry" in result["com_source"]
    assert result["world_base_supported_drop_m"] > 0.7
    assert result["max_ballistic_com_residual_m"] < 1e-12
    assert result["max_closed_gap_m"] < 1e-12
    assert result["total_fixture_mass_kg"] == pytest.approx(15.1)


def test_rotating_base_offset_contributes_to_world_com():
    samples = trace()
    for ns, bodies in samples.items():
        t = ns * 1e-9
        world_com = np.array([0, 0, -0.5 * 9.81 * t**2])
        rot = R.from_euler("x", 2 * t)
        # Rigidly rotate all link frames around the same ballistic world COM.
        # Dropping the base's rotated 35 mm offset now exceeds the threshold.
        for n, (p, r) in bodies.copy().items():
            bodies[n] = world_com + rot.apply(p - world_com), rot * r
    assert m.metrics(samples, STATES)["max_ballistic_com_residual_m"] < 1e-12


def test_force_source_and_command_contract():
    Double = pytest.importorskip("gz.msgs10.double_pb2").Double
    publishers = [SimpleNamespace(msg_type_name="gz.msgs.Double")]
    node = SimpleNamespace(topic_info=lambda topic: (publishers, []))
    assert m.Excitation.unique_source(node)
    publishers.append(publishers[0])
    assert not m.Excitation.unique_source(node)
    seen = []
    pub = SimpleNamespace(
        publish=lambda msg: seen.append(msg.SerializeToString()) is None
    )
    m.Excitation.command({"force": pub}, 1.0)
    assert Double.FromString(seen[0]).data == 1
    with pytest.raises(RuntimeError):
        m.Excitation.command({"force": pub}, -1)
    with pytest.raises(RuntimeError):
        m.Excitation.command({"force": SimpleNamespace(publish=lambda msg: False)}, 1)


@pytest.mark.parametrize(
    "angle",
    [
        lambda i: 0,
        lambda i: -max(0, i - 10) * 0.01,
        lambda i: i * 0.01,
        lambda i: 0.4 if i == 40 else 0,
        lambda i: 0.4 if i >= 39 else 0,
    ],
)
def test_no_reversed_preexisting_or_one_spike_motion(angle):
    with pytest.raises(ValueError, match="hinge"):
        m.metrics(trace(angle), STATES)


@pytest.mark.parametrize(
    "fault",
    [
        "sample",
        "state",
        "lateral",
        "base_static",
        "no_g",
        "wrong_g",
        "closure",
        "twist",
        "off_axis",
        "opposite_rigid",
        "nan",
        "missing_base",
    ],
)
def test_bad_run_fails_closed(fault):
    states = STATES.copy()
    samples = trace(gravity={"no_g": 0, "wrong_g": -8.0}.get(fault, -9.81))
    b = samples[20 * m.TICK]
    if fault == "sample":
        del samples[m.TICK]
    if fault == "state":
        states.append("detached")
    if fault == "missing_base":
        del b["base_link"]
    if fault in ("lateral", "nan"):
        b["link_4"][0][0] += 1 if fault == "lateral" else np.nan
    if fault == "opposite_rigid":
        for bodies in samples.values():
            bodies["link_3"] = (bodies["link_3"][0], bodies["link_4"][1])
    if fault == "base_static":
        for bodies in samples.values():
            bodies["base_link"][0][:] = 0
    if fault == "closure":
        b["dummy_link"][0][0] += 0.02
    if fault == "twist":
        p, r = b["dummy_link"]
        b["dummy_link"] = p, r * R.from_euler("x", 0.08)
    if fault == "off_axis":
        p, r = b["link_1"]
        b["link_1"] = p, r * R.from_euler("z", 0.01)
    with pytest.raises(ValueError):
        m.metrics(samples, states)


def test_composes_world_model_and_nonidentity_base_on_wire():
    Pose_V = pytest.importorskip("gz.msgs10.pose_v_pb2").Pose_V
    packet = Pose_V()
    for name in [
        m.loop.MODEL,
        *(m.loop.MODEL + "::" + n for n in sorted(m.loop.NAMES)),
    ]:
        model = name == m.loop.MODEL
        p = packet.pose.add()
        p.name = name
        p.header.stamp.nsec = m.TICK
        for k, v in [
            ("frame_id", m.loop.WORLD if model else m.loop.MODEL),
            ("child_frame_id", name),
        ]:
            d = p.header.data.add()
            d.key = k
            d.value.append(v)
        p.position.x = 2 if model else 3
        quat = R.from_euler("z" if model else "x", 90, degrees=True).as_quat()
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = quat
    ns, bodies = m.loop.unpack(
        Pose_V.FromString(packet.SerializeToString()), world_frame=True
    )
    xyz, r = bodies["base_link"]
    assert ns == m.TICK
    np.testing.assert_allclose(xyz, [2, 3, 0], atol=1e-12)
    np.testing.assert_allclose(r.apply([0, 1, 0]), [0, 0, 1], atol=1e-12)


def test_existing_file_preserved(tmp_path):
    p = tmp_path / "evidence.json"
    p.write_text("previous")
    with pytest.raises(ValueError, match="new file"):
        m.run(p)
    assert p.read_text() == "previous"
