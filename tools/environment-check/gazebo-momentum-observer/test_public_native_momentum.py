"""Analytic unit controls only. Passing these is never a Gazebo runtime result."""

import copy
import importlib.util
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

spec = importlib.util.spec_from_file_location(
    "momentum_fixture", Path(__file__).with_name("run_fixture.py")
)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
VERSION = "8.15.0"
POSE = dict(
    samples=40,
    first_ns=10_000_000,
    last_ns=400_000_000,
    sample_period_ns=10_000_000,
    commanded_and_observed_states=["detached", "attached"],
    command_nm=1.0,
)


def test_world_changes_only_observer():
    xml = ET.fromstring(m.world_bytes())
    w = xml.find("world")
    plugin = w.find("plugin[@name='duk::MomentumObserver']")
    assert plugin.get("filename") == "libduk_momentum_observer.so"
    w.remove(plugin)
    assert ET.tostring(xml) == ET.tostring(ET.fromstring(m.floating.world_bytes()))


def test_centroidal_known_spin_orbit_and_galilean_invariance():
    mass, r, v = (
        np.array([1.0, 2.0]),
        np.array([[1.0, 0.0, 0.0], [-0.5, 0.0, 0.0]]),
        np.array([[0.0, 2.0, 0.0], [0.0, -1.0, 0.0]]),
    )
    w = np.array([[0.0, 0.0, 2.0], [0.0, 0.0, 2.0]])
    J = np.array([np.diag([0.4, 0.5, 0.5]), np.diag([0.15, 0.25, 0.25])])
    Q = Rotation.from_euler("xyz", [0.6, 0.2, -0.9]).as_matrix()
    boost, shift = np.array([3.0, -7.0, 4.0]), np.array([4.0, 8.0, -2.0])
    P, H = m.centroidal(mass, r @ Q.T + shift, v @ Q.T + boost, w @ Q.T, Q @ J @ Q.T)
    np.testing.assert_allclose(P, 3 * boost)
    np.testing.assert_allclose(H, Q @ [0.0, 0.0, 4.5])


@pytest.fixture(scope="module")
def reference():
    result = []
    for idx, ns in enumerate(range(m.loop.TICK, m.floating.END + 1, m.loop.TICK)):
        row = dict(
            ns=ns,
            dt=1_000_000,
            iteration=ns // 1_000_000,
            gz_sim_build=VERSION,
            gravity=[0.0, 0.0, -9.81],
            links={},
        )
        t = ns * 1e-9
        for eid, (name, (mass, offset, rel, J)) in enumerate(m.declared().items(), 1):
            origin = np.array([eid * 0.1, 0.0, -0.5 * 9.81 * t * t])
            Q = rel.as_matrix()
            # Equal opposite spin on equal Iy, no external angular impulse.
            speed = (
                {"link_1": 1.0, "link_4": -1.0}.get(name, 0.0) * max(0, idx - 10) / 30
            )
            w = np.array([0.0, speed, 0.0])
            vel = np.array([0.0, 0.0, -9.81 * t])
            row["links"][name] = dict(
                id=eid,
                mass=mass,
                r=(origin + offset).tolist(),
                r0=origin.tolist(),
                v=vel.tolist(),
                v0=(vel - np.cross(w, offset)).tolist(),
                w=w.tolist(),
                q_wxyz=rel.as_quat()[[3, 0, 1, 2]].tolist(),
                I_world=(Q @ J @ Q.T).tolist(),
            )
        result.append(row)
    return result


def encoded(rows):
    return ("\n".join(json.dumps(r) for r in rows) + "\n").encode()


@pytest.fixture(scope="module")
def pose_report(reference):
    rotations = {name: rel for name, (_, _, rel, _) in m.declared().items()}
    samples = {
        row["ns"]: {
            n: (
                np.asarray(x["r0"]),
                Rotation.from_quat(np.asarray(x["q_wxyz"])[[1, 2, 3, 0]])
                * rotations[n].inv(),
            )
            for n, x in row["links"].items()
        }
        for row in reference
    }
    return POSE | {"_pose_witness": m.pose_witness(samples)}


def test_analytic_trace_only(reference, pose_report):
    report = m.measure(encoded(reference), VERSION, pose_report)
    assert report["max_linear_impulse_residual_N_s"] < 1e-13
    assert report["max_centroidal_angular_impulse_residual_N_m_s"] < 1e-13
    assert report["stable_physical_link_count_including_dummy"] == 7
    assert report["total_native_mass_kg"] == pytest.approx(15.1)


@pytest.mark.parametrize(
    "mutate",
    [
        lambda r: r.pop(3),
        lambda r: r.reverse(),
        lambda r: r[31].update(ns=r[30]["ns"]),
        lambda r: r[12].update(dt=1_000_000.0),
        lambda r: r[15].update(iteration=bool(1)),
        lambda r: r[16].update(gz_sim_build="8.14.0"),
        lambda r: r[28].update(gravity=[0.0, 0.0, -9.8]),
        lambda r: r[13]["links"].pop("dummy_link"),
        lambda r: r[14]["links"]["link_2"].update(id=r[14]["links"]["link_1"]["id"]),
        lambda r: r[14]["links"]["link_2"].update(id=42),
        lambda r: r[14]["links"]["link_2"].update(id=True),
        lambda r: r[34]["links"]["base_link"].update(mass=9.0),
        lambda r: r[30]["links"]["link_3"].update(w=[0.0, True, 0.0]),
        lambda r: r[11]["links"]["base_link"].update(v=[0.0, 0.0, float("nan")]),
        lambda r: r[28]["links"]["dummy_link"].update(I_world=np.eye(3).tolist()),
        lambda r: r[31]["links"]["base_link"].update(q_wxyz=[1, 1, 0, 0]),
        lambda r: r[35]["links"]["base_link"].update(
            r0=r[35]["links"]["base_link"]["r"]
        ),
        lambda r: r[31]["links"]["base_link"].update(v0=[0.1, 0.1, 0.1]),
        lambda r: r[19]["links"]["base_link"].update(
            v=[0.0, 0.1, 0.0], v0=[0.0, 0.1, 0.0]
        ),
        lambda r: r[20]["links"]["link_3"].update(w=[0.0, 0.50, 0.0]),
        lambda r: [
            x.update(w=[0.0, 0.0, 0.0]) for row in r for x in row["links"].values()
        ],
    ],
)
def test_invalid_trace_fails_closed(reference, mutate, pose_report):
    rows = copy.deepcopy(reference)
    mutate(rows)
    with pytest.raises(ValueError):
        m.measure(encoded(rows), VERSION, pose_report)


def test_duplicate_keys_and_wrong_control(reference, pose_report):
    data = encoded(reference)
    with pytest.raises(ValueError, match="duplicate"):
        m.measure(data.replace(b'"dt":', b'"dt":0,"dt":', 1), VERSION, pose_report)
    with pytest.raises(ValueError, match="actuation"):
        m.measure(data, VERSION, pose_report | {"command_nm": 0.0})


def test_numeric_failure_has_replayable_verdict(reference, pose_report):
    rows = copy.deepcopy(reference)
    ns = rows[-11]["ns"]
    x = rows[-11]["links"]["link_1"]
    # Localized 0.04 N s impulse across the fixed threshold, no pose clock fault.
    x["v"][0] += 0.04
    x["v0"][0] += 0.04
    with pytest.raises(m.ThresholdFailure) as ex:
        m.measure(encoded(rows), VERSION, pose_report)
    report = ex.value.report
    assert report["accepted"] is False
    assert report["max_linear_impulse_residual_N_s"] == pytest.approx(0.04)
    assert report["linear_residual_peak_ns"] == ns
    assert report["limits_N_s_N_m_s_rad_s"][0] == 0.005


@pytest.mark.parametrize(
    "damage", ["omit", "stamp", "identity", "origin", "orientation"]
)
def test_misaligned_pose_stream_rejected(reference, pose_report, damage):
    other = copy.deepcopy(pose_report)
    rows = other["_pose_witness"]
    if damage == "omit":
        rows.pop(22)
    elif damage == "stamp":
        rows[22]["ns"] += 1_000_000
    elif damage == "identity":
        del rows[22]["links"]["dummy_link"]
    elif damage == "origin":
        rows[22]["links"]["link_1"][0][2] += 0.0001
    else:
        rows[22]["links"]["link_1"][1] = (
            Rotation.from_euler("x", 0.001).as_quat().tolist()
        )
    with pytest.raises(ValueError, match="pose"):
        m.measure(encoded(reference), VERSION, other)


def test_sign_equivalent_quaternions(reference, pose_report):
    other = copy.deepcopy(pose_report)
    fields = other["_pose_witness"][9]["links"]["link_2"]
    fields[1] = (-np.asarray(fields[1])).tolist()
    report = m.measure(encoded(reference), VERSION, other)
    assert report["transport_ECM_pose_pairs"] == 280
    assert report["max_transport_ECM_position_difference_m"] < 1e-14
    assert report["max_transport_ECM_orientation_difference_rad"] < 1e-14


def test_rejected_run_persists_only_aggregate_and_still_raises(
    tmp_path, reference, pose_report, monkeypatch
):
    # Runner plumbing control, not a Gazebo or compiler test.
    rows = copy.deepcopy(reference)
    body = rows[22]["links"]["link_1"]
    body["v"][0] += 0.04
    body["v0"][0] += 0.04
    raw = encoded(rows)

    def mock_build(argv, **opts):
        if "--build" in argv:
            build = Path(argv[2])
            build.mkdir()
            (build / "libduk_momentum_observer.so").write_bytes(b"unit-test")
        assert opts["check"] and opts["timeout"] > 0

    def mock_loop(out, timeout, *, inspect_native, observer_script, **opts):
        assert Path(observer_script).resolve() == Path(m.__file__).resolve()
        poses = copy.deepcopy(pose_report)
        (tmp_path / "native-momentum.jsonl").write_bytes(raw)
        result = inspect_native(tmp_path, {"gazebo_sim": VERSION}, poses)
        assert "_pose_witness" not in poses
        out.write_text(
            json.dumps({"native_momentum": result, **poses}, allow_nan=False)
        )

    monkeypatch.setattr(m.subprocess, "run", mock_build)
    monkeypatch.setattr(m.loop, "run", mock_loop)
    out = tmp_path / "result.json"
    with pytest.raises(m.ThresholdFailure):
        m.run(out)
    report = json.loads(out.read_text())["native_momentum"]
    assert report["accepted"] is False
    assert report["momentum_accepted"] is False
    assert report["point_velocity_status"] == "not_evaluated"
    assert report["linear_residual_peak_ns"] == rows[22]["ns"]
    assert report["max_linear_impulse_residual_N_s"] == pytest.approx(0.04)
    assert report["transport_ECM_pose_pairs"] == 280


def test_point_gate_refuses_vacuous_channels_even_if_momentum_passes(
    reference, pose_report
):
    # This old momentum-only analytic fixture deliberately holds orientations
    # fixed while fabricating cancelling spins. It must NOT qualify point rates.
    rows = copy.deepcopy(reference)
    for row in rows:
        row["probe_local_m"] = list(m.PROBE)
        for body in row["links"].values():
            body["vp"] = body["v0"]
    raw = encoded(rows)
    assert m.measure(raw, VERSION, pose_report)["accepted"]
    with pytest.raises(m.ThresholdFailure, match="point velocity") as ex:
        m.measure(raw, VERSION, pose_report, check_point_velocity=True)
    assert ex.value.report["accepted"] is False
    assert ex.value.report["momentum_accepted"] is True
    assert ex.value.report["point_velocity_status"] == "failed"
    check = ex.value.report["native_point_velocity"]
    assert len(bytes.fromhex(check["transport_pose_witness_sha256"])) == 32
    assert check["point_velocity_pairs"] == 224 and not check["accepted"]


def test_both_gates_accept_consistent_analytic_spinning_bodies(reference):
    # Manufactured motion for the two numerical gates only, not an integration
    # of the public linkage. Keep all COMs in pure ballistic translation, with
    # equal and opposite angular momenta on two equal-y-inertia bodies.
    rows = copy.deepcopy(reference)
    witness = {}
    inertials = m.declared()
    for row in rows:
        t = row["ns"] * 1e-9
        row["probe_local_m"] = list(m.PROBE)
        witness[row["ns"]] = {}
        for name, body in row["links"].items():
            _, offset, local_inertia_rotation, tensor = inertials[name]
            speed = {"link_1": 0.75, "link_4": -0.75}.get(name, 0.0)
            omega = np.array([0.0, speed, 0.0])
            rotation = Rotation.from_rotvec(omega * t)
            Qi = rotation * local_inertia_rotation
            origin = body["r"] - rotation.apply(offset)
            vo = body["v"] - np.cross(omega, rotation.apply(offset))
            body.update(
                r0=origin.tolist(),
                v0=vo.tolist(),
                w=omega.tolist(),
                vp=(vo + np.cross(omega, rotation.apply(m.PROBE))).tolist(),
                q_wxyz=Qi.as_quat()[[3, 0, 1, 2]].tolist(),
                I_world=(Qi.as_matrix() @ tensor @ Qi.as_matrix().T).tolist(),
            )
            witness[row["ns"]][name] = (origin, rotation)
    poses = POSE | {"_pose_witness": m.pose_witness(witness)}
    report = m.measure(encoded(rows), VERSION, poses, check_point_velocity=True)
    assert report["accepted"] and report["momentum_accepted"]
    assert report["point_velocity_status"] == "passed"
    point = report["native_point_velocity"]
    assert point["point_velocity_pairs"] == 224
    assert point["max_point_speed_vector_error_m_s"] < 1e-8
