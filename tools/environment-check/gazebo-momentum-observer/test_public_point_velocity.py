"""Analytic moving fixture and mutations only: no native acceptance here."""

import copy
import importlib.util
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

spec = importlib.util.spec_from_file_location(
    "driver", Path(__file__).with_name("run_fixture.py")
)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


@pytest.fixture
def streams():
    rows, poses = [], []
    for ns in range(m.loop.TICK, m.floating.END + 1, m.loop.TICK):
        t = ns * 1e-9
        row = {"ns": ns, "probe_local_m": list(m.PROBE), "links": {}}
        pose = {"ns": ns, "links": {}}
        for idx, n in enumerate(sorted(m.loop.NAMES), 1):
            # Distinct rotations + nonparallel axes and translated world origins.
            axis = np.array([idx * 0.05, 1, -0.3])
            axis /= np.linalg.norm(axis)
            omega = axis * (0.6 + idx * 0.1)
            rot = Rotation.from_rotvec(omega * t) * Rotation.from_euler(
                "xyz", [0.2, -0.1, 0.3]
            )
            pt = np.array([idx, 0.1 * t, 0.5 * -9.81 * t * t])
            vo = np.array([0.0, 0.1, -9.81 * t])
            rotation_rate = np.cross(omega, rot.apply(m.PROBE))
            row["links"][n] = {"vp": (vo + rotation_rate).tolist(), "v0": vo.tolist()}
            pose["links"][n] = [pt.tolist(), rot.as_quat().tolist()]
        rows.append(row)
        poses.append(pose)
    return rows, poses


def test_rotated_point_and_complete_grid(streams):
    out = m.point_velocity_gate(*streams)
    assert out["accepted"]
    assert out["point_velocity_pairs"] == 224
    assert out["scored_center_ns"] == [
        *range(30_000_000, 81_000_000, 10_000_000),
        *range(130_000_000, 381_000_000, 10_000_000),
    ]
    assert out["max_point_speed_vector_error_m_s"] < 1e-8
    assert out["max_rotating_contribution_error_m_s"] < 1e-8
    assert out["supported_same_link_rotating_effect_m_s"] > 0.1


@pytest.mark.parametrize(
    "damage", ["clock", "shape", "q", "name", "missing", "infinity", "offset"]
)
def test_structural_errors(streams, damage):
    rows, poses = streams
    if damage == "clock":
        poses[12]["ns"] += 1
    if damage == "shape":
        rows[4]["links"]["link_2"]["vp"] = [0, 0]
    if damage == "q":
        poses[12]["links"]["link_1"][1] = [0, 0, 0, 9]
    if damage == "name":
        rows[4]["links"]["dummy"] = rows[4]["links"].pop("link_0")
    if damage == "missing":
        poses.pop(2)
    if damage == "infinity":
        rows[4]["links"]["link_2"]["vp"][2] = np.inf
    if damage == "offset":
        rows[4]["probe_local_m"][2] += 0.01
    with pytest.raises(ValueError):
        m.point_velocity_gate(rows, poses)


@pytest.mark.parametrize(
    "damage",
    [
        "origin_only",
        "wrong_time",
        "missing_gravity_velocity",
        "rotate_other_body",
        "zero_motion",
        "stencil_disagreement",
    ],
)
def test_numeric_mutations_fail(streams, damage):
    rows, poses = streams
    if damage == "origin_only":
        for row in rows:
            for val in row["links"].values():
                val["vp"] = val["v0"]
    if damage == "wrong_time":
        rows[25]["links"]["link_1"] = copy.deepcopy(rows[24]["links"]["link_1"])
    if damage == "missing_gravity_velocity":
        for row in rows:
            for val in row["links"].values():
                val["vp"][2] = 0.0
    if damage == "rotate_other_body":
        for p in poses:
            p["links"]["link_1"][1] = p["links"]["dummy_link"][1]
    if damage == "zero_motion":
        for r, p in zip(rows, poses, strict=True):
            for n, x in r["links"].items():
                x["vp"] = x["v0"]
                p["links"][n][1] = [0, 0, 0, 1]
    if damage == "stencil_disagreement":
        poses[22]["links"]["link_0"][0][0] += 0.00012
    out = m.point_velocity_gate(rows, poses)
    assert not out["accepted"]
    if damage == "zero_motion":
        assert (
            out["minimum_supported_rotating_effect_m_s"]
            > out["supported_same_link_rotating_effect_m_s"]
        )
        assert out["max_point_speed_vector_error_m_s"] < 1e-8
    if damage == "stencil_disagreement":
        assert out["max_stencil_difference_m_s"] > m.STENCIL_MAX


def test_semi_implicit_uncompensated_gravity_has_half_solver_step_bias(streams):
    rows, poses = streams
    for pose in poses:
        t = pose["ns"] * 1e-9
        for pos, q in pose["links"].values():
            pos[2] -= 9.81 * 0.001 * 0.5 * t
    o = m.point_velocity_gate(rows, poses)
    assert o["accepted"]
    assert o["max_point_speed_vector_error_m_s"] == pytest.approx(0.004905, abs=5e-9)
    assert o["max_rotating_contribution_error_m_s"] < 1e-8


def test_reexpress_in_rotated_and_translated_world_with_alternating_quaternion_sign(
    streams,
):
    rows, poses = streams
    result = m.point_velocity_gate(rows, poses)
    Q = Rotation.from_euler("zyx", [-0.4, 0.7, 0.2])
    for i, (row, pose) in enumerate(zip(rows, poses, strict=True)):
        for name, body in row["links"].items():
            pos, q = pose["links"][name]
            pose["links"][name] = [
                (Q.apply(pos) + [4.0, -2.0, 1.0]).tolist(),
                ((-1) ** i * (Q * Rotation.from_quat(q)).as_quat()).tolist(),
            ]
            for key in ("v0", "vp"):
                body[key] = Q.apply(body[key]).tolist()
    rotated = m.point_velocity_gate(rows, poses)
    assert rotated["accepted"]
    for key in (
        "max_point_speed_vector_error_m_s",
        "max_rotating_contribution_error_m_s",
        "max_stencil_difference_m_s",
        "supported_same_link_rotating_effect_m_s",
    ):
        assert rotated[key] == pytest.approx(result[key], abs=2e-12)


def test_wrong_world_fixed_offset_is_not_body_fixed(streams):
    rows, _ = streams
    for row in rows:
        for idx, name in enumerate(sorted(m.loop.NAMES), 1):
            axis = np.array([idx * 0.05, 1, -0.3])
            omega = axis / np.linalg.norm(axis) * (0.6 + idx * 0.1)
            body = row["links"][name]
            # Fault: omega_W x offset_L, omitting R_WL, still moves and spins.
            body["vp"] = (body["v0"] + np.cross(omega, m.PROBE)).tolist()
    out = m.point_velocity_gate(*streams)
    assert not out["accepted"]
    assert out["max_rotating_contribution_error_m_s"] > m.ROTATING_MAX
    assert out["supported_same_link_rotating_effect_m_s"] >= m.MIN_POINT_EFFECT
