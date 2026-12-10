"""Analytic controls for the geometry gate. No native run or force evidence here."""

import copy
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

spec = importlib.util.spec_from_file_location(
    "passive_test_closure", Path(__file__).with_name("closure_gate.py")
)
g = importlib.util.module_from_spec(spec)
spec.loader.exec_module(g)


def _frame(ns, moving, twist_factor=1, endpoint=110_000_000, hinge_rad_s=1.5):
    """Two independent rays h, k form a parallelogram free in three-space.

    Build the direct kinematics from corner sums, not from the gate's local
    anchors or its functions. Give the entire assembly a translating and spinning
    base with a non-world hinge axis. Tilt precisely one of two rays at impact.
    """
    sec, age = ns * 1e-9, max(0, ns - endpoint) * 1e-9
    basis = R.from_euler("xyz", [0.52, -0.3, 0.67])
    ref = basis * R.from_rotvec([0, 0, 0.3 * sec])
    wref = basis.apply([0, 0, 0.3])
    drift = np.array([0.2, -0.34, 0.25])
    o = np.array([3.0, -4.0, 0.8]) + drift * sec
    rate = hinge_rad_s if moving else 0
    spin = rate * twist_factor * (ns > endpoint)
    hangle = rate * age
    h = np.array([np.cos(hangle), 0, -np.sin(hangle)]) * 0.5
    hd = np.array([-np.sin(hangle), 0, -np.cos(hangle)]) * (0.5 * spin)
    k = np.array([0.0, 0.0, -0.5])
    zero = np.zeros(3)
    out = {}
    data = [
        ("base_link", zero, zero, False, [0, 0, 0.035]),
        ("link_0", zero, zero, False, zero),
        ("link_1", h / 2, hd / 2, True, zero),
        ("link_2", h + k / 2, hd, False, zero),
        ("link_3", k / 2, zero, False, zero),
        (
            "link_4",
            k + h / 2,
            hd / 2,
            True,
            [0.0666666666666667, 0, -0.00666666666666667],
        ),
        ("dummy_link", h + k, hd, False, zero),
    ]
    for n, x, xd, turning, local in data:
        local_R = R.from_rotvec([0, float(turning) * hangle, 0])
        com_offset = local_R.apply(local)
        xd = xd + np.cross([0, float(turning) * spin, 0], com_offset)
        c = ref.apply(x + com_offset)
        centr = o + c
        vc = drift + np.cross(wref, c) + ref.apply(xd)
        omega = wref + ref.apply([0, spin * turning, 0])
        world = ref * local_R
        if n == "dummy_link":
            world = world * R.from_euler("x", 1.57079633)
        out[n] = dict(
            com=centr.tolist(),
            v=vc.tolist(),
            w=omega.tolist(),
            q=world.as_quat()[[3, 0, 1, 2]].tolist(),
        )
    return out


def make(
    *,
    topology="passive",
    near=True,
    dt=1_000_000,
    moving=None,
    twist_factor=1,
    impact=110_000_000,
    hinge_rad_s=1.5,
):
    moving = (topology == "passive" and near) if moving is None else moving
    stats = {
        j: _frame(j, moving, twist_factor, impact, hinge_rad_s)
        for j in range(80_000_000 - dt, 160_000_001, dt)
    }
    return [
        dict(
            sim_ns=j,
            step=j // dt,
            dt_ns=dt,
            topology=topology,
            weld=53 if topology == "passive" else None,
            pre=copy.deepcopy(stats[j - dt]),
            post=copy.deepcopy(stats[j]),
            contacts=[{"geometry_marker": "input to closure only"}]
            if near and j == impact + dt
            else [],
        )
        for j in range(80_000_000, 160_000_001, dt)
    ]


def score(rows, **kw):
    args = dict(topology="passive", positive=True, dt_ns=1_000_000)
    return g.score_closure(rows, **(args | kw))


@pytest.fixture(scope="module")
def nominal():
    return make()


@pytest.mark.parametrize("dt", [500_000, 1_000_000])
@pytest.mark.parametrize("top", ["fixed", "passive"])
@pytest.mark.parametrize("near", [True, False])
def test_independent_three_dimensional_motion_controls(dt, top, near):
    r = score(
        make(topology=top, near=near, dt=dt), topology=top, positive=near, dt_ns=dt
    )
    assert r["accepted"] and r["phase_samples"] == 2 * 80_000_000 // dt
    assert len(r["pair_maxima"]) == 7
    assert max(p["point_speed_m_s"] for p in r["pair_maxima"].values()) < 1e-12
    assert max(p["position_m"] for p in r["pair_maxima"].values()) < 1e-12
    assert len(json.dumps(r, allow_nan=False)) > 100
    if top == "passive" and near:
        assert r["hinges"]["A"]["min_excursion_rad"] == pytest.approx(-0.075)
        assert r["hinges"]["B"]["max_excursion_rad"] == pytest.approx(0.075)
        assert r["hinges"]["A"]["min_rate_rad_s"] == pytest.approx(-1.5)
        assert r["opposite_rate_run_ns"] == 50_000_000


def test_antipodal_quaternions_are_same_state(nominal):
    rows = copy.deepcopy(nominal)
    for r in rows[::3]:
        for b in r["post"].values():
            b["q"] = [-v for v in b["q"]]
    assert score(rows)["accepted"]


@pytest.mark.parametrize(
    "change",
    [
        lambda r: r.pop(15),
        lambda r: r.reverse(),
        lambda r: r.insert(30, r[30]),
        lambda r: r[0].update(dt_ns=True),
        lambda r: r[0].update(sim_ns=81e6),
        lambda r: r[35].update(step=0),
        lambda r: r[0].update(weld=None),
        lambda r: r[15].update(weld=54),
        lambda r: r[5].update(weld=True),
        lambda r: r[32].pop("pre"),
        lambda r: r[2]["pre"].pop("dummy_link"),
        lambda r: r[2]["post"].update(foreign=r[2]["post"]["link_0"]),
        lambda r: r[3]["pre"]["link_4"].update(q=[2.0, 0, 0, 0]),
        lambda r: r[11]["post"]["link_2"].update(w=[False, 0, 0]),
        lambda r: r[7]["pre"]["dummy_link"].update(v=[0, 0, float("nan")]),
        lambda r: r[23].update(contacts=None),
        lambda r: r[31].update(contacts=[]),
        lambda r: r[1].update(contacts=[{}]),
        lambda r: r[0].update(topology="fixed"),
        lambda r: r[6]["pre"]["base_link"].update(com=[-1, 0, 1]),
    ],
)
def test_bad_archive_fails_closed(nominal, change):
    rows = copy.deepcopy(nominal)
    change(rows)
    with pytest.raises(ValueError):
        score(rows)


def _in_phases(row, idx, link):
    return (row[idx]["post"][link], row[idx + 1]["pre"][link])


@pytest.mark.parametrize(
    ("link", "field", "delta", "failure"),
    [
        ("dummy_link", "com", [0.008, 0, 0], "closure:anchor position"),
        ("dummy_link", "v", [0, 0.11, 0], "closure:anchor velocity"),
        ("dummy_link", "w", [0, 0.20, 0], "closure:weld angular speed"),
        ("link_3", "v", [0.08, 0, 0], "B:anchor velocity"),
        ("link_0", "com", [0, 0, 0.008], "A0:anchor position"),
    ],
)
def test_seam_preserving_endpoint_corruptions(nominal, link, field, delta, failure):
    rows = copy.deepcopy(nominal)
    for b in _in_phases(rows, 50, link):
        b[field] = (np.asarray(b[field]) + delta).tolist()
    with pytest.raises(g.ClosureFailure) as exc:
        score(rows)
    assert failure in exc.value.report["failures"]
    assert not exc.value.report["accepted"]


def test_constant_wrong_weld_orientation(nominal):
    rows = copy.deepcopy(nominal)
    for row in rows:
        for phase in ("pre", "post"):
            b = row[phase]["dummy_link"]
            b["q"] = (
                (
                    R.from_quat(np.asarray(b["q"])[[1, 2, 3, 0]])
                    * R.from_rotvec([0, 0.01, 0])
                )
                .as_quat()[[3, 0, 1, 2]]
                .tolist()
            )
    with pytest.raises(g.ClosureFailure) as exc:
        score(rows)
    assert "closure:weld orientation" in exc.value.report["failures"]


def test_common_tumble_is_not_passive_articulation():
    with pytest.raises(g.ClosureFailure) as exc:
        score(make(moving=False))
    assert {
        "sustained opposite hinge excursions",
        "sustained opposite hinge rates",
    } <= set(exc.value.report["failures"])


def test_articulation_in_a_rigid_control_is_not_a_pass():
    with pytest.raises(g.ClosureFailure, match="quiet/rigid rotation"):
        score(make(topology="fixed", moving=True), topology="fixed")


def test_articulation_in_a_quiet_negative_is_not_a_pass():
    with pytest.raises(g.ClosureFailure, match="quiet/rigid angular_speed"):
        score(make(near=False, moving=True), positive=False)


def test_twists_can_satisfy_every_joint_but_disagree_with_pose():
    with pytest.raises(g.ClosureFailure) as exc:
        score(make(twist_factor=0.6))
    r = exc.value.report
    assert max(p["point_speed_m_s"] for p in r["pair_maxima"].values()) < 1e-12
    assert r["opposite_rate_run_ns"] >= 2_000_000
    assert set(r["failures"]) == {
        "A:pose-rate disagreement",
        "B:pose-rate disagreement",
    }


def test_world_fixed_hinge_axis_assumption_would_fail_three_dimensional_oracle(nominal):
    # Axis is tilted; a world omega_y projection is not the 1.5 rad/s native rate.
    a = nominal[-1]["post"]
    assert abs((a["link_2"]["w"][1] - a["link_1"]["w"][1]) + 1.5) > 0.2
    assert score(nominal)["hinges"]["A"]["min_rate_rad_s"] == pytest.approx(-1.5)


def test_short_window_is_not_positive_evidence():
    with pytest.raises(ValueError, match="insufficient quiet"):
        score(make(impact=84_000_000))


@pytest.mark.parametrize(
    "change",
    [
        lambda rows: rows.pop(0),
        lambda rows: rows.insert(0, copy.deepcopy(rows[0])),
        lambda rows: rows[0].update(step=rows[0]["step"] - 1),
        lambda rows: rows[0].update(weld=42),
        lambda rows: rows[0].update(contacts=[{"already_touching": True}]),
        # Only the first pre-state is displaced *as a coherent rigid assembly*.
        # No pairwise anchor or any later seam can see this perturbation.
        lambda rows: [
            b.update(com=(np.array(b["com"]) + [0.1, -0.24, 0.05]).tolist())
            for b in rows[1]["pre"].values()
        ],
    ],
)
def test_left_boundary_is_an_independent_native_witness(nominal, change):
    rows = copy.deepcopy(nominal)
    change(rows)
    with pytest.raises(ValueError):
        score(rows)


def test_emitted_fixture_matches_independently_frozen_link_frames():
    # Cross-contract test: scorer never imports or adapts its landmarks to
    # the generator. Read the actual public input declaration independently.
    import xml.etree.ElementTree as ET

    import fixtures

    for case in fixtures.CASES:
        sdf = ET.fromstring(fixtures.build_fixture(case)[0])
        model = sdf.find(".//model[@name='closed_loop_demo_model']")
        links = {el.attrib["name"]: el for el in model.findall("link")}
        assert set(links) == set(g.NAMES)
        for name, link in links.items():
            pose = list(map(float, link.findtext("pose", "0 0 0 0 0 0").split()))
            inertial = list(
                map(float, link.findtext("inertial/pose", "0 0 0 0 0 0").split())
            )
            np.testing.assert_allclose(
                pose, [*g.REST[name], 0, 0, 0], atol=1e-12, rtol=0
            )
            np.testing.assert_allclose(
                inertial[:3], g.LOCAL_COM[name], atol=1e-13, rtol=0
            )
            expected = g.DUMMY_INERTIAL if name == g.DUMMY else R.identity()
            assert (
                expected.inv() * R.from_euler("xyz", inertial[3:])
            ).magnitude() < 1e-12
        if case.topology == "passive":
            for key, parent, child, lp, lc in g.PAIRS:
                if key == "closure":
                    plug = model.find(
                        "plugin[@name='gz::sim::systems::DetachableJoint']"
                    )
                    assert (
                        plug.findtext("parent_link"),
                        plug.findtext("child_link"),
                    ) == (parent, child)
                else:
                    joint = model.find(f"joint[@name='joint_{key}']")
                    assert (joint.findtext("parent"), joint.findtext("child")) == (
                        parent,
                        child,
                    )
                    local = list(
                        map(float, joint.findtext("pose", "0 0 0 0 0 0").split())
                    )
                    np.testing.assert_allclose(local[:3], lc, atol=1e-13, rtol=0)
                    if key != "D0":
                        np.testing.assert_allclose(
                            list(map(float, joint.findtext("axis/xyz").split())),
                            [0, 1, 0],
                        )
                np.testing.assert_allclose(
                    np.array(g.REST[child]) + lc - g.REST[parent],
                    lp,
                    atol=1e-13,
                    rtol=0,
                )


def test_bad_declared_mode(nominal):
    with pytest.raises(ValueError):
        score(nominal, topology="welded")
    with pytest.raises(ValueError):
        score(nominal, dt_ns=1_000_000.0)


def test_one_tick_spikes_do_not_satisfy_continuous_support():
    assert (
        g._run_ns([False, True, False, True, True, False, True], 500_000) == 1_000_000
    )


@pytest.mark.parametrize("dt", [500_000, 1_000_000])
def test_world_rotated_continuous_hinges_cross_principal_angle_cut(dt):
    # A synthetic coordinate-chart stress case, not a plausible impact speed.
    rows = make(dt=dt, hinge_rad_s=80.0)
    for row in rows[::5]:
        for state in row["post"].values():
            state["q"] = [-x for x in state["q"]]
    r = score(rows, dt_ns=dt)
    assert r["hinges"]["A"]["min_excursion_rad"] == pytest.approx(-4.0)
    assert r["hinges"]["B"]["max_excursion_rad"] == pytest.approx(+4.0)


@pytest.mark.parametrize("dt", [500_000, 1_000_000])
def test_independent_strength_and_duration_discriminators(dt):
    with pytest.raises(g.ClosureFailure) as slow:
        score(make(dt=dt, hinge_rad_s=0.0999), dt_ns=dt)
    assert slow.value.report["failures"] == ["sustained opposite hinge rates"]
    assert score(make(dt=dt, hinge_rad_s=0.1001), dt_ns=dt)["accepted"]
    with pytest.raises(g.ClosureFailure) as short:
        score(make(dt=dt, impact=144_000_000, hinge_rad_s=0.2), dt_ns=dt)
    assert short.value.report["failures"] == ["sustained opposite hinge excursions"]
    assert score(make(dt=dt, impact=144_000_000, hinge_rad_s=0.4), dt_ns=dt)["accepted"]


@pytest.mark.parametrize("offset", range(8))
def test_scalar_angle_report_is_exact_for_strided_quaternions(offset):
    # Identical values at all 64-byte offsets; no particular CPU dispatch
    # implementation or libm output is assumed across different platforms.
    rng = np.random.default_rng(1278)
    q = rng.standard_normal((320, 4))
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    q[:4, [1, 3]] = ((0.0, -1.0), (-0.0, -1.0), (1.0, 0.0), (-1.0, 0.0))
    mem = np.empty(q.size + 8)
    start = (offset - mem.ctypes.data // 8) % 8
    other = mem[start : start + q.size].reshape(q.shape)
    other[:] = q
    assert other.ctypes.data % 64 == offset * 8
    expected = np.array([math.atan2(row[1], row[3]) for row in q])
    assert g._atan2(other[:, 1], other[:, 3]).tobytes() == expected.tobytes()


def test_gate_does_not_depend_on_vector_atan2_dispatch(nominal, monkeypatch):
    # Some vector kernels differ from libm by one ULP. Simulate only that
    # dispatch difference; the archive, thresholds and all other math are fixed.
    base = score(nominal)
    original = np.arctan2

    def alternate(y, x):
        angle = original(y, x)
        return np.where(np.abs(angle) > 0, np.nextafter(angle, 0.0), angle)

    monkeypatch.setattr(np, "arctan2", alternate)
    assert json.dumps(score(nominal), sort_keys=True) == json.dumps(
        base, sort_keys=True
    )
