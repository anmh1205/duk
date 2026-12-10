"""Fabricated stream controls only: never treat these as native observations."""

import importlib.util
import math
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location(
    "duk_touchdown_gate_tested", Path(__file__).with_name("touchdown_gate.py")
)
gate = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gate)


def inputs(dt=1_000_000, width=0.08, negative=False):
    # Independent closed form in the fixture's plane coordinates. Synthetic
    # motion stops at a predetermined step; this is not a contact simulation.
    e, c, p = [], [], []
    rad = math.radians(10)
    extent = max(
        0.12 * math.cos(rad) + q * math.sin(rad) for q in (-width / 2, width / 2)
    )
    for i, ns in enumerate(range(dt, 120_000_001, dt), 1):
        t = ns / 1e9
        z = 0.17 - 0.5 * 9.81 * t * (t + dt * 1e-9)
        vz = -9.81 * t
        touched = not negative and z <= extent
        if touched:
            z, vz = extent, 0.0
            c.append({"ns": ns, "pairs": [[4, 8, 2, ns]]})
        e.append(
            {
                "ns": ns,
                "dt_ns": dt,
                "iteration": i,
                "gz_sim_build": "8.15.0",
                "wheel_id": 4,
                "ground_id": 8,
                "wheel_model_id": 3,
                "component_present": True,
                "pairs": [[4, 8, 2]] if touched else [],
                "z_m": z,
                "vz_m_s": vz,
                "axis_z": math.sin(rad),
                "radius_m": 0.12,
                "width_m": width,
                "ground_top_z_m": 0,
                "x_m": 0,
                "y_m": 0,
                "ground_x_m": 3 if negative else 0,
                "ground_y_m": 0,
                "ground_size_x_m": 2,
                "ground_size_y_m": 2,
                "gravity_z_m_s2": -9.81,
            }
        )
        p.append({"ns": ns, "z_m": z})
    kw = dict(dt_ns=dt, width_m=width, camber_deg=10.0, negative=negative)
    return e, c, p, kw


def scored(dt, width, negative):
    e, c, p, kw = inputs(dt, width, negative)
    return gate.score_case(e, c, p, **kw)


def six():
    return [
        scored(d, w, n)
        for d in (500_000, 1_000_000)
        for w, n in ((0.02, False), (0.08, False), (0.08, True))
    ]


def test_six_case_happy_path_and_margins():
    cases = six()
    out = gate.score_suite(cases)
    assert out["matrix_size"] == 6
    assert len(out["timestep_refinement"]) == 2
    for c in cases:
        assert c["ecm_ticks"] == c["pose_ticks"] == 120_000_000 // c["dt_ns"]
        assert c["maximum_pose_ecm_z_error_m"] == 0
        if c["negative"]:
            assert c["first_pair_bracket_ns"] is c["first_stock_ns"] is None
            assert c["final_reference_gap_m"] < -0.012
            assert c["stock_positive_packets"] == 0
        else:
            lo, hi = c["first_pair_bracket_ns"]
            assert hi - lo == c["dt_ns"] and hi == c["first_stock_ns"]
            witness = {r["ns"]: r for r in c["witness_rows"]}
            assert witness[lo]["native_pair_points"] == 0
            assert witness[hi]["native_pair_points"] == 2
            assert c["maximum_post_onset_vz_minus_freefall_m_s"] > 0.20
    assert all(r["minimum_separation_ns"] > 0 for r in out["native_bracket_order"])


@pytest.mark.parametrize(
    "kind",
    [
        "lost_ecm",
        "swap_ecm",
        "duplicate_ecm",
        "iteration",
        "dt",
        "fractional_time",
        "reset",
        "stock_missing_first",
        "stock_duplicate",
        "stock_reordered",
        "stock_nested",
        "stock_foreign",
        "stock_wrong_count",
        "stock_empty",
        "stock_old",
        "missing_pose",
        "rewound_pose",
        "pose_nearest",
        "pose_shift",
        "pose_nan",
        "lost_component",
        "null_pairs",
        "empty_count",
        "wrong_order",
        "spurious_other",
        "duplicate_pair",
        "changed_ground_id",
        "aliased_model_id",
        "boolean_id",
        "bad_width",
        "bad_build",
        "oversize",
        "boolean_v",
        "NaN_position",
        "unit_axis",
        "wrong_floor",
        "bad_g",
        "wrong_box",
        "outside",
        "air_z",
        "air_v",
        "air_tilt",
        "first_way_too_early",
        "no_response",
        "late_sensor",
        "none",
    ],
)
def test_single_bad_stream_must_not_qualify(kind):
    e, c, p, kw = inputs()
    mid = e[78]
    onset = next(x for x in e if x["pairs"])
    if kind == "lost_ecm":
        del e[62]
    elif kind == "swap_ecm":
        e[10], e[11] = e[11], e[10]
    elif kind == "duplicate_ecm":
        e[11] = e[10]
    elif kind == "iteration":
        mid["iteration"] += 1
    elif kind == "dt":
        mid["dt_ns"] += 1
    elif kind == "fractional_time":
        mid["ns"] = float(mid["ns"])
    elif kind == "reset":
        mid["ns"] = 0
    elif kind == "stock_missing_first":
        del c[0]
    elif kind == "stock_duplicate":
        c.append(c[-1])
    elif kind == "stock_reordered":
        c[1], c[2] = c[2], c[1]
    elif kind == "stock_nested":
        c[0]["pairs"][0][-1] += 1
    elif kind == "stock_foreign":
        c[0]["pairs"][0][1] = 9
    elif kind == "stock_wrong_count":
        c[0]["pairs"][0][2] = 1
    elif kind == "stock_empty":
        c[0]["pairs"] = []
    elif kind == "stock_old":
        c[0]["ns"] -= 1
    elif kind == "missing_pose":
        del p[11]
    elif kind == "rewound_pose":
        p[20] = p[19]
    elif kind == "pose_nearest":
        p[47]["ns"] += 1
    elif kind == "pose_shift":
        p[47]["z_m"] += 1e-7
    elif kind == "pose_nan":
        p[0]["z_m"] = math.nan
    elif kind == "lost_component":
        mid["component_present"] = False
    elif kind == "null_pairs":
        mid["pairs"] = None
    elif kind == "empty_count":
        onset["pairs"][0][2] = 0
    elif kind == "wrong_order":
        onset["pairs"] = [[8, 4, 2]]
    elif kind == "spurious_other":
        mid["pairs"] = [[4, 89, 1]]
    elif kind == "duplicate_pair":
        onset["pairs"] *= 2
    elif kind == "changed_ground_id":
        mid["ground_id"] = 9
    elif kind == "aliased_model_id":
        mid["wheel_model_id"] = 4
    elif kind == "boolean_id":
        mid["wheel_id"] = True
    elif kind == "bad_width":
        mid["width_m"] *= 2
    elif kind == "bad_build":
        mid["gz_sim_build"] = "8.16.0"
    elif kind == "oversize":
        mid["z_m"] = 10**1000
    elif kind == "boolean_v":
        mid["vz_m_s"] = False
    elif kind == "NaN_position":
        mid["z_m"] = math.nan
    elif kind == "unit_axis":
        e[-1]["axis_z"] = 1.1
    elif kind == "wrong_floor":
        mid["ground_top_z_m"] = 0.001
    elif kind == "bad_g":
        mid["gravity_z_m_s2"] = -1.0
    elif kind == "wrong_box":
        mid["ground_size_x_m"] = 0.2
    elif kind == "outside":
        mid["x_m"] = 1.5
    elif kind == "air_z":
        mid["z_m"] += 0.01
        p[78]["z_m"] = mid["z_m"]
    elif kind == "air_v":
        mid["vz_m_s"] = 0
    elif kind == "air_tilt":
        mid["axis_z"] *= -1
    elif kind == "first_way_too_early":
        mid["pairs"] = [[4, 8, 1]]
        c.insert(0, {"ns": mid["ns"], "pairs": [[4, 8, 1, mid["ns"]]]})
    elif kind == "no_response":
        for row in e:
            row["vz_m_s"] = -9.81 * row["ns"] * 1e-9
    elif kind == "late_sensor":
        for row in e:
            if row["ns"] < 100_000_000:
                row["pairs"] = []
        c[:] = [r for r in c if r["ns"] >= 100_000_000]
    elif kind == "none":
        for row in e:
            row["pairs"] = []
        c.clear()
    with pytest.raises(ValueError):
        gate.score_case(e, c, p, **kw)


def test_stock_silence_after_first_is_not_recoded_as_native_empty():
    e, c, p, kw = inputs()
    result = gate.score_case(e, c[:1], p, **kw)
    assert result["stock_positive_packets"] == 1
    assert result["native_positive_ticks"] == len(c)
    assert result["native_positive_ticks_without_stock_packet"] == len(c) - 1
    assert result["witness_rows"][-1]["native_pair_points"] == 2


@pytest.mark.parametrize(
    "kind", ["no_cross", "hidden_contact", "ghost", "missing_heartbeat", "wrong_floor"]
)
def test_negative_requires_persistent_coverage_positive_approach_and_nonoverlap(kind):
    e, c, p, kw = inputs(negative=True)
    if kind == "no_cross":
        for row, pose in zip(e, p, strict=True):
            row["z_m"] += 0.03
            pose["z_m"] = row["z_m"]
    elif kind == "hidden_contact":
        e[-1]["pairs"] = [[4, 8, 1]]
    elif kind == "ghost":
        c = [{"ns": 110_000_000, "pairs": [[4, 8, 1, 110_000_000]]}]
    elif kind == "missing_heartbeat":
        e[-1]["component_present"] = 0
    elif kind == "wrong_floor":
        e[50]["ground_x_m"] = 0
    with pytest.raises(ValueError):
        gate.score_case(e, c, p, **kw)


def test_zero_pose_optional_but_must_match_initial_height_and_stamp():
    e, c, p, kw = inputs()
    assert gate.score_case(e, c, [{"ns": 0, "z_m": 0.17}, *p], **kw)["accepted"]
    for bad in ({"ns": 0, "z_m": 0}, {"ns": 1, "z_m": 0.17}):
        with pytest.raises(ValueError):
            gate.score_case(e, c, [bad, *p], **kw)


@pytest.mark.parametrize("kind", ["missing", "replayed", "overlap", "refinement"])
def test_partial_or_unresolved_matrix_not_a_width_order(kind):
    cases = six()
    if kind == "missing":
        del cases[-1]
    elif kind == "replayed":
        cases[-1] = cases[0]
    elif kind == "overlap":
        cases[1]["first_pair_bracket_ns"] = cases[0]["first_pair_bracket_ns"]
    elif kind == "refinement":
        cases[3]["first_pair_bracket_ns"] = [106_000_000, 107_000_000]
    with pytest.raises(ValueError):
        gate.score_suite(cases)


@pytest.mark.parametrize("damage", ["far_bracket", "deep_post", "drifting_air"])
def test_position_and_event_require_consistent_motion_not_just_packets(damage):
    e, c, p, kw = inputs()
    if damage == "drifting_air":
        e[30]["x_m"] = 0.05
    else:
        i = next(i for i, row in enumerate(e) if row["pairs"])
        if damage == "deep_post":
            i = -1
        e[i]["z_m"] += 0.1 if damage == "far_bracket" else -0.1
        p[i]["z_m"] = e[i]["z_m"]
    with pytest.raises(ValueError):
        gate.score_case(e, c, p, **kw)


@pytest.mark.parametrize(
    "damage",
    [
        "reversed",
        "fractional",
        "wide",
        "offgrid",
        "beyond_end",
        "stock_shift",
        "positive_silent",
        "negative_bracket",
        "negative_positive",
        "integer_marker",
        "truncated_ecm",
        "invalid_missing_count",
    ],
)
def test_suite_rejects_incoherent_event_metadata(damage):
    cases = six()
    case, negative = cases[0], cases[2]
    dt = case["dt_ns"]
    br = case["first_pair_bracket_ns"]
    if damage == "reversed":
        br.reverse()
    elif damage == "fractional":
        br[0] += 0.125
    elif damage == "wide":
        br[0] -= dt
    elif damage == "offgrid":
        br[0] += 1
        br[1] += 1
        case["first_stock_ns"] += 1
    elif damage == "beyond_end":
        br[:] = [120_000_000, 120_000_000 + dt]
        case["first_stock_ns"] = br[1]
    elif damage == "stock_shift":
        case["first_stock_ns"] += dt
    elif damage == "positive_silent":
        case["stock_positive_packets"] = 0
        case["native_positive_ticks_without_stock_packet"] = case[
            "native_positive_ticks"
        ]
    elif damage == "negative_bracket":
        negative["first_pair_bracket_ns"] = br
    elif damage == "negative_positive":
        negative["native_positive_ticks"] = negative["stock_positive_packets"] = 1
    elif damage == "integer_marker":
        negative["negative"] = 1
    elif damage == "truncated_ecm":
        negative["ecm_ticks"] -= 1
    else:
        case["native_positive_ticks_without_stock_packet"] += 1
    with pytest.raises(ValueError):
        gate.score_suite(cases)
