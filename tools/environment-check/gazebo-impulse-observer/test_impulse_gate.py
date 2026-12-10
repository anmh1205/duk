"""Fabricated signed force, now backed by NO transport or simulator measurement."""

import importlib.util
import json
from pathlib import Path

import pytest


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


HERE = Path(__file__).resolve().parent
gate = _load("duk_impulse_tested", HERE / "impulse_gate.py")
# The original touchdown test fixture constructs semi-implicit free fall up to
# the first intersection, followed by a stop. It computes *no force data*.
td = _load(
    "duk_touchdown_fabricated",
    HERE.parent / "gazebo-touchdown-observer" / "test_touchdown_gate.py",
)


def synthetic(sign=-1):
    out = {}
    for dt in (1_000_000, 500_000):
        for label, width, off in (
            ("narrow", 0.02, False),
            ("wide", 0.08, False),
            ("offset", 0.08, True),
        ):
            e, c, p, _ = td.inputs(dt, width, off)
            impulse = []
            first = True
            for row in e:
                pairs = []
                if row["pairs"]:
                    # A unit mass starting at rest has accumulated gravity for
                    # exactly i dt on its first supported step; to stop it use
                    # F = i*m*9.81. After that, support just balances weight.
                    force = (row["iteration"] if first else 1) * 9.81 * sign
                    first = False
                    pairs.append(
                        {
                            "collision1_id": row["wheel_id"],
                            "collision2_id": row["ground_id"],
                            "position_count": 2,
                            "body1_force_z_n": [1.25 * force, -0.25 * force],
                        }
                    )
                impulse.append(
                    {
                        **{
                            k: row[k]
                            for k in (
                                "ns",
                                "iteration",
                                "dt_ns",
                                "wheel_id",
                                "ground_id",
                                "gravity_z_m_s2",
                                "component_present",
                            )
                        },
                        "pairs": pairs,
                        "com_vz_m_s": row["vz_m_s"],
                        "mass_kg": 1.0,
                    }
                )
            out[f"{label}_{dt // 1000}us"] = {
                "ecm": e,
                "contacts": c,
                "poses": p,
                "impulse": impulse,
            }
    return out


@pytest.mark.parametrize("sign", [-1, 1])
def test_signed_six_case_matrix_known_impulses(sign):
    raw = dict(reversed(synthetic(sign).items()))
    s = gate.score_impulse_suite(raw)
    assert s["accepted"] and s["touchdown_suite"]["matrix_size"] == 6
    assert s["calibration"]["case"] == "narrow_1000us"
    assert s["calibration"]["body1_to_wheel_sign"] == sign
    good, bad = sorted(
        s["calibration"]["candidates"], key=lambda r: not r["residual_limits_pass"]
    )
    assert good["residual_limits_pass"] and not bad["residual_limits_pass"]
    assert bad["max_abs_step_residual_n_s"] > 1.5 and bad["signed_contact_n_s"] < -1.1
    for name, r in s["trials"].items():
        assert r["body1_to_wheel_sign"] == sign  # including both offsets
        dt = 500_000 if name.endswith("_500us") else 1_000_000
        ledger = r["ledger"]
        assert [x["ns"] for x in ledger] == list(
            range(80_000_000 + dt, 120_000_001, dt)
        )
        assert ledger[0]["prev_com_vz_m_s"] == pytest.approx(-9.81 * 0.08)
        assert r["max_abs_step_residual_n_s"] < 1e-14
        assert r["max_abs_prefix_residual_n_s"] < 1e-14
        # Ended at rest by 120 ms, or still freely falling with no collision.
        expected = 0.0 if name.startswith("offset") else 9.81 * 0.12
        assert r["signed_contact_n_s"] == pytest.approx(expected, abs=1e-13)
        assert r["momentum_minus_gravity_n_s"] == pytest.approx(expected, abs=1e-13)
        assert abs(r["signed_window_residual_n_s"]) < 1e-13
    assert json.loads(json.dumps(s, allow_nan=False)) == s


@pytest.mark.parametrize(
    "kind",
    [
        "duplicate_case",
        "lost_case",
        "lost_tick",
        "duplicated",
        "shift_stamps",
        "shift_force_only",
        "shift_vel_only",
        "shift_both_velocity_streams",
        "shift_iter",
        "bool_dt",
        "bad_dt",
        "bad_id",
        "swapped_ids",
        "ordered_pair",
        "component_absent",
        "missing_pairs",
        "empty_instead",
        "missing_wrench",
        "partial_wrench",
        "bool_force",
        "nonfinite_force",
        "overflow_force",
        "extra_pair",
        "npoints",
        "bool_count",
        "mass",
        "gravity",
        "negative_unknown_instead_of_empty",
        "offset_no_crossing",
        "abs_force",
        "doubled",
        "wrong_sign",
        "window",
        "prefix_only",
        "no_calibration",
        "calibration_only_flip",
        "missing_boundary",
    ],
)
def test_reject_mutated_streams(kind):
    raw = synthetic()
    s = raw["wide_1000us"]
    a = s["impulse"]
    index = next(i for i, r in enumerate(a) if r["pairs"])
    r = a[index]
    q = r["pairs"][0]
    if kind == "duplicate_case":
        raw["another"] = s
    elif kind == "lost_case":
        del raw["offset_500us"]
    elif kind == "lost_tick":
        a.pop(7)
    elif kind == "duplicated":
        a[10] = a[9]
    elif kind == "shift_stamps":
        for row in a:
            row["ns"] += row["dt_ns"]
    elif kind == "shift_force_only":
        # Shift only forces by a whole step, preserving point counts, total
        # impulse, and the original nonempty bracket.
        later = a[index + 1]["pairs"][0]
        later["body1_force_z_n"], q["body1_force_z_n"] = (
            q["body1_force_z_n"],
            later["body1_force_z_n"],
        )
    elif kind == "shift_vel_only":
        r["com_vz_m_s"] = a[index - 1]["com_vz_m_s"]
    elif kind == "shift_both_velocity_streams":
        r["com_vz_m_s"] = s["ecm"][index]["vz_m_s"] = a[index - 1]["com_vz_m_s"]
    elif kind == "shift_iter":
        r["iteration"] += 1
    elif kind == "bool_dt":
        a[0]["dt_ns"] = True
    elif kind == "bad_dt":
        a[0]["dt_ns"] //= 2
    elif kind == "bad_id":
        a[0]["wheel_id"] += 1
    elif kind == "swapped_ids":
        q["collision1_id"], q["collision2_id"] = q["collision2_id"], q["collision1_id"]
    elif kind == "ordered_pair":
        q["collision1_id"] = r["ground_id"]
    elif kind == "component_absent":
        a[0].update(component_present=False, pairs=None)
    elif kind == "missing_pairs":
        del r["pairs"]
    elif kind == "empty_instead":
        r["pairs"] = []
    elif kind == "missing_wrench":
        q["body1_force_z_n"] = None
    elif kind == "partial_wrench":
        q["body1_force_z_n"].pop()
    elif kind == "bool_force":
        q["body1_force_z_n"][0] = True
    elif kind == "nonfinite_force":
        q["body1_force_z_n"][0] = float("nan")
    elif kind == "overflow_force":
        q["body1_force_z_n"] = [1e308, 1e308]
    elif kind == "extra_pair":
        r["pairs"].append(q.copy())
    elif kind == "npoints":
        q["position_count"] += 1
    elif kind == "bool_count":
        q["position_count"] = True
    elif kind == "mass":
        a[0]["mass_kg"] = 1.1
    elif kind == "gravity":
        r["gravity_z_m_s2"] = 9.81
    elif kind == "negative_unknown_instead_of_empty":
        raw["offset_500us"]["impulse"][-1]["pairs"] = None
    elif kind == "offset_no_crossing":
        neg = raw["offset_1000us"]
        neg["ecm"][-1]["z_m"] = neg["poses"][-1]["z_m"] = 0.17
    elif kind in ("abs_force", "doubled", "wrong_sign"):
        for row in a[index:]:
            f = row["pairs"][0]["body1_force_z_n"]
            f[:] = [
                abs(z) if kind == "abs_force" else z * (2 if kind == "doubled" else -1)
                for z in f
            ]
    elif kind in ("window", "prefix_only"):
        # 0.004 N*s < step limit; 5 adjacent increments exceed prefix and
        # window limits. Restoring via equal opposite errors saves the
        # terminal sum but must not save the prefix-only impostor.
        for j in range(5):
            a[index + j]["pairs"][0]["body1_force_z_n"][0] += 4
            if kind == "prefix_only":
                a[index + 5 + j]["pairs"][0]["body1_force_z_n"][0] -= 4
    elif kind in ("no_calibration", "calibration_only_flip"):
        for row in raw["narrow_1000us"]["impulse"]:
            for pair in row["pairs"]:
                pair["body1_force_z_n"] = [
                    z * (0 if kind == "no_calibration" else -1)
                    for z in pair["body1_force_z_n"]
                ]
    elif kind == "missing_boundary":
        a[79]["ns"] = 79_999_999
    else:
        pytest.fail("unknown mutation")
    with pytest.raises(ValueError):
        gate.score_impulse_suite(raw)


@pytest.mark.parametrize("name", ["narrow_1000us", "wide_500us"])
def test_minimum_response_is_separate_from_residuals(name):
    raw = synthetic(sign=1)
    s = raw[name]
    # Deliberately invent a terminal kick. Both observables receive exactly
    # the same increment; residuals still agree and the earlier touchdown
    # response remains strong, but only +0.1 N*s remains across the window.
    last = s["impulse"][-1]
    delta_v = 0.10 - 9.81 * 0.12
    last["com_vz_m_s"] += delta_v
    s["ecm"][-1]["vz_m_s"] += delta_v
    last["pairs"][0]["body1_force_z_n"][0] += delta_v / (last["dt_ns"] * 1e-9)
    with pytest.raises(ValueError, match="insufficient positive contact and momentum"):
        gate.score_impulse_suite(raw)
