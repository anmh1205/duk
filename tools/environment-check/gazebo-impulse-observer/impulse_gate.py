"""Native signed impulse / momentum **internal consistency**, not physical validation.

Single free 1 kg synthetic cylinder, no actuation, fixed vertical gravity. The
body1 wrench is kept in its reported sign; only the reference calibration trial
can choose which global sign corresponds to force on the wheel. Nothing from
Gazebo transport is added to the native per-point force. Each advancing row is
the *end* of a physics step. The 80 ms boundary supplies the initial velocity;
the step ending there is not counted in the (80,120] ms impulse.

The frozen touchdown gate is reapplied to raw data in the same run. In
particular an explicit contact-free offset world must still cross the plane.
"""

import importlib.util
import math
from pathlib import Path

START_NS = 80_000_000
END_NS = 120_000_000
MAX_STEP_N_S = 0.005  # N*s
MAX_CUMULATIVE_N_S = 0.015  # both terminal and every prefix, N*s
MIN_POSITIVE_N_S = 0.2  # both endpoint momentum minus gravity and force, N*s
CALIBRATION_CASE = "narrow_1000us"
MASS_KG = 1.0
GRAVITY_Z = -9.81
JOIN_ATOL = 1e-10  # m/s: coincident link-frame origin and CoM in this fixture

CASES = {
    f"{label}_{dt // 1000}us": (dt, width, negative)
    for dt in (1_000_000, 500_000)
    for label, width, negative in (
        ("narrow", 0.02, False),
        ("wide", 0.08, False),
        ("offset", 0.08, True),
    )
}

_td_path = Path(__file__).resolve().parents[1] / "gazebo-touchdown-observer"
_td_spec = importlib.util.spec_from_file_location(
    "duk_impulse_registered_touchdown", _td_path / "touchdown_gate.py"
)
_touchdown = importlib.util.module_from_spec(_td_spec)
_td_spec.loader.exec_module(_touchdown)


def _need(ok, why):
    if not ok:
        raise ValueError(why)


def _number(x, label):
    _need(type(x) in (float, int), f"invalid {label}")
    try:
        ok = math.isfinite(x)
    except OverflowError:
        ok = False
    _need(ok, f"nonfinite {label}")
    return x


def _sum(terms):
    try:
        return math.fsum(terms)
    except (OverflowError, ValueError) as exc:
        raise ValueError("unrepresentable impulse sum") from exc


def _record(row, required):
    _need(isinstance(row, dict) and row.keys() >= set(required), "incomplete record")


def _exact_int(x, expected, label):
    _need(type(x) is int and x == expected, f"invalid/mismatched {label}")


def _raw_force(row, native):
    """Return a signed sum only if the exact native pair/point slots agree."""
    _need(row["component_present"] is True, "missing watched contact component")
    pairs = row["pairs"]
    _need(type(pairs) is list, "missing pair observations")
    expected = native["pairs"]  # already validated by unchanged touchdown scorer
    _need(len(pairs) == len(expected) <= 1, "missing, extra or duplicate watched pair")
    if not pairs:
        return 0.0
    pair = pairs[0]
    _record(
        pair, ("collision1_id", "collision2_id", "position_count", "body1_force_z_n")
    )
    c1, c2, n = expected[0]
    _exact_int(pair["collision1_id"], c1, "ordered collision1 ID")
    _exact_int(pair["collision2_id"], c2, "ordered collision2 ID")
    _exact_int(pair["position_count"], n, "ordered contact point count")
    forces = pair["body1_force_z_n"]
    _need(type(forces) is list and len(forces) == n, "missing/extra per-point wrench")
    return _sum(_number(v, "body1 force z") for v in forces)


def _prepare(name, streams):
    dt, width, negative = CASES[name]
    _record(streams, ("ecm", "poses", "contacts", "impulse"))
    td = _touchdown.score_case(
        streams["ecm"],
        streams["contacts"],
        streams["poses"],
        dt_ns=dt,
        width_m=width,
        negative=negative,
        camber_deg=10.0,
    )
    rows = streams["impulse"]
    _need(type(rows) is list and len(rows) == END_NS // dt, "incomplete impulse grid")
    steps = []
    prev_v = start_v = None
    for row, native in zip(rows, streams["ecm"], strict=True):
        _record(
            row,
            (
                "ns",
                "dt_ns",
                "iteration",
                "wheel_id",
                "ground_id",
                "mass_kg",
                "gravity_z_m_s2",
                "com_vz_m_s",
                "component_present",
                "pairs",
            ),
        )
        for k in ("ns", "dt_ns", "iteration", "wheel_id", "ground_id"):
            _exact_int(row[k], native[k], k)
        ns = row["ns"]
        m = _number(row["mass_kg"], "mass")
        g = _number(row["gravity_z_m_s2"], "gravity")
        _need(
            m == MASS_KG and g == GRAVITY_Z == native["gravity_z_m_s2"],
            "wrong mass or gravity",
        )
        v = _number(row["com_vz_m_s"], "CoM vertical velocity")
        _need(
            abs(v - native["vz_m_s"]) <= JOIN_ATOL,
            "inconsistent same-step CoM velocity",
        )
        try:
            fz = _raw_force(row, native)
        except ValueError as exc:
            raise ValueError(f"{ns} ns: {exc}") from exc
        if ns == START_NS:
            start_v = v
        elif ns > START_NS:
            seconds = dt * 1e-9
            steps.append(
                {
                    "ns": ns,
                    "prev_com_vz_m_s": prev_v,
                    "com_vz_m_s": v,
                    "raw_body1_force_z_n": fz,
                    "raw_body1_impulse_n_s": fz * seconds,
                    "momentum_minus_gravity_n_s": _sum(
                        (m * (v - prev_v), -m * g * seconds)
                    ),
                }
            )
        prev_v = v
    # Direct endpoint reference; do not derive the reported window momentum
    # simply by adding the same per-step reference used for the residual plot.
    reference = _sum(
        (
            MASS_KG * (prev_v - start_v),
            -MASS_KG * GRAVITY_Z * ((END_NS - START_NS) * 1e-9),
        )
    )
    return td, steps, reference


def _evaluate(steps, reference, sign):
    ledger = []
    residuals = []
    for row in steps:
        signed = sign * row["raw_body1_impulse_n_s"]
        residual = _sum((signed, -row["momentum_minus_gravity_n_s"]))
        residuals.append(residual)
        ledger.append(
            {
                **row,
                "signed_contact_n_s": signed,
                "residual_n_s": residual,
                "cumulative_residual_n_s": _sum(residuals),
            }
        )
    total = _sum(r["signed_contact_n_s"] for r in ledger)
    terminal = _sum((total, -reference))
    step_peak = max(ledger, key=lambda r: abs(r["residual_n_s"]))
    prefix_peak = max(ledger, key=lambda r: abs(r["cumulative_residual_n_s"]))
    metric = {
        "body1_to_wheel_sign": sign,
        "signed_contact_n_s": total,
        "momentum_minus_gravity_n_s": reference,
        "signed_window_residual_n_s": terminal,
        "max_abs_step_residual_n_s": abs(step_peak["residual_n_s"]),
        "worst_step_end_ns": step_peak["ns"],
        "max_abs_prefix_residual_n_s": abs(prefix_peak["cumulative_residual_n_s"]),
        "worst_prefix_end_ns": prefix_peak["ns"],
    }
    metric["residual_limits_pass"] = (
        metric["max_abs_step_residual_n_s"] <= MAX_STEP_N_S
        and metric["max_abs_prefix_residual_n_s"] <= MAX_CUMULATIVE_N_S
        and abs(terminal) <= MAX_CUMULATIVE_N_S
    )
    return metric, ledger


def score_impulse_suite(raw_by_name):
    """Score six exact, named, fresh raw stream sets. Raise ValueError on any failure."""
    _need(
        type(raw_by_name) is dict and raw_by_name.keys() == CASES.keys(),
        "incomplete/unknown fixture matrix",
    )
    trials = {}
    calibration = None
    sign = None
    # Calibration case first regardless of insertion order in raw_by_name.
    order = (CALIBRATION_CASE, *(k for k in CASES if k != CALIBRATION_CASE))
    for name in order:
        try:
            touchdown, steps, reference = _prepare(name, raw_by_name[name])
            if name == CALIBRATION_CASE:
                candidates = [_evaluate(steps, reference, s)[0] for s in (-1, 1)]
                winners = [r for r in candidates if r["residual_limits_pass"]]
                _need(
                    len(winners) == 1,
                    f"no unique sign from calibration residuals: {candidates}",
                )
                sign = winners[0]["body1_to_wheel_sign"]
                calibration = {
                    "case": name,
                    "body1_to_wheel_sign": sign,
                    "candidates": candidates,
                }
            metrics, ledger = _evaluate(steps, reference, sign)
            _need(
                metrics["residual_limits_pass"],
                f"signed impulse residual exceeded: {metrics}",
            )
            if not touchdown["negative"]:
                _need(
                    min(metrics["signed_contact_n_s"], reference) >= MIN_POSITIVE_N_S,
                    "insufficient positive contact and momentum response",
                )
            trials[name] = {"touchdown": touchdown, **metrics, "ledger": ledger}
        except ValueError as exc:
            raise ValueError(f"{name}: {exc}") from exc
    return {
        "accepted": True,
        "calibration": calibration,
        "limits": {
            "start_exclusive_ns": START_NS,
            "end_inclusive_ns": END_NS,
            "max_abs_step_residual_n_s": MAX_STEP_N_S,
            "max_abs_prefix_and_window_residual_n_s": MAX_CUMULATIVE_N_S,
            "min_positive_signed_and_reference_n_s": MIN_POSITIVE_N_S,
        },
        "touchdown_suite": _touchdown.score_suite(
            [r["touchdown"] for r in trials.values()]
        ),
        "trials": trials,
        "scope": "Synthetic same-backend impulse/momentum consistency only; not independent force validation or robot/hardware evidence.",
    }
