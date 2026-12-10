"""Frozen closure and relative-motion requirements for the seven-link public fixture.

The local geometry is an independent read of the reviewed model at rest. No fitted
thresholds/angles, commands, or numerical replacements for native point velocities.
"""

import math

import numpy as np
from scipy.spatial.transform import Rotation

START_NS, END_NS = 80_000_000, 160_000_000
# Requirements, not fitted solver accuracies: 1 mm is 0.2% of a 0.5 m bar;
# 0.04 m/s corresponds to 40 um during one 1 ms step.
POS_M, SPEED_MS = 0.001, 0.04
WELD_RAD, WELD_RAD_S = 0.003, 0.08
AXIS_RAD, AXIS_RAD_S = 0.004, 0.08
QUIET_POS_M, QUIET_RAD = 0.0002, 0.0004
QUIET_SPEED_MS, QUIET_RAD_S = 0.005, 0.01
# Tenfold angle/rate separation from allowed quiet drift; 4/2 ms persistence.
MIN_RAD, MIN_RAD_S = 0.004, 0.10
RATE_ERROR_RAD_S, RATE_ERROR_FRACTION = 0.04, 0.03

BASE, L0, L1, L2, L3, L4, DUMMY = (
    "base_link",
    "link_0",
    "link_1",
    "link_2",
    "link_3",
    "link_4",
    "dummy_link",
)
NAMES = (BASE, L0, L1, L2, L3, L4, DUMMY)
ZERO = (0.0, 0.0, 0.0)
REST = dict(
    zip(
        NAMES,
        (
            ZERO,
            ZERO,
            (0.25, 0, 0),
            (0.5, 0, -0.25),
            (0, 0, -0.25),
            (0.25, 0, -0.5),
            (0.5, 0, -0.5),
        ),
        strict=True,
    )
)
LOCAL_COM = {n: ZERO for n in NAMES} | {BASE: (0, 0, 0.035), L4: (1 / 15, 0, -1 / 150)}
DUMMY_INERTIAL = Rotation.from_rotvec([1.57079633, 0, 0])
# parent, child, and joint point in the two *link* frames, not inertial frames.
PAIRS = (
    ("D0", BASE, L0, ZERO, ZERO),
    ("A0", L0, L1, ZERO, (-0.25, 0, 0)),
    ("A", L1, L2, (0.25, 0, 0), (0, 0, 0.25)),
    ("B0", L0, L3, ZERO, (0, 0, 0.25)),
    ("B", L3, L4, (0, 0, -0.25), (-0.25, 0, 0)),
    ("C", L4, DUMMY, (0.25, 0, 0), ZERO),
    ("closure", L2, DUMMY, (0, 0, -0.25), ZERO),
)


class ClosureFailure(ValueError):
    """Retain numeric rejection diagnostics for independent replay."""

    def __init__(self, report):
        self.report = report
        super().__init__("closure: " + ", ".join(report["failures"]))


def _integer(d, key):
    if not isinstance(d, dict) or type(d.get(key)) is not int:
        raise ValueError(f"missing or invalid integer: {key}")
    return d[key]


def _vector(d, key, n):
    v = d.get(key) if isinstance(d, dict) else None
    if (
        not isinstance(v, (list, tuple))
        or len(v) != n
        or not all(type(x) in (float, int) and math.isfinite(x) for x in v)
    ):
        raise ValueError(f"invalid {key} vector")
    return v


def _norm(v):
    return np.linalg.norm(v, axis=1)


def _atan2(y, x):
    # The report is replayed byte for byte. Vector atan2 may choose different
    # last bits for identical inputs; differentiating the angle amplifies that
    # difference. Use the same scalar libm call per sample, never round results.
    return np.fromiter((math.atan2(a, b) for a, b in zip(y, x, strict=True)), float)


def _max(a):
    v = float(np.max(a))
    if not math.isfinite(v):
        raise ValueError("nonfinite derived metric")
    return v


def _run_ns(mask, dt_ns):
    best = run = 0
    for match in mask:
        run = run + dt_ns if match else 0
        best = max(best, run)
    return best


def _decode(rows, topology, positive, dt_ns):
    if type(dt_ns) is not int or dt_ns not in (500_000, 1_000_000):
        raise ValueError("unexpected dt_ns")
    if topology not in ("fixed", "passive") or type(positive) is not bool:
        raise ValueError("invalid case declaration")
    # Integrity/evidence for this scope is the *same* left-open, right-closed interval
    # for every case, in archive order. Never sort or join using a nearest tick.
    # The preceding end state witnesses the first pre-step, but its impulse
    # and duration are not an additional scored step.
    rows = [r for r in rows if START_NS <= _integer(r, "sim_ns") <= END_NS]
    grid = list(range(START_NS, END_NS + 1, dt_ns))
    if [r["sim_ns"] for r in rows] != grid:
        raise ValueError("incomplete or reordered scoring grid")
    it = _integer(rows[0], "step")
    weld = rows[0].get("weld")
    if topology == "passive" and (type(weld) is not int or weld <= 0):
        raise ValueError("missing attached weld")
    samples, touch = [], []
    for k, row in enumerate(rows):
        if _integer(row, "step") != it + k or _integer(row, "dt_ns") != dt_ns or it < 1:
            raise ValueError("bad native iteration")
        if (
            row.get("topology") != topology
            or "weld" not in row
            or (topology == "fixed" and row["weld"] is not None)
            or (
                topology == "passive"
                and (type(row["weld"]) is not int or row["weld"] != weld)
            )
        ):
            raise ValueError("topology or native weld changed")
        if not isinstance(row.get("contacts"), list) or not all(
            isinstance(c, dict) and c for c in row["contacts"]
        ):
            raise ValueError("missing native contact availability")
        if k == 0:
            if row["contacts"]:
                raise ValueError("contact at quiet window boundary")
        else:
            touch.append(bool(row["contacts"]))
        for phase in ("post",) if k == 0 else ("pre", "post"):
            b = row.get(phase)
            if not isinstance(b, dict) or set(b) != set(NAMES):
                raise ValueError("wrong set of seven links")
            samples.append(b)
    if any(touch) != positive:
        raise ValueError("unexpected contact presence")
    first = touch.index(True) if positive else len(touch)
    if positive and (
        first * dt_ns < 8_000_000 or (len(touch) - 1 - first) * dt_ns < 12_000_000
    ):
        raise ValueError("insufficient quiet or post-impact span")
    return samples, first, weld, rows[1:]


def _kin(samples):
    out = {}
    for name in NAMES:
        d = [b[name] for b in samples]
        com, q, v, w = [
            np.asarray([_vector(b, key, n) for b in d], dtype=float)
            for key, n in (("com", 3), ("q", 4), ("v", 3), ("w", 3))
        ]
        if _max(abs(_norm(q) - 1)) > 1e-8:
            raise ValueError("non-unit native inertial quaternion")
        R = Rotation.from_quat(q[:, [1, 2, 3, 0]])
        if name == DUMMY:
            R = R * DUMMY_INERTIAL.inv()
        # Same physical seam; quaternion signs may flip.
        p, n = slice(0, -1, 2), slice(1, None, 2)
        for field in (com, v, w):
            if _max(_norm(field[p] - field[n])) > 1e-8:
                raise ValueError("native pre/post seam")
        if _max((R[p].inv() * R[n]).magnitude()) > 1e-8:
            raise ValueError("native orientation seam")
        out[name] = (com[1:], R[1:], v[1:], w[1:])
    return out


def _point(b, name, local):
    com, R, v, w = b[name]
    arm = R.apply(np.subtract(local, LOCAL_COM[name]))
    return com + arm, v + np.cross(w, arm)


def score_closure(rows, *, topology, positive, dt_ns):
    """Use native poses and twists. Not force, hinge load or source authentication."""
    samples, first, weld, rows = _decode(rows, topology, positive, dt_ns)
    b = _kin(samples)
    failures = []

    def check(label, ok):
        if not ok:
            failures.append(label)

    report = {
        "topology": topology,
        "positive": positive,
        "dt_ns": dt_ns,
        "rows": len(rows),
        "phase_samples": len(samples) - 1,
        "boundary_post_ns": START_NS,
        "weld_id": weld,
        "first_contact_ns": rows[first]["sim_ns"] if positive else None,
        "score_start_open_ns": START_NS,
        "score_end_closed_ns": END_NS,
    }
    metrics, angles, rates = {}, {}, {}
    for key, parent, child, lp, lc in PAIRS:
        p1, v1 = _point(b, parent, lp)
        p2, v2 = _point(b, child, lc)
        R1, R2 = b[parent][1], b[child][1]
        rel = R1.inv() * R2
        wr = R1.inv().apply(b[child][3] - b[parent][3])
        loss_p, loss_v = _max(_norm(p1 - p2)), _max(_norm(v1 - v2))
        stats = {"position_m": loss_p, "point_speed_m_s": loss_v}
        check(key + ":anchor position", loss_p <= POS_M)
        check(key + ":anchor velocity", loss_v <= SPEED_MS)
        if key in ("D0", "closure"):
            # Both are rigid. The C revolute is a separate pair.
            ox, wx = _max(rel.magnitude()), _max(_norm(wr))
            stats.update(angle_rad=ox, relative_rate_rad_s=wx)
            check(key + ":weld orientation", ox <= WELD_RAD)
            check(key + ":weld angular speed", wx <= WELD_RAD_S)
        else:
            # Y twist, independent of world or base attitude. Never assert equal
            # angular velocities across a true revolute degree of freedom.
            axis1 = rel.apply([0, 1, 0])
            tilt = _atan2(_norm(axis1[:, [0, 2]]), axis1[:, 1])
            ox, wx = _max(tilt), _max(_norm(wr[:, [0, 2]]))
            stats.update(axis_angle_rad=ox, off_axis_rate_rad_s=wx)
            check(key + ":hinge axis", ox <= AXIS_RAD)
            check(key + ":off-axis angular speed", wx <= AXIS_RAD_S)
            if key in ("A", "B"):
                quat = rel.as_quat()
                angles[key] = np.unwrap(2 * _atan2(quat[:, 1], quat[:, 3]))
                angles[key] -= 2 * math.pi * round(angles[key][0] / (2 * math.pi))
                rates[key] = wr[:, 1]
        metrics[key] = stats
    report["pair_maxima"] = metrics

    # Test *nominal* relative frames on every link: constant broken assemblies
    # must fail even if they maintain their initial relative transforms.
    qend = 2 * first + 1 if positive and topology == "passive" else len(samples) - 1
    quiet = slice(0, qend)
    o0, v0 = _point(b, BASE, ZERO)
    R0, w0 = b[BASE][1], b[BASE][3]
    quiet_max = np.zeros(4)
    for name in NAMES[1:]:
        o, v = _point(b, name, ZERO)
        d = R0.apply(REST[name])
        quiet_max = np.maximum(
            quiet_max,
            [
                _max(_norm((o - o0 - d)[quiet])),
                _max((R0.inv() * b[name][1])[quiet].magnitude()),
                _max(_norm((v - v0 - np.cross(w0, d))[quiet])),
                _max(_norm((b[name][3] - w0)[quiet])),
            ],
        )
    labels = (
        "displacement_m",
        "rotation_rad",
        "point_speed_m_s",
        "angular_speed_rad_s",
    )
    report["quiet_or_rigid_maxima"] = dict(zip(labels, quiet_max.tolist(), strict=True))
    for k, v, lim in zip(
        labels,
        quiet_max,
        (QUIET_POS_M, QUIET_RAD, QUIET_SPEED_MS, QUIET_RAD_S),
        strict=True,
    ):
        check("quiet/rigid " + k, v <= lim)
    if topology == "passive" and positive:
        post = slice(2 * first + 1, None, 2)
        a = angles["A"][post] - angles["A"][2 * first]
        h = angles["B"][post] - angles["B"][2 * first]
        ra, rh = rates["A"][post], rates["B"][post]
        opposite_motion = np.minimum(abs(a), abs(h))
        opposite_rate = np.minimum(abs(ra), abs(rh))
        # Require coincident opposite, similar excursions and rates for sustained
        # physical time; compare each hinge pose change to its own native speed.
        arun = _run_ns(
            (a * h < 0)
            & (opposite_motion >= MIN_RAD)
            & (abs(a + h) <= 0.25 * opposite_motion),
            dt_ns,
        )
        rrun = _run_ns(
            (ra * rh < 0)
            & (opposite_rate >= MIN_RAD_S)
            & (abs(ra + rh) <= 0.25 * opposite_rate),
            dt_ns,
        )
        check("sustained opposite hinge excursions", arun >= 4_000_000)
        check("sustained opposite hinge rates", rrun >= 2_000_000)
        hinge = {}
        for key, ang, rate in (("A", a, ra), ("B", h, rh)):
            observed = (angles[key][1::2] - angles[key][::2]) / (dt_ns * 1e-9)
            reported = rates[key][1::2]
            err = abs(observed - reported)
            check(
                key + ":pose-rate disagreement",
                np.all(err <= RATE_ERROR_RAD_S + RATE_ERROR_FRACTION * abs(reported)),
            )
            hinge[key] = {
                "min_excursion_rad": float(np.min(ang)),
                "max_excursion_rad": float(np.max(ang)),
                "min_rate_rad_s": float(np.min(rate)),
                "max_rate_rad_s": float(np.max(rate)),
                "max_pose_rate_error_rad_s": _max(err),
            }
        report.update(
            hinges=hinge, opposite_excursion_run_ns=arun, opposite_rate_run_ns=rrun
        )
    report["accepted"] = not failures
    report["failures"] = failures
    if failures:
        raise ClosureFailure(report)
    return report
