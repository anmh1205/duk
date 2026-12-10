"""A discrete impulse balance for the public passive/rigid seven-body drop.

All measured kinematics come from the native pre/post phases. A *single* tire
contact component supplies both the force and its world point. The fixed
inertial origin is not attached to the robot. DART 6.13.2 World.cpp:156-192
solves impulses before integrating positions. Use old C for the moment arm,
not the post-integration C. No differentiation of poses or force rescaling.

gz-sim 8.15.0 Physics.cc:4030-4071 serializes the engine's raw world point,
normal and force, not a torque. Watched collision1 is *not* DART shape1. The
normal of the verified interior top face orients the whole force vector.
One reference case chooses the remaining single global polarity. Never fit a
sign per held-out case or assume zero tangential force / zero measured torque.
Only a point-contact model without a separately applied couple is in scope.
"""

from math import cos, dist, fsum, hypot, isfinite, sin

LINKS = ("base_link", "link_0", "link_1", "link_2", "link_3", "link_4", "dummy_link")
START_NS = 80_000_000
END_NS = 160_000_000
HZ_NS = (500_000, 1_000_000)
GRAVITY = (0.0, 0.0, -9.81)
ZERO = (0.0, 0.0, 0.0)
# Frozen before native positives. The discrimination targets are an appreciable
# fraction of an N*s at the 0.57 m nominal lever, NOT a DART convergence law
# or a physical force accuracy. Prefix limits prevent cancellation over time.
STEP_P, PREFIX_P, MIN_P = 0.045, 0.12, 0.60  # N*s
STEP_H, PREFIX_H, MIN_H = 0.030, 0.080, 0.30  # N*m*s
Q_TOL = 2e-9
JOIN_TOL = 3e-9
MASS_TOL = 2e-10
FLOOR_XY = (0.65, 0.0)
HALF_WIDTH = 1.0
# Checked independently against the public fixture SDF: cylinder local +Z
# rotated -pi/2 about link_4 X, so the axle is +Y in that link.
TIRE_CENTER_LINK4 = (0.40, 0.0, -0.04)
TIRE_RADIUS = 0.12
TIRE_HALF_WIDTH = 0.02
SHALLOW_DEPTH = 0.01
POINT_TOL = 1e-5  # m; numerical geometry allowance, not measured accuracy


def _require(test, message):
    if not test:
        raise ValueError(message)


def _num(x, what):
    _require(type(x) in (int, float), "invalid " + what)
    try:
        ok = isfinite(x)
    except OverflowError:
        ok = False
    _require(ok, "nonfinite " + what)
    return x


def _vec(x, what, n=3):
    _require(type(x) in (tuple, list) and len(x) == n, "invalid vector " + what)
    return tuple(_num(a, what) for a in x)


def _fields(obj, *keys):
    _require(
        isinstance(obj, dict) and obj.keys() >= set(keys), "missing " + "/".join(keys)
    )
    return obj


def _vsum(vs):
    return tuple(fsum(col) for col in zip(*vs, strict=True))


def _add(a, b):
    return tuple(x + y for x, y in zip(a, b, strict=True))


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def _mul(x, a):
    return tuple(x * k for k in a)


def _dot(a, b):
    return fsum(x * y for x, y in zip(a, b, strict=True))


def _cross(a, b):
    x, y, z = a
    u, v, w = b
    return (y * w - z * v, z * u - x * w, x * v - y * u)


def _quat(a, what):
    q = _vec(a, what, 4)
    _require(abs(hypot(*q) - 1) <= Q_TOL, "non-unit quaternion " + what)
    return q


def _qdist(a, b):
    return min(dist(a, b), dist(a, _mul(-1, b)))


def _rpy_q(rpy):
    (cr, cp, cy), (sr, sp, sy) = ([op(v / 2.0) for v in rpy] for op in (cos, sin))
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def _rot(q, v):
    # q v q* for unit quaternions; all raw quaternions were checked.
    arm = _mul(2, _cross(q[1:], v))
    return _add(v, _add(_mul(q[0], arm), _cross(q[1:], arm)))


def _ledger(links):
    _require(
        type(links) is dict and set(links) == set(LINKS),
        "seven fixture inertials required",
    )
    result = {}
    for name in LINKS:
        x = _fields(links[name], "mass", "inertia", "inertial_pose")
        m = _num(x["mass"], "fixture mass")
        xx, xy, xz, yy, yz, zz = _vec(x["inertia"], "fixture tensor", 6)
        _require(
            m > 0
            and xx > 0
            and xx * yy > xy**2
            and xx * (yy * zz - yz * yz)
            - xy * (xy * zz - xz * yz)
            + xz * (xy * yz - xz * yy)
            > 0,
            "nonpositive fixture mass/tensor",
        )
        pose = _vec(x["inertial_pose"], "fixture inertial pose", 6)
        result[name] = (
            m,
            ((xx, xy, xz), (xy, yy, yz), (xz, yz, zz)),
            (xx, yy, zz, xy, xz, yz),
            pose[:3],
            _rpy_q(pose[3:]),
        )
    _require(
        abs(fsum(x[0] for x in result.values()) - 15.3) <= MASS_TOL, "wrong moving mass"
    )
    return result


def _verify_native_properties(row, bodies):
    nat = row["inertials"]
    _require(
        isinstance(nat, dict) and nat.keys() == bodies.keys(),
        "native inertial identities",
    )
    _require(dist(_vec(row["gravity"], "gravity"), GRAVITY) <= 1e-10, "native gravity")
    for name, (m, _, native_order, com, q) in bodies.items():
        x = _fields(nat[name], "mass", "I", "com", "q")
        _require(
            abs(_num(x["mass"], "native mass") - m) <= MASS_TOL
            and dist(_vec(x["I"], "native tensor", 6), native_order) <= MASS_TOL
            and dist(_vec(x["com"], "local com"), com) <= MASS_TOL
            and _qdist(_quat(x["q"], "local inertial"), q) <= Q_TOL,
            "native mass/tensor/COM mismatch: " + name,
        )


def _phase(phase, bodies, origin):
    _require(
        isinstance(phase, dict) and phase.keys() == bodies.keys(),
        "native seven-link phase",
    )
    sample, spin, mom, centres, origins = {}, [], [], [], []
    for name, (m, inertia, *_) in bodies.items():
        rec = _fields(phase[name], "com", "q", "v", "w")
        r, v, w = (_vec(rec[k], name + "." + k) for k in ("com", "v", "w"))
        q = _quat(rec["q"], name)
        sample[name] = (r, v, w, q)
        p = _mul(m, v)
        body_w = _rot((q[0], -q[1], -q[2], -q[3]), w)
        spin.append(_rot(q, tuple(_dot(axis, body_w) for axis in inertia)))
        mom.append(p)
        centres.append(_mul(m, _sub(r, origin)))
        origins.append(r)
    mass = fsum(b[0] for b in bodies.values())
    c = _add(origin, _mul(1.0 / mass, _vsum(centres)))
    total_spin = _vsum(spin)

    # Independently sum H_C and H_O. Do not substitute H_O - (C-origin)xP as H_C.
    def momentum_at(ref):
        return _vsum(
            [total_spin]
            + [_cross(_sub(r, ref), p) for r, p in zip(origins, mom, strict=True)]
        )

    return sample, {
        "c": c,
        "p": _vsum(mom),
        "ho": momentum_at(origin),
        "hc": momentum_at(c),
    }


def _join(prev, curr):
    for name in LINKS:
        a, b = prev[name], curr[name]
        _require(
            all(dist(x, y) <= JOIN_TOL for x, y in zip(a[:3], b[:3], strict=True))
            and _qdist(a[3], b[3]) <= JOIN_TOL,
            "previous post != same-time pre: " + name,
        )


def _conjugate(q):
    return (q[0], -q[1], -q[2], -q[3])


def _on_tire(p, link_state, body, depth):
    # Native world inertial COM pose → local inertial axes → link axes.
    # floor-only checks + net impulse do not identify *individual* contact
    # points: symmetric bogus points can preserve both linear/angular sums.
    world_com, _, _, q_world_inertial = link_state
    _, _, _, local_com, q_link_inertial = body
    r_inertial = _rot(_conjugate(q_world_inertial), _sub(p, world_com))
    r_link = _add(local_com, _rot(q_link_inertial, r_inertial))
    x, y, z = _sub(r_link, TIRE_CENTER_LINK4)
    axial = abs(y)
    radius = hypot(x, z)
    # Closed finite cylinder surface, not an infinite disk/axle. Account for
    # point location within the actual measured contact penetration. The
    # 1e-5 m numerical allowance is not a calibrated contact position accuracy.
    tol = depth + POINT_TOL
    _require(
        axial <= TIRE_HALF_WIDTH + tol
        and radius <= TIRE_RADIUS + tol
        and min(abs(axial - TIRE_HALF_WIDTH), abs(radius - TIRE_RADIUS)) <= tol,
        "point not on finite moving tire at pre-solve pose",
    )


def _points(raw, pos, wheel, floor, floor_xyz, link_state, body):
    _require(type(raw) is list, "an explicit native contact manifold is required")
    if not pos:
        _require(not raw, "offset run has observed contacts")
    seen, out = set(), []
    for item in raw:
        _fields(item, "body1", "body2", "p", "n", "f1", "f2", "tau1", "depth")
        _require(
            item["body1"] == wheel and item["body2"] == floor,
            "not the single watched collision pair",
        )
        _require(
            item["tau1"] is None,
            "unexpected explicit torque in point-force-only fixture",
        )
        p, n, f, f2 = (_vec(item[k], k) for k in ("p", "n", "f1", "f2"))
        _require(p not in seen, "ambiguous duplicated contact point")
        seen.add(p)
        _require(
            dist(f, _mul(-1, f2)) <= 1e-8, "reported opposite body forces disagree"
        )
        _require(
            abs(hypot(*n) - 1) <= 1e-6 and hypot(*n[:2]) <= 1e-4,
            "ambiguous floor top normal",
        )
        depth = _num(item["depth"], "contact depth")
        _require(
            0 <= depth <= SHALLOW_DEPTH
            # The native point may be on either participant or between them.
            # The fixed upper depth bound alone cannot certify the point is
            # on the floor: the *measured* overlap bounds its discrepancy.
            and abs(p[2] - floor_xyz[2]) <= depth + POINT_TOL
            and all(abs(p[k] - floor_xyz[k]) < HALF_WIDTH - 0.01 for k in (0, 1)),
            "not an interior shallow top-face contact",
        )
        _on_tire(p, link_state, body, depth)
        direction = 1 if n[2] > 0 else -1
        out.append((p, _mul(direction, f), direction))
    return out


def _tracks(
    rows, bodies, dt_ns, positive, wheel_collision, floor_collision, origin, floor_xyz
):
    _require(type(dt_ns) is int and dt_ns in HZ_NS, "unknown native tick")
    _require(
        type(positive) is bool and type(rows) is list and len(rows) > 1, "invalid case"
    )
    _require(
        type(wheel_collision) is str
        and type(floor_collision) is str
        and wheel_collision
        and floor_collision
        and wheel_collision != floor_collision,
        "invalid collision names",
    )
    prev_ns = prev_step = prev_post = None
    steps = []
    saw_start = False
    for row in rows:
        _fields(
            row,
            "step",
            "sim_ns",
            "dt_ns",
            "gravity",
            "inertials",
            "pre",
            "post",
            "contacts",
        )
        ns, dt, step = (row[k] for k in ("sim_ns", "dt_ns", "step"))
        _require(
            all(type(x) is int for x in (ns, dt, step))
            and ns > 0
            and ns % dt_ns == 0
            and step >= 1
            and dt == dt_ns
            and (prev_ns is None or (ns == prev_ns + dt and step == prev_step + 1)),
            "missing, duplicated, reordered or mismatched native phase tick",
        )
        _verify_native_properties(row, bodies)
        first, pre = _phase(row["pre"], bodies, origin)
        last, post = _phase(row["post"], bodies, origin)
        if ns <= START_NS:
            _require(row["contacts"] == [], "pre-window contact interval not quiet")
        pts = _points(
            row["contacts"],
            positive,
            wheel_collision,
            floor_collision,
            floor_xyz,
            first["link_4"],
            bodies["link_4"],
        )
        if ns >= START_NS + dt_ns:
            _require(
                prev_post is not None,
                "no previous native post for pre-phase continuity",
            )
            _join(prev_post, first)
        if ns == START_NS:
            saw_start = True
        if START_NS < ns <= END_NS:
            steps.append((ns, pre, post, pts))
        prev_ns, prev_step, prev_post = ns, step, last
    _require(
        saw_start and len(steps) == (END_NS - START_NS) // dt_ns,
        "incomplete registered scoring window",
    )
    return steps


def _recenter(ho_delta, delta_p, c0, c1, p1, origin):
    """Exact finite-step change of reference, not a continuous-time shortcut."""
    return _sub(
        _sub(ho_delta, _cross(_sub(c0, origin), delta_p)), _cross(_sub(c1, c0), p1)
    )


def score_case(
    rows,
    *,
    links,
    wheel_collision,
    floor_collision,
    dt_ns,
    positive,
    force_sign,
    origin=ZERO,
    floor_top_xyz=(*FLOOR_XY, 0.0),
):
    """Raise ValueError on any inconsistency. Vector signs refer to the moving assembly."""
    _require(
        type(force_sign) is int and force_sign in (-1, 1), "invalid global calibration"
    )
    origin = _vec(origin, "fixed reference")
    floor = _vec(floor_top_xyz, "floor top")
    bodies = _ledger(links)
    steps = _tracks(
        rows, bodies, dt_ns, positive, wheel_collision, floor_collision, origin, floor
    )
    seconds = dt_ns * 1e-9
    mgdt = _mul(fsum(b[0] for b in bodies.values()) * seconds, GRAVITY)
    initial = steps[0][1]
    total_j = total_k = total_jc = total_kc = ZERO
    peak_step = [0.0, 0.0, 0.0]
    peak_prefix = [0.0, 0.0, 0.0]
    phase_diagnostic = 0.0
    peak_signal_measured = peak_signal_contact = 0.0
    n_point, polarities = 0, set()
    peak_paired_signal = 0.0
    ledger = []
    cum_observed = ZERO
    for ns, a, b, pts in steps:
        js = [(p, _mul(force_sign * seconds, f)) for p, f, _ in pts]
        for (_, j), (_, _, direction) in zip(js, pts, strict=True):
            _require(j[2] >= -1e-9, "downward calibrated normal impulse")
            polarities.add(direction)
        n_point += len(js)
        jc = _vsum([ZERO] + [j for _, j in js])
        kc = _vsum([ZERO] + [_cross(_sub(p, a["c"]), j) for p, j in js])
        kj = _vsum(
            [_cross(_sub(a["c"], origin), mgdt)]
            + [_cross(_sub(p, origin), j) for p, j in js]
        )
        jtot = _add(jc, mgdt)
        d_p = _sub(b["p"], a["p"])
        d_ho = _sub(b["ho"], a["ho"])
        d_hc = _sub(b["hc"], a["hc"])
        correction = _cross(_sub(b["c"], a["c"]), b["p"])
        phase_diagnostic = max(
            phase_diagnostic, hypot(*_cross(_sub(b["c"], a["c"]), jc))
        )
        _require(
            dist(d_hc, _recenter(d_ho, d_p, a["c"], b["c"], b["p"], origin)) <= 1e-8,
            "inconsistent intrinsic momentum/recentering identity",
        )
        r = (_sub(d_p, jtot), _sub(d_ho, kj), _sub(d_hc, _sub(kc, correction)))
        total_j = _add(total_j, jtot)
        total_k = _add(total_k, kj)
        total_jc = _add(total_jc, jc)
        total_kc = _add(total_kc, kc)
        # Separate endpoint reconstruction. A moving-center moment does not
        # telescope without recentering; per-step corrections are not all zero.
        expected_hc = _recenter(total_k, total_j, initial["c"], b["c"], b["p"], origin)
        ends = (
            _sub(_sub(b["p"], initial["p"]), total_j),
            _sub(_sub(b["ho"], initial["ho"]), total_k),
            _sub(_sub(b["hc"], initial["hc"]), expected_hc),
        )
        for k in range(3):
            peak_step[k] = max(peak_step[k], hypot(*r[k]))
            peak_prefix[k] = max(peak_prefix[k], hypot(*ends[k]))
        observed_c = _add(d_hc, correction)
        cum_observed = _add(cum_observed, observed_c)
        peak_signal_measured = max(peak_signal_measured, hypot(*cum_observed))
        peak_signal_contact = max(peak_signal_contact, hypot(*total_kc))
        peak_paired_signal = max(
            peak_paired_signal, min(hypot(*cum_observed), hypot(*total_kc))
        )
        ledger.append(
            {
                "ns": ns,
                "points": len(js),
                "contact_impulse": jc,
                "contact_moment_pre_com": kc,
                "moving_center_transport": correction,
                "linear_residual": r[0],
                "fixed_angular_residual": r[1],
                "center_angular_residual": r[2],
            }
        )
    p_ref = _sub(_sub(steps[-1][2]["p"], initial["p"]), _mul(len(steps), mgdt))
    limits_step = (STEP_P, STEP_H, STEP_H)
    limits_prefix = (PREFIX_P, PREFIX_H, PREFIX_H)
    _require(
        all(a <= b for a, b in zip(peak_step, limits_step, strict=True)),
        f"step residual P/H_O/H_C: {peak_step}",
    )
    _require(
        all(a <= b for a, b in zip(peak_prefix, limits_prefix, strict=True)),
        f"prefix/end residual P/H_O/H_C: {peak_prefix}",
    )
    if positive:
        _require(
            n_point and min(p_ref[2], total_jc[2]) >= MIN_P,
            "insufficient independently resolved upward impulse",
        )
        _require(
            peak_paired_signal >= MIN_H,
            "insufficient resolved center moment",
        )
    return {
        "accepted": True,
        "window_ns": [START_NS, END_NS],
        "scored_steps": len(steps),
        "native_contact_points": n_point,
        "global_normal_force_sign": force_sign,
        "observed_raw_normal_z_signs": sorted(polarities),
        "contact_impulse_n_s": total_jc,
        "momentum_minus_gravity_n_s": p_ref,
        "sum_contact_moment_pre_com_n_m_s": total_kc,
        "max_prefix_contact_angular_signal_n_m_s": peak_signal_contact,
        "max_prefix_kinematic_angular_signal_n_m_s": peak_signal_measured,
        "max_simultaneous_angular_signal_n_m_s": peak_paired_signal,
        "final_residual_P_HO_HC": ends,
        "max_step_residual_P_HO_HC": peak_step,
        "max_prefix_residual_P_HO_HC": peak_prefix,
        "max_step_post_instead_of_pre_lever_difference_n_m_s": phase_diagnostic,
        "ledger": ledger,
    }


def calibrate(rows, *, links, wheel_collision, floor_collision, dt_ns):
    """Only on the predesignated fixed/near/1 ms/floor-first trial, once per suite."""
    _require(dt_ns == 1_000_000, "wrong calibration rate")
    passing = []
    errors = []
    for sign in (-1, 1):
        try:
            score_case(
                rows,
                links=links,
                wheel_collision=wheel_collision,
                floor_collision=floor_collision,
                dt_ns=dt_ns,
                positive=True,
                force_sign=sign,
            )
        except ValueError as exc:
            errors.append(str(exc))
        else:
            passing.append(sign)
    _require(len(passing) == 1, f"no unique global calibration: {errors}")
    return passing[0]
