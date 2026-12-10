"""Score one registered synthetic free cylinder / horizontal finite box experiment.

A bracket is between *reported physics steps*, not a continuous impact time.
Gazebo transport publishes only nonempty contact messages. An empty native
ContactSensorData row is evidence of no registered pair on that specific step
only with the same-backend positive controls. Two related Gazebo streams are
a delivery cross-check, not independent measurements of the physical world.
"""

import math

END_NS = 120_000_000
DT = (500_000, 1_000_000)
WIDTH = (0.02, 0.08)
CAMBER = 10.0
G = 9.81
HEIGHT = 0.17
RADIUS = 0.12
GEOMETRY_ATOL = 1e-8
POSE_ATOL = 1e-8
AIR_Z_ATOL = 0.002
AIR_VZ_ATOL = 0.025
AIR_AXIS_ATOL = 0.002
CROSSING_DEPTH_M = 0.012
ONSET_ABS_GAP_MAX_M = 0.005
POST_ONSET_MAX_PENETRATION_M = 0.008


def _need(valid, msg):
    if not valid:
        raise ValueError(msg)


def _int(x, name, low=0):
    _need(type(x) is int and low <= x <= 2**63 - 1, f"invalid {name}")
    return x


def _real(x, name):
    _need(type(x) in (float, int), f"invalid {name}")
    try:
        ok = math.isfinite(x)
    except OverflowError:
        ok = False
    _need(ok, f"nonfinite {name}")
    return x


def _row(row, keys):
    _need(isinstance(row, dict) and all(k in row for k in keys), "invalid record")
    return row


def _list(x):
    _need(isinstance(x, list), "expected record list")
    return x


def _pairs(row, ids, *, stock=False):
    p = _list(row["pairs"])
    if not p:
        _need(not stock, "stock packet has no contact")
        return 0
    _need(len(p) == 1, "unexpected/duplicate collision pairs")
    vs = _list(p[0])
    _need(len(vs) == (4 if stock else 3), "malformed pair")
    _need(
        tuple(_int(i, "collision ID", 1) for i in vs[:2]) == ids,
        "wrong watched collision pair",
    )
    if stock:
        _need(_int(vs[3], "nested stamp") == row["ns"], "wrong nested stamp")
    return _int(vs[2], "contact position count", 1)


def _gap(z, axis_z, width, radius):
    _need(abs(axis_z) <= 1 + 1e-12, "invalid unit axle projection")
    u = min(abs(axis_z), 1)
    return z - radius * math.sqrt((1 - u) * (1 + u)) - width / 2 * u


def score_case(ecm, contacts, poses, *, dt_ns, width_m, camber_deg, negative):
    """Validate ordered raw streams from one isolated world; never infer a lost step."""
    _need(_int(dt_ns, "fixture dt", 1) in DT, "unregistered dt")
    _need(_real(width_m, "fixture width") in WIDTH, "unregistered width")
    _need(_real(camber_deg, "fixture angle") == CAMBER, "unregistered angle")
    _need(
        type(negative) is bool and (not negative or width_m == WIDTH[1]),
        "unregistered control",
    )
    axis0 = math.sin(math.radians(camber_deg))
    ideal_ns = 1e9 * math.sqrt(2 * _gap(HEIGHT, axis0, width_m, RADIUS) / G)
    ticks = range(dt_ns, END_NS + 1, dt_ns)
    _need(len(_list(ecm)) == len(ticks), "incomplete ECM grid")
    sample = {}
    identities = None
    first = None
    max_z_err = max_v_err = max_axis_err = 0.0
    for iteration, (row, ns) in enumerate(zip(ecm, ticks, strict=True), 1):
        _row(
            row,
            (
                "ns",
                "dt_ns",
                "iteration",
                "wheel_id",
                "ground_id",
                "wheel_model_id",
                "component_present",
                "pairs",
                "z_m",
                "vz_m_s",
                "axis_z",
                "radius_m",
                "width_m",
                "ground_top_z_m",
                "gz_sim_build",
                "x_m",
                "y_m",
                "ground_x_m",
                "ground_y_m",
                "ground_size_x_m",
                "ground_size_y_m",
                "gravity_z_m_s2",
            ),
        )
        _need(row["gz_sim_build"] == "8.15.0", "unexpected Gazebo build")
        _need(
            _int(row["ns"], "ECM stamp") == ns
            and _int(row["iteration"], "iteration", 1) == iteration
            and _int(row["dt_ns"], "dt", 1) == dt_ns,
            "ECM gap, duplicate, rewind or step mismatch",
        )
        ids = tuple(
            _int(row[k], k, 1) for k in ("wheel_id", "ground_id", "wheel_model_id")
        )
        _need(len(set(ids)) == 3, "collision or model identity alias")
        identities = identities or ids
        _need(identities == ids, "world entities changed")
        _need(row["component_present"] is True, "missing watched sensor data")
        npts = _pairs(row, ids[:2])
        z, vz, u, r, w, floor = (
            _real(row[k], k)
            for k in (
                "z_m",
                "vz_m_s",
                "axis_z",
                "radius_m",
                "width_m",
                "ground_top_z_m",
            )
        )
        _need(
            abs(r - RADIUS) <= GEOMETRY_ATOL
            and abs(w - width_m) <= GEOMETRY_ATOL
            and abs(floor) <= GEOMETRY_ATOL,
            "fixture geometry mismatch",
        )
        x, y, gx, gy, sx, sy, gravity = (
            _real(row[k], k)
            for k in (
                "x_m",
                "y_m",
                "ground_x_m",
                "ground_y_m",
                "ground_size_x_m",
                "ground_size_y_m",
                "gravity_z_m_s2",
            )
        )
        _need(
            abs(sx - 2) <= GEOMETRY_ATOL
            and abs(sy - 2) <= GEOMETRY_ATOL
            and abs(gy) <= GEOMETRY_ATOL
            and abs(gx - (3 if negative else 0)) <= GEOMETRY_ATOL
            and abs(gravity + G) <= GEOMETRY_ATOL,
            "wrong box placement, extents or gravity",
        )
        bound = math.hypot(r, w / 2)
        if negative:
            lateral_margin = abs(x - gx) - sx / 2 - bound
        else:
            lateral_margin = min(sx / 2 - abs(x - gx), sy / 2 - abs(y - gy)) - bound
        _need(
            math.isfinite(lateral_margin) and lateral_margin > 0,
            "fixture overlap/nonoverlap is not established",
        )
        gap = _gap(z - floor, u, w, r)
        _need(math.isfinite(gap), "unrepresentable gap")
        if npts and first is None:
            first = ns
        if first is None:
            t = ns * 1e-9
            max_z_err = max(max_z_err, abs(z - (HEIGHT - G * t * t / 2)))
            max_v_err = max(max_v_err, abs(vz + G * t))
            max_axis_err = max(max_axis_err, abs(u - axis0))
            _need(
                max_z_err <= AIR_Z_ATOL
                and max_v_err <= AIR_VZ_ATOL
                and max_axis_err <= AIR_AXIS_ATOL
                and abs(x) <= AIR_Z_ATOL
                and abs(y) <= AIR_Z_ATOL,
                "incorrect airborne trajectory, approach velocity or tilt",
            )
        sample[ns] = {
            "ns": ns,
            "z_m": z,
            "vz_m_s": vz,
            "reference_gap_m": gap,
            "native_pair_points": npts,
            "lateral_margin_m": lateral_margin,
        }

    # Preserve input order; a later arrival is not evidence about earlier ticks.
    by_stock = {}
    last = -1
    for pkt in _list(contacts):
        _row(pkt, ("ns", "pairs"))
        ns = _int(pkt["ns"], "stock stamp", 1)
        _need(ns in sample and ns > last, "stock off-grid/duplicate/rewind")
        npts = _pairs(pkt, identities[:2], stock=True)
        _need(npts == sample[ns]["native_pair_points"], "stock/ECM pair mismatch")
        by_stock[ns] = npts
        last = ns

    # Exact stock model pose samples (the observer resolves the model frame).
    # A single stamped zero pose may precede the advancing rows. No forward
    # fill, subsampling or nearest-neighbor joins.
    poses = _list(poses)
    if len(poses) == len(ticks) + 1:
        z0 = _row(poses[0], ("ns", "z_m"))
        _need(
            _int(z0["ns"], "initial pose stamp") == 0
            and abs(_real(z0["z_m"], "initial height") - HEIGHT) <= POSE_ATOL,
            "bad initial pose",
        )
        poses = poses[1:]
    _need(len(poses) == len(ticks), "incomplete model pose grid")
    max_pose_err = 0.0
    for pose, ns in zip(poses, ticks, strict=True):
        _row(pose, ("ns", "z_m"))
        _need(_int(pose["ns"], "pose stamp") == ns, "pose off-grid/duplicate/rewind")
        z = _real(pose["z_m"], "pose z")
        max_pose_err = max(max_pose_err, abs(z - sample[ns]["z_m"]))
        _need(max_pose_err <= POSE_ATOL, "pose/ECM world height mismatch")
        sample[ns]["stock_pose_z_m"] = z

    _need(sample[dt_ns]["reference_gap_m"] > 0, "not initially separated")
    endgap = sample[END_NS]["reference_gap_m"]
    departure = None
    if negative:
        _need(first is None and not by_stock, "negative emitted a contact")
        _need(endgap <= -CROSSING_DEPTH_M, "negative did not cross reference plane")
        bracket = None
        indices = (dt_ns, 80_000_000, END_NS)
    else:
        _need(first is not None and first > dt_ns, "no adjacent empty/positive bracket")
        last_empty = first - dt_ns
        _need(sample[last_empty]["native_pair_points"] == 0, "no empty predecessor")
        _need(next(iter(by_stock), None) == first, "first stock/ECM positive mismatch")
        _need(
            abs(first - ideal_ns) <= 3 * dt_ns + 500_000,
            "event outside preregistered geometric consistency band",
        )
        _need(
            max(abs(sample[s]["reference_gap_m"]) for s in (last_empty, first))
            <= ONSET_ABS_GAP_MAX_M,
            "native bracket far from reference surface",
        )
        _need(
            min(row["reference_gap_m"] for row in sample.values() if row["ns"] >= first)
            >= -POST_ONSET_MAX_PENETRATION_M,
            "wheel continued through the supporting floor",
        )
        departure = max(
            s["vz_m_s"] + G * s["ns"] * 1e-9
            for s in sample.values()
            if s["ns"] >= first
        )
        _need(departure > 0.20, "no post-onset velocity response relative to free fall")
        bracket = [last_empty, first]
        indices = (dt_ns, 80_000_000, last_empty, first, END_NS)
    native_positive_ticks = sum(s["native_pair_points"] > 0 for s in sample.values())
    return {
        "accepted": True,
        "dt_ns": dt_ns,
        "width_m": width_m,
        "camber_deg": camber_deg,
        "negative": negative,
        "ecm_ticks": len(ticks),
        "pose_ticks": len(poses),
        "native_positive_ticks": native_positive_ticks,
        "stock_positive_packets": len(by_stock),
        # Only the first stock packet is required to coincide with onset. A
        # missing later positive packet does not invalidate its native tick.
        "native_positive_ticks_without_stock_packet": native_positive_ticks
        - len(by_stock),
        "wheel_id": identities[0],
        "ground_id": identities[1],
        "wheel_model_id": identities[2],
        "first_pair_bracket_ns": bracket,
        "first_stock_ns": next(iter(by_stock), None),
        "analytic_intersection_ns": ideal_ns,
        "maximum_precontact_z_error_m": max_z_err,
        "maximum_precontact_vz_error_m_s": max_v_err,
        "maximum_precontact_axis_z_error": max_axis_err,
        "maximum_pose_ecm_z_error_m": max_pose_err,
        "maximum_post_onset_vz_minus_freefall_m_s": departure,
        "minimum_reference_gap_m": min(x["reference_gap_m"] for x in sample.values()),
        "final_reference_gap_m": endgap,
        "witness_rows": [sample[i] for i in sorted(set(indices))],
    }


def score_suite(cases):
    """Cross-case logic for *freshly validated* score_case results, not an archive reader."""
    expected = {(d, w, False) for d in DT for w in WIDTH}
    expected.update((d, WIDTH[1], True) for d in DT)
    observed = {}
    for case in _list(cases):
        _row(
            case,
            (
                "dt_ns",
                "width_m",
                "negative",
                "camber_deg",
                "accepted",
                "first_pair_bracket_ns",
                "first_stock_ns",
                "ecm_ticks",
                "pose_ticks",
                "native_positive_ticks",
                "stock_positive_packets",
                "native_positive_ticks_without_stock_packet",
            ),
        )
        dt = _int(case["dt_ns"], "summary dt", 1)
        width = _real(case["width_m"], "summary width")
        negative = case["negative"]
        _need(
            case["accepted"] is True
            and type(negative) is bool
            and _real(case["camber_deg"], "summary camber") == CAMBER,
            "rejected or mislabeled case",
        )
        key = (dt, width, negative)
        _need(key in expected and key not in observed, "unknown/repeated suite case")
        total = END_NS // dt
        counts = tuple(
            _int(case[k], k)
            for k in (
                "ecm_ticks",
                "pose_ticks",
                "native_positive_ticks",
                "stock_positive_packets",
                "native_positive_ticks_without_stock_packet",
            )
        )
        ne, np, native, stock, undelivered = counts
        _need(
            ne == np == total
            and stock <= native <= total
            and native - stock == undelivered,
            "inconsistent cross-case coverage",
        )
        bracket = case["first_pair_bracket_ns"]
        stamp = case["first_stock_ns"]
        if negative:
            _need(
                bracket is None and stamp is None and native == 0,
                "negative summary contains contact",
            )
        else:
            b = _list(bracket)
            _need(len(b) == 2, "invalid cross-case bracket shape")
            lo, hi = (_int(t, "bracket stamp", dt) for t in b)
            _need(
                lo % dt == 0 and hi - lo == dt and hi <= END_NS,
                "invalid cross-case adjacent-tick bracket",
            )
            _need(
                _int(stamp, "first stock stamp", 1) == hi
                and stock > 0
                and native <= (END_NS - hi) // dt + 1,
                "inconsistent cross-case first contact",
            )
        observed[key] = case
    _need(observed.keys() == expected, "incomplete positive/control matrix")
    outcomes = []
    for d in DT:
        wide = observed[(d, WIDTH[1], False)]["first_pair_bracket_ns"]
        narrow = observed[(d, WIDTH[0], False)]["first_pair_bracket_ns"]
        _need(wide[1] < narrow[0], "native event brackets not strictly separated")
        outcomes.append(
            {
                "dt_ns": d,
                "wide_bracket_ns": wide,
                "narrow_bracket_ns": narrow,
                "minimum_separation_ns": narrow[0] - wide[1],
                "maximum_separation_ns": narrow[1] - wide[0],
            }
        )
    refinements = []
    for width in WIDTH:
        fine = observed[(DT[0], width, False)]["first_pair_bracket_ns"]
        coarse = observed[(DT[1], width, False)]["first_pair_bracket_ns"]
        mid_delta = (sum(coarse) - sum(fine)) / 2
        _need(abs(mid_delta) <= 2_500_000, "unresolved timestep refinement")
        refinements.append(
            {
                "width_m": width,
                "coarse_bracket_ns": coarse,
                "fine_bracket_ns": fine,
                "coarse_minus_fine_midpoint_ns": mid_delta,
            }
        )
    return {
        "accepted": True,
        "matrix_size": len(observed),
        "timestep_refinement": refinements,
        "native_bracket_order": outcomes,
        "scope": "Synthetic native reported contact steps only, not continuous physical impact time, forces or hardware.",
    }
