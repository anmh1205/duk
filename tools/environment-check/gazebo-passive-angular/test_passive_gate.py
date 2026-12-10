"""Manufactured seven-body readouts and explicit mutations, not Gazebo traces."""

import unittest
from copy import deepcopy
from math import cos, sin

import passive_gate as g

WHEEL = "closed_loop_demo_model::link_4::tire"
FLOOR = "ground::body::floor"
# Positive anisotropic tensor with nonzero, unequal off-diagonals.
COM = (0.01, 0.0, -0.02)
INERTIA = (0.2, 0.007, 0.018, 0.3, -0.02, 0.4)
MASSES = (10, 1, 1, 1, 1, 1.2, 0.1)
LINKS = {
    name: {"mass": m, "inertia": INERTIA, "inertial_pose": (*COM, 0.0, 0.0, 0.0)}
    for name, m in zip(g.LINKS, MASSES, strict=True)
}
KW = dict(links=LINKS, wheel_collision=WHEEL, floor_collision=FLOOR)
EYE_Q = [1.0, 0.0, 0.0, 0.0]


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def plus(a, b):
    return [x + y for x, y in zip(a, b, strict=True)]


def scaled(s, a):
    return [s * x for x in a]


def solve3(A, b):
    # Independent small linear solve; generate rates for prescribed spin.
    a = [list(row) + [x] for row, x in zip(A, b, strict=True)]
    for j in range(3):
        scale = a[j][j]
        a[j] = [v / scale for v in a[j]]
        for i in range(3):
            if i != j:
                a[i] = plus(a[i], scaled(-a[i][j], a[j]))
    return [row[-1] for row in a]


def fixture(
    positive=True,
    dt_ns=1_000_000,
    raw_order=1,
    raw_polarity=1,
    translation=(0.0, 0.0, 0.0),
):
    dt = dt_ns / 1e9
    centre = plus([0.2, 0.0, 0.7], translation)
    # Non-collinear velocity and impulse exercise moving reference transport.
    v = [0.83, -0.56, -0.80]
    spin = [0.0, 0.0, 0.0]
    ref = plus([0.65, 0.0, 0.0], translation)
    rows = []
    native = {
        n: {
            "mass": m,
            "I": [0.2, 0.3, 0.4, 0.007, 0.018, -0.02],
            "com": COM,
            "q": EYE_Q,
        }
        for n, m in zip(g.LINKS, MASSES, strict=True)
    }

    # Place the manufactured wheel on its lower rim at impact and compensate
    # with a fixed base COM shift; total COM, orbital and linear sums are unchanged.
    nfree = (112_000_000 - 80_000_000) // dt_ns
    centre_hit = plus(
        centre,
        plus(scaled(dt * nfree, v), [0, 0, -9.81 * dt**2 * nfree * (nfree + 1) / 2]),
    )
    wheel_com_hit = plus(ref, plus([-0.40, 0, 0.12 + 0.04], COM))
    wheel_shift = plus(wheel_com_hit, scaled(-1, centre_hit))
    base_shift = scaled(-1.2 / 10, wheel_shift)

    def state():
        # Rows are algebraic fixtures for the evaluator, not an articulated
        # state integrator. The native angular and linear sums stay analytic.
        w = solve3(
            [[1.4, 0.049, 0.126], [0.049, 2.1, -0.14], [0.126, -0.14, 2.8]], spin
        )
        return {
            n: {
                "com": plus(
                    centre,
                    wheel_shift
                    if n == "link_4"
                    else base_shift
                    if n == "base_link"
                    else [0, 0, 0],
                ),
                "q": EYE_Q[:],
                "v": v[:],
                "w": w[:],
            }
            for n in g.LINKS
        }

    for end in range(80_000_000, 160_000_001, dt_ns):
        pre = state()
        j = [0.0, 0.0, 0.0]
        samples = []
        if positive and end == 112_000_000:
            j = [0.2, -0.1, 2.0]
            f = scaled(raw_order * raw_polarity / dt, j)
            samples = [
                {
                    "body1": WHEEL,
                    "body2": FLOOR,
                    "p": ref[:],
                    "n": [0, 0, raw_order],
                    "depth": 0.0004,
                    "f1": f,
                    "f2": scaled(-1, f),
                    "tau1": None,
                }
            ]
        arm = plus(ref, scaled(-1, centre))
        v = plus(v, plus(scaled(1 / 15.3, j), [0.0, 0.0, -9.81 * dt]))
        dr = scaled(dt, v)
        if samples:
            # Manufactured position integrator with nonzero discrete recenter
            # residual. Omitting deltaC x P1 must not be an algebraic identity.
            dr = plus(dr, [0.002, -0.001, -0.004])
        spin = plus(spin, plus(cross(arm, j), scaled(-1, cross(dr, scaled(15.3, v)))))
        centre = plus(centre, dr)
        rows.append(
            {
                "pre": pre,
                "post": state(),
                "contacts": samples,
                "sim_ns": end,
                "dt_ns": dt_ns,
                "step": end // dt_ns,
                "inertials": native,
                "gravity": [0, 0, -9.81],
            }
        )
    return rows


def score(rows, positive=True, sign=1, dt_ns=1_000_000, **extra):
    return g.score_case(
        rows, positive=positive, force_sign=sign, dt_ns=dt_ns, **KW, **extra
    )


class PassiveGateTests(unittest.TestCase):
    def test_positive_analytic_and_calibration_both_raw_polarities_and_order(self):
        for s in (-1, 1):
            reference = fixture(raw_polarity=s)
            self.assertEqual(g.calibrate(reference, dt_ns=1_000_000, **KW), s)
            for order in (-1, 1):
                for dt in (500_000, 1_000_000):
                    x = score(
                        fixture(dt_ns=dt, raw_order=order, raw_polarity=s),
                        sign=s,
                        dt_ns=dt,
                    )
                    self.assertEqual(x["observed_raw_normal_z_signs"], [order])
                    self.assertEqual(x["scored_steps"], 80_000_000 // dt)
                    self.assertEqual(x["contact_impulse_n_s"], (0.2, -0.1, 2.0))
                    self.assertLess(max(x["max_prefix_residual_P_HO_HC"]), 1e-11)
                    self.assertGreater(
                        x["max_step_post_instead_of_pre_lever_difference_n_m_s"], 0.003
                    )
                    self.assertTrue(
                        any(
                            abs(v) > 0.015
                            for r in x["ledger"]
                            for v in r["moving_center_transport"]
                        )
                    )
            with self.assertRaises(ValueError):
                score(reference, sign=-s)

    def test_offset_empty_witness_and_free_response(self):
        x = score(fixture(False), positive=False)
        self.assertEqual(x["native_contact_points"], 0)
        self.assertLess(max(x["max_prefix_residual_P_HO_HC"]), 2e-12)
        with self.assertRaisesRegex(ValueError, "offset"):
            score(fixture(), positive=False)
        with self.assertRaises(ValueError):
            score(fixture(False))

    def test_mirror_application_same_linear_fails_angular(self):
        r = fixture()
        hit = next(x for x in r if x["contacts"])
        point = hit["contacts"][0]
        expected_linear = point["f1"][:]
        point["p"][0] = 2 * hit["pre"]["link_0"]["com"][0] - point["p"][0]
        self.assertGreater(point["p"][0], -0.34)  # reflected and still on top face
        self.assertEqual(expected_linear, point["f1"])
        with self.assertRaisesRegex(ValueError, "finite moving tire"):
            score(r)

    def test_within_rim_wrong_application_passes_geometry_but_fails_moment(self):
        rows = fixture()
        p = next(x for x in rows if x["contacts"])["contacts"][0]["p"]
        p[1] += 0.019  # within 20mm half-axle; leaves the force unchanged
        with self.assertRaisesRegex(ValueError, "step residual P/H_O/H_C"):
            score(rows)

    def test_equal_and_opposite_geometry_errors_preserve_wrench_but_fail_tire(self):
        rows = fixture()
        hit = next(r for r in rows if r["contacts"])
        a, b = (deepcopy(hit["contacts"][0]) for _ in range(2))
        j = [x / 1000 for x in a["f1"]]
        baseline_moment = cross(a["p"], j)
        for key in ("f1", "f2"):
            a[key], b[key] = scaled(0.5, a[key]), scaled(0.5, b[key])
        a["p"][1] += 0.30
        b["p"][1] -= 0.30
        hit["contacts"] = [a, b]
        for x, y in zip(
            plus(cross(a["p"], scaled(0.5, j)), cross(b["p"], scaled(0.5, j))),
            baseline_moment,
            strict=True,
        ):
            self.assertAlmostEqual(x, y, places=14)
        with self.assertRaisesRegex(ValueError, "finite moving tire"):
            score(rows)

    def test_translated_world_and_reference(self):
        delta = (3.25, -2.5, 4.0)
        a = score(fixture())
        b = score(
            fixture(translation=delta),
            origin=delta,
            floor_top_xyz=(0.65 + delta[0], delta[1], delta[2]),
        )
        for key in (
            "contact_impulse_n_s",
            "sum_contact_moment_pre_com_n_m_s",
            "max_step_residual_P_HO_HC",
        ):
            for x, y in zip(a[key], b[key], strict=True):
                self.assertAlmostEqual(x, y, places=11)

    def test_multiple_distinct_contact_points_must_be_summed_once(self):
        rows = fixture()
        hit = next(r for r in rows if r["contacts"])
        a, b = (deepcopy(hit["contacts"][0]) for _ in range(2))
        for k in ("f1", "f2"):
            a[k], b[k] = scaled(0.5, a[k]), scaled(0.5, b[k])
        a["p"][1] -= 0.013
        b["p"][1] += 0.013
        hit["contacts"] = [a, b]
        out = score(rows)
        self.assertEqual(out["native_contact_points"], 2)
        self.assertLess(max(out["max_prefix_residual_P_HO_HC"]), 1e-11)

    def test_wrong_floor_height_with_both_impulse_balances_unchanged(self):
        # Both point and mechanism translated by 4 mm, 10x the reported
        # penetration. Both remain on one another and all vector balances
        # stay identical. Only the independently located fixed floor differs.
        rows = fixture(translation=(0, 0, 0.004))
        self.assertTrue(score(rows, floor_top_xyz=(0.65, 0, 0.004))["accepted"])
        with self.assertRaisesRegex(ValueError, "top-face contact"):
            score(rows)

    def test_native_wheel_geometry_with_rotated_local_inertial_axes(self):
        # Independent maps: R_world_link=Rz(90), R_link_inertial=Rx(90).
        # Their noncommuting product has quaternion (1,1,1,1)/2.
        root_half = 0.5**0.5
        c_link = [0.03, -0.01, 0.013]
        c_world = [0.8, -0.2, 0.11]
        body = (1.2, None, None, c_link, [root_half, root_half, 0, 0])
        link = (c_world, None, None, [0.5, 0.5, 0.5, 0.5])

        def from_cylinder(x, y, z):
            # Written from the fixture: origin (.4, 0, -.04), axle +linkY.
            dx, dy, dz = 0.4 + x - c_link[0], y - c_link[1], -0.04 + z - c_link[2]
            return plus(c_world, [-dy, dx, dz])

        for pos in ((0.072, 0.008, -0.096), (0.06, -0.02, -0.04)):
            g._on_tire(from_cylinder(*pos), link, body, depth=0.0)
        for pos in ((0.072, 0.021, -0.096), (0, 0, 0), (0, 0.01, -0.124)):
            with self.assertRaisesRegex(ValueError, "finite moving tire"):
                g._on_tire(from_cylinder(*pos), link, body, depth=0.0)

    def test_premature_contact_before_window_and_lag(self):
        r = fixture()
        extra = deepcopy(r[0])
        extra["step"] -= 1
        extra["sim_ns"] -= extra["dt_ns"]
        extra["contacts"] = deepcopy(next(x for x in r if x["contacts"])["contacts"])
        with self.assertRaisesRegex(ValueError, "quiet"):
            score([extra, *r])
        r = fixture()
        k = next(i for i, x in enumerate(r) if x["contacts"])
        r[k + 1]["contacts"], r[k]["contacts"] = r[k]["contacts"], []
        with self.assertRaisesRegex(ValueError, "finite moving tire"):
            score(r)
        # A coherently manufactured, one-tick-late point can pass both local
        # wheel and ground geometry. Timing of the unchanged force impulse must
        # still be rejected by the independent velocity-based balance.
        arm0 = r[k]["pre"]["link_4"]["com"]
        arm1 = r[k + 1]["pre"]["link_4"]["com"]
        dp = plus(arm1, scaled(-1, arm0))
        point = r[k + 1]["contacts"][0]
        point["p"] = plus(point["p"], dp)
        point["depth"] += abs(dp[2])
        with self.assertRaisesRegex(ValueError, "residual"):
            score(r)

    def test_mixed_rotation_spin_and_orbital_at_independent_noncoincident_centres(self):
        b = g._ledger(LINKS)
        phase = {
            n: {"com": [2.0, 1.0, 1.0], "v": [0, 0, 0], "q": EYE_Q, "w": [0, 0, 0]}
            for n in g.LINKS
        }
        # world spin = Rz(90)* I * (0,-1,0) for w=(1,0,0)
        phase["link_4"] = {
            "com": [3.0, 2.0, 1.0],
            "v": [0.0, 1.0, 2.0],
            "q": [cos(3.141592653589793 / 4), 0, 0, sin(3.141592653589793 / 4)],
            "w": [1.0, 0.0, 0.0],
        }
        _, x = g._phase(phase, b, (0.0, 0.0, 0.0))
        want = plus([0.3, -0.007, 0.02], cross([3.0, 2.0, 1.0], [0.0, 1.2, 2.4]))
        for a, b in zip(x["ho"], want, strict=True):
            self.assertAlmostEqual(a, b, places=13)
        self.assertNotEqual(x["ho"], x["hc"])

    def test_explicit_transport_identity_manufactured(self):
        c0 = (0.02, 0.03, 0.07)
        c1 = (0.022, 0.029, 0.066)
        p0 = (4, -2, 3)
        p1 = (4.2, -2.1, 4)
        ho0 = (0.2, 0.4, -0.9)
        ho1 = (0.5, 0.1, -1.0)
        h0 = plus(ho0, scaled(-1, cross(c0, p0)))
        h1 = plus(ho1, scaled(-1, cross(c1, p1)))
        dh = plus(h1, scaled(-1, h0))
        calc = g._recenter(
            plus(ho1, scaled(-1, ho0)), plus(p1, scaled(-1, p0)), c0, c1, p1, [0, 0, 0]
        )
        for a, b in zip(dh, calc, strict=True):
            self.assertAlmostEqual(a, b, places=13)
        self.assertGreater(
            max(abs(v) for v in cross(plus(c1, scaled(-1, c0)), p1)), 0.008
        )

    def test_rows_invalid_fail_closed(self):
        def missing_pre(r):
            del r[5]["pre"]

        def gap(r):
            r.pop(7)

        def duplicate(r):
            r.insert(5, deepcopy(r[5]))

        def stale(r):
            r[24]["pre"] = deepcopy(r[21]["pre"])

        def nan(r):
            r[5]["pre"]["link_4"]["w"][1] = float("nan")

        def nonunit(r):
            r[5]["post"]["link_4"]["q"] = [0, 0, 0, 0]

        def badsign(r):
            r[5]["inertials"]["link_4"]["I"][3] *= -1

        def reorder(r):
            r[5]["inertials"]["link_4"]["I"][3:] = [0.018, -0.02, 0.007]

        def nophys(r):
            r[5]["pre"].pop("dummy_link")

        def truncate(r):
            r.pop()

        def gravity(r):
            r[5]["gravity"] = [0, 0, 0]

        for bad in (
            missing_pre,
            gap,
            duplicate,
            stale,
            nan,
            nonunit,
            badsign,
            reorder,
            nophys,
            truncate,
            gravity,
        ):
            with self.subTest(bad=bad.__name__):
                r = fixture()
                bad(r)
                with self.assertRaises(ValueError):
                    score(r)

    def test_contact_mutations_and_equal_opposite_body(self):
        for field, val in (
            ("n", [1, 0, 0]),
            ("depth", -0.01),
            ("p", [8, 0.1, 0]),
            ("f2", [1, 2, 3]),
            ("body1", FLOOR),
            ("tau1", [0.0, 0.0, 0.0]),
            ("f1", [0, 0, float("nan")]),
        ):
            with self.subTest(field=field):
                r = fixture()
                hit = next(x for x in r if x["contacts"])
                hit["contacts"][0][field] = val
                with self.assertRaises(ValueError):
                    score(r)
        r = fixture()
        hit = next(x for x in r if x["contacts"])
        hit["contacts"] *= 2
        with self.assertRaisesRegex(ValueError, "duplicated contact"):
            score(r)
        r = fixture(False)
        r[3]["contacts"] = None
        with self.assertRaisesRegex(ValueError, "explicit"):
            score(r, positive=False)

    def test_raw_body_order_cant_be_inferred_from_xml_or_vector_z_alone(self):
        r = fixture()
        hit = next(x for x in r if x["contacts"])["contacts"][0]
        hit["n"] = [0, 0, -1]  # Normal metadata reversed, but not both point forces.
        with self.assertRaisesRegex(ValueError, "downward"):
            score(r)
        r = fixture()
        hit = next(x for x in r if x["contacts"])["contacts"][0]
        for k in ("f1", "f2"):
            hit[k][0] = 0.0
            hit[k][1] = 0.0  # mask actual signed friction
        with self.assertRaisesRegex(ValueError, "residual"):
            score(r)


if __name__ == "__main__":
    unittest.main()
