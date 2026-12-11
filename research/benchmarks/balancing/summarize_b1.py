"""Check local B1/B2 run bundles and export compact, control-time curves (no ROS)."""

import argparse
import hashlib
import json
import math
import re
import zipfile
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from duk_core.experiments.bundle import RunBundle
from duk_core.experiments.schema import load_spec, thaw
from duk_core.metrics.control import effort_rms, settling_time

SPEC = Path(__file__).with_name("closed_loop_ekf_b1.json")
B2_SPEC = SPEC.with_name("closed_loop_ekf_b2.json")
PREFIX_PAIRS = (
    ("baseline", "ekf_low_mu", 0.2),
    ("ekf_dropout", "ekf_low_mu_dropout", 0.2),
    ("baseline", "ekf_dropout", 0.3),
    ("ekf_low_mu", "ekf_low_mu_dropout", 0.3),
)
PERIOD = 0.005
HORIZON = 0.9
UPRIGHT = 0.05596709157140772
BOUND = math.radians(2)
LIMITS = np.array([6.0, 6.0, 1.5, 1.5])


def need(ok, reason):
    if not ok:
        raise ValueError(reason)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def equal(a, b):
    return json.dumps(a, sort_keys=True, allow_nan=False) == json.dumps(
        b, sort_keys=True, allow_nan=False
    )


def near_metric(got, wanted):
    if wanted is None:
        return got is None
    return type(got) in (int, float) and math.isclose(
        got, wanted, rel_tol=1e-8, abs_tol=1e-10
    )


def release(value, name):
    # Only stable release receipts (including .postN and distributor labels).
    # Do not accept missing versions or silently project pre-releases to finals.
    m = re.fullmatch(
        r"(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)"
        r"(?:\.post[0-9]+)?(?:\+[a-zA-Z0-9]+(?:[._-][a-zA-Z0-9]+)*)?",
        value if isinstance(value, str) else "",
    )
    need(m, "invalid " + name + " release")
    return tuple(map(int, m.groups()))


def source_receipt(origin, expected_commit):
    commit = origin["git_commit"]
    need(
        isinstance(commit, str)
        and re.fullmatch(r"[0-9a-f]{40}", commit)
        and commit != "0" * 40
        and (expected_commit is None or commit == expected_commit),
        "missing/wrong source revision",
    )
    need(type(origin["git_dirty"]) is bool, "invalid git_dirty")
    packages = origin["packages"]
    for name, low in (("numpy", (1, 26, 0)), ("scipy", (1, 11, 0))):
        need(low <= release(packages[name], name) < (2, 0, 0), "unsupported " + name)
    need(release(origin["python"], "Python") >= (3, 10, 0), "unsupported Python")
    need(isinstance(origin["platform"], str) and origin["platform"].strip(), "platform")


def vector(x, n, name):
    a = np.asarray(x)
    need(a.shape == (n,) and a.dtype.kind in "fiu" and np.isfinite(a).all(), name)
    return a


def b2_layout(cs, n):
    # A relabelled contact frame, interval mean, or integer mask must not be
    # interpreted as an instantaneous two-wheel SI measurement.
    layout = {
        "q": ("mixed", "reduced", "sampled_state", (n, 11), "f"),
        "v": ("mixed", "reduced", "sampled_state", (n, 10), "f"),
        "tau": ("N m", "actuators", "held_command", (n, 4), "f"),
        "slip_velocities": (
            "m/s",
            "wheel contact tangents",
            "sampled_state",
            (n, 2, 2),
            "f",
        ),
        "contact_forces": ("N", "wheel contact", "sampled_state", (n, 2, 3), "f"),
        "contact_geometry_valid": ("", "wheel contact", "sampled_state", (n, 2), "b"),
        **{
            key: ("", "", "event", (n,), "O")
            for key in ("control", "estimate", "schedule")
        },
    }
    for key, (unit, frame, semantics, shape, kind) in layout.items():
        c = cs[key]
        need(
            (c.unit, c.frame, c.semantics, c.values.shape, c.values.dtype.kind)
            == (unit, frame, semantics, shape, kind),
            "wrong B2 channel contract: " + key,
        )


def b2_encoder_draws(seed, settings):
    """Replay the independent encoder stream, including masked packets."""
    rng = np.random.default_rng(np.random.SeedSequence(seed, spawn_key=(1,)))
    scales = [
        np.broadcast_to(settings[k + "_noise"], (4,)) for k in ("position", "velocity")
    ]
    while True:
        yield tuple(rng.normal(scale=scale) for scale in scales)


def prefix_signature(t, channels, stop):
    # Exclude the event row: its newly held command already sees the fault.
    if t[-1] < stop:
        return None
    mask = t < stop
    payload = {
        k: channels[k][mask].tolist() for k in ("q", "v", "tau", "control", "estimate")
    }
    payload["time"] = t[mask].tolist()
    data = json.dumps(payload, sort_keys=True, allow_nan=False, separators=(",", ":"))
    return {
        "rows": int(mask.sum()),
        "sha256": hashlib.sha256(data.encode()).hexdigest(),
    }


def case_output(path, arm, spec, seed, bounds, expected_commit=None, factorial=False):
    b = RunBundle.load(path)
    cfg, wanted = b.spec.to_dict(), spec.to_dict() | {"seed": seed}
    inp = {}
    for name in ("parameter", "geometry"):
        k = name + "_path"
        cfg.pop(k)  # The archive may have been moved to another computer.
        inp[name] = sha(Path(wanted.pop(k)))
        need(inp[name] == sha(path / "inputs" / (name + ".json")), name + " input")
    need(equal(cfg, wanted), "wrong scenario/seed")
    need(
        type(b.provenance["seed"]) is int and b.provenance["seed"] == seed,
        "wrong provenance seed",
    )
    source_receipt(b.provenance, expected_commit)
    if factorial and expected_commit is not None:
        need(
            not b.provenance["git_dirty"],
            "pinned B2 evidence requires a clean checkout",
        )
    need(
        b.provenance["parameter_status"] == "synthetic_research_only",
        "wrong parameter provenance",
    )
    need(b.trace.metadata["parameter_status"] == "synthetic_research_only", "scope")
    ekf = wanted["estimator"]["name"] == "ekf"
    has_blackout = any(
        ev["field"] == "sensors.encoder_dropout" and ev["value"] is True
        for ev in wanted["schedule"]
    )
    need(
        b.trace.metadata["observation_source"] == ("sensors" if ekf else "truth"),
        "wrong feedback source",
    )
    cs = b.trace.channels
    v = {k: x.values for k, x in cs.items()}
    t = b.trace.time
    if factorial:
        b2_layout(cs, len(t))
        enc = wanted["sensors"]["settings"]["encoders"]
        draws = b2_encoder_draws(seed, enc)
    complete = b.terminal_reason == "t_final" and t[-1] == HORIZON
    need(t[0] == 0 and t[-1] <= HORIZON, "invalid time endpoints")
    ref = np.arange(len(t)) * (PERIOD / 4)
    need(np.allclose(t[:-1], ref[:-1], atol=2e-12, rtol=0), "missing sample grid")
    need(
        b.terminal_reason != "t_final" or complete,
        "t_final trace ends before horizon",
    )
    if complete:
        need(len(t) == 721, "incomplete grid")
    ix = np.flatnonzero(np.isclose(t / PERIOD, np.rint(t / PERIOD), rtol=0, atol=1e-9))
    ix = ix[ix < len(t) - 1]  # Never count the held terminal report as a decision.
    tick = set(ix.tolist())
    need(
        v["q"].shape == (len(t), 11)
        and v["v"].shape == (len(t), 10)
        and v["tau"].shape == (len(t), 4),
        "unexpected plant/actuator dimensions",
    )
    need(
        np.allclose(np.linalg.norm(v["q"][:, 3:7], axis=1), 1, rtol=0, atol=1e-9),
        "invalid plant rotation",
    )
    R = Rotation.from_quat(v["q"][:, 3:7].copy())
    mat = R.as_matrix()
    lean = np.arctan2(-mat[:, 2, 0], np.hypot(mat[:, 0, 0], mat[:, 1, 0])) - UPRIGHT
    roll = np.arctan2(mat[:, 2, 1], mat[:, 2, 2])
    need(abs(lean[0] - 0.1) < 1e-11, "unexpected initial lean")
    tau = v["tau"]
    reports = v["control"]
    need(np.all(abs(tau) <= LIMITS), "torque limit")
    events = [(float(t[i]), e) for i, items in enumerate(v["schedule"]) for e in items]
    expected_events = [
        (
            x["time"],
            dict(
                field=x["field"],
                value=x["value"],
                effective_time=x["time"],
                requested_time=x["time"],
            ),
        )
        for x in wanted["schedule"]
        if x["time"] < t[-1]
    ]
    need(equal(events, expected_events), "unexpected/missing effective transition")
    obs = v.get("estimate", [None] * len(t))
    need(("estimate" in v) == ekf, "missing/unexpected estimator channel")
    missing = []
    angle_errors, v_errors, status, estimated_pitch = [], [], [], []
    rotvec_errors = []
    for i, report in enumerate(reports):
        req = np.asarray(report["requested"])
        need(
            req.shape == (4,)
            and req.dtype.kind in "fiu"
            and np.isfinite(req).all()
            and np.array_equal(np.clip(req, -LIMITS, LIMITS), tau[i])
            and report["saturated"] is bool(np.any(req != tau[i])),
            "requested/applied torque disagreement",
        )
        need(
            report["mode"] == "balance" and equal(report["applied"], tau[i].tolist()),
            "controller telemetry not equal to actual command",
        )
        if i not in tick:
            need(obs[i] is None, "estimate outside decision grid")
            if i:
                need(
                    equal(report, reports[i - 1]), "held report changed within interval"
                )
            continue
        drop = has_blackout and 0.3 <= t[i] < 0.32
        if factorial:
            # SyntheticSensors draws position then rate before masking. Reduced
            # q[7:]/v[6:] match the four measured hip and relative-wheel axes.
            q_noise, v_noise = next(draws)
        need(
            report["status"] == ("missing_state" if drop else "solved"),
            "control status",
        )
        if drop:
            need(
                np.all(tau[i] == 0) and np.all(np.asarray(report["requested"]) == 0),
                "missing-state command was not zero",
            )
            missing.append(float(t[i]))
        status.append(report["status"])
        if ekf:
            e = obs[i]
            need(
                isinstance(e, dict)
                and e["imu_available"] is True
                and e["encoders_available"] is (not drop)
                and (e["state"] is None) == drop,
                "observation/dropout contract",
            )
            est_matrix = np.asarray(e["orientation"], dtype=float)
            need(
                est_matrix.shape == (3, 3)
                and np.allclose(est_matrix.T @ est_matrix, np.eye(3), rtol=0, atol=1e-8)
                and abs(np.linalg.det(est_matrix) - 1) < 1e-8,
                "invalid estimator rotation",
            )
            est_rot = Rotation.from_matrix(est_matrix)
            v_world = vector(e["velocity_world"], 3, "invalid EKF world velocity")
            if not drop:
                state = e["state"]
                need(isinstance(state, dict), "invalid EKF control state")
                q_est = vector(state["q"], 11, "invalid EKF state position")
                v_est = vector(state["v"], 10, "invalid EKF state velocity")
                if factorial:
                    need(
                        np.array_equal(
                            q_est[7:], v["q"][i, 7:] + enc["position_bias"] + q_noise
                        )
                        and np.array_equal(
                            v_est[6:], v["v"][i, 6:] + enc["velocity_bias"] + v_noise
                        ),
                        "encoder samples do not match declared seed/decision",
                    )
                quat = q_est[3:7]
                need(
                    abs(np.linalg.norm(quat) - 1) < 1e-9
                    and np.allclose(
                        Rotation.from_quat(quat).as_matrix(),
                        est_matrix,
                        rtol=0,
                        atol=1e-8,
                    )
                    and np.allclose(
                        est_matrix @ v_est[:3], v_world, rtol=1e-8, atol=1e-9
                    ),
                    "EKF control state inconsistent with archived estimate",
                )
            relative = est_rot.inv() * R[i]
            angle_errors.append(float(relative.magnitude()))
            if factorial:
                rotvec_errors.append(relative.as_rotvec())
            v_errors.append(
                float(np.linalg.norm(R[i].apply(v["v"][i, :3].copy()) - v_world))
            )
            estimated_pitch.append(
                float(
                    np.arctan2(
                        -est_matrix[2, 0], np.hypot(est_matrix[0, 0], est_matrix[1, 0])
                    )
                )
                - UPRIGHT
            )
    valid = v["contact_geometry_valid"]
    speeds = np.linalg.norm(v["slip_velocities"], axis=-1)
    supported = valid & (v["contact_forces"][:, :, 2] > 2) & (t >= 0.200)[:, None]
    s = settling_time(t, lean, BOUND)
    metric = {
        "settling_time": s,
        "peak_lean": float(max(abs(lean))),
        "final_lean": abs(float(lean[-1])),
        "peak_roll": float(max(abs(roll))),
        "effort_rms": effort_rms(t, tau),
        "effort_peak": float(np.max(abs(tau))),
        "saturation_time": float(np.diff(t) @ [x["saturated"] for x in reports[:-1]]),
        "dropout_ticks": len(missing),
        "peak_slip": float(speeds[valid].max()) if valid.any() else None,
        "orientation_rmse": float(np.sqrt(np.mean(np.square(angle_errors))))
        if ekf
        else None,
        "velocity_rmse": float(np.sqrt(np.mean(np.square(v_errors)))) if ekf else None,
    }
    need(set(metric) == set(b.metrics), "unexpected/missing metric")
    for k, x in metric.items():
        need(near_metric(b.metrics[k], x), "archived metric mismatch: " + k)
    need(
        equal(thaw(b.acceptance_bounds), thaw(bounds))
        and equal(thaw(b.metric_settings), {"lean_threshold": BOUND}),
        "bounds/settings",
    )
    verdict = {
        k: (
            metric[k] is not None
            and limits.get("min", -np.inf) <= metric[k] <= limits.get("max", np.inf)
        )
        for k, limits in bounds.items()
    }
    need(equal(verdict, thaw(b.acceptance)), "archived acceptance mismatch")
    idx = [*ix, len(t) - 1]
    extra = {}
    if factorial:
        need(ekf and len(rotvec_errors) > 0, "no factorial EKF observations")
        extra["orientation_rmse_est_body_xyz_rad"] = np.sqrt(
            np.mean(np.square(rotvec_errors), axis=0)
        ).tolist()
        extra["matched_prefix"] = {
            str(stop): prefix_signature(t, v, stop) for stop in (0.2, 0.3)
        }
    return {
        **extra,
        "terminal_reason": b.terminal_reason,
        "completed_horizon": bool(complete),
        "accepted": bool(complete and all(verdict.values())),
        "criteria": verdict,
        "metrics": metric,
        "inputs_sha256": inp,
        "trace_sha256": sha(path / "trace.npz"),
        "source_commit": b.provenance["git_commit"],
        "source_dirty": b.provenance["git_dirty"],
        "python": b.provenance["python"],
        "platform": b.provenance["platform"],
        "packages": thaw(b.provenance["packages"]),
        "feedback_source": b.trace.metadata["observation_source"],
        "records": len(t),
        "decisions": len(ix),
        "missing_state_s": missing,
        "supported_postswitch_peak_slip_m_s_LR": [
            float(speeds[supported[:, j], j].max()) if supported[:, j].any() else None
            for j in range(2)
        ],
        "supported_postswitch_sample_count_LR": supported.sum(axis=0).tolist(),
        "curves": {
            "state_t_s": t[idx].tolist(),
            "plant_lean_rad": lean[idx].tolist(),
            "plant_roll_rad": roll[idx].tolist(),
            "command_t_s": t[ix].tolist(),
            "applied_torque_nm": tau[ix].tolist(),
            "controller_status": status,
            "estimate_t_s": t[ix].tolist() if ekf else [],
            "estimated_lean_rad": estimated_pitch,
            "orientation_error_rad": angle_errors,
            "world_velocity_error_m_s": v_errors,
        },
    }


def paired_results(cases, seeds, common_source):
    """Per-seed descriptive contrasts; never compare different final times."""
    out, mismatch = {}, False
    for seed in seeds:
        cell = {
            arm: cases[f"{arm}--seed-{seed}"]
            for arm in ("baseline", "ekf_low_mu", "ekf_dropout", "ekf_low_mu_dropout")
        }
        pairs = {}
        for a, b, stop in PREFIX_PAIRS:
            a_sig = cell[a].get("matched_prefix", {}).get(str(stop))
            b_sig = cell[b].get("matched_prefix", {}).get(str(stop))
            ok = (
                None
                if a_sig is None or b_sig is None or not common_source
                else a_sig == b_sig
            )
            mismatch |= ok is False
            pairs[f"{a}/{b}"] = {"before_s": stop, "matched": ok}
        contrasts = None
        if all(c.get("completed_horizon") for c in cell.values()) and all(
            v["matched"] is True for v in pairs.values()
        ):
            nominal, friction, dropout, both = (
                row["curves"]["plant_lean_rad"][-1] for row in cell.values()
            )
            contrasts = {
                "friction_without_dropout": friction - nominal,
                "friction_with_dropout": both - dropout,
                "dropout_without_friction_switch": dropout - nominal,
                "dropout_with_friction_switch": both - friction,
                "interaction": both - friction - dropout + nominal,
            }
        out[str(seed)] = {
            "paired_prefix": pairs,
            "signed_final_lean_contrasts_rad": contrasts,
        }
    return out, mismatch


def summarize(root, *, expected_commit=None, study="b1"):
    need(study in ("b1", "b2"), "unknown study")
    benchmark = B2_SPEC if study == "b2" else SPEC
    spec = load_spec(benchmark)
    cases = {}
    for arm, scenario in spec.cases():
        for seed in spec.data["seeds"]:
            name = f"{arm}--seed-{seed}"
            try:
                cases[name] = case_output(
                    root / name,
                    arm,
                    scenario,
                    seed,
                    spec.acceptance_for(arm),
                    expected_commit,
                    study == "b2",
                )
            except (
                KeyError,
                ValueError,
                TypeError,
                IndexError,
                OSError,
                zipfile.BadZipFile,
                EOFError,
            ) as exc:
                cases[name] = {
                    "accepted": False,
                    "invalid_evidence": type(exc).__name__
                    + ": "
                    + str(exc).replace(str(root.resolve()), "<bundles>"),
                }
    complete = [x for x in cases.values() if "invalid_evidence" not in x]
    source_keys = {
        json.dumps(
            [
                x[k]
                for k in (
                    "source_commit",
                    "source_dirty",
                    "packages",
                    "python",
                    "platform",
                )
            ],
            sort_keys=True,
        )
        for x in complete
    }
    mismatched_sources = len(source_keys) > 1
    extra, bad_pair = {}, False
    if study == "b2":
        paired, bad_pair = paired_results(
            cases, spec.data["seeds"], not mismatched_sources
        )
        extra = {"paired_by_seed": paired, "paired_prefix_mismatch": bad_pair}
    return {
        **extra,
        "schema": f"duk.{study}.summary.v1",
        "mixed_run_provenance": mismatched_sources,
        "scope": "offline synthetic reduced floating-base simulation; no ROS/Gazebo/R42/hardware validation",
        "benchmark_sha256": sha(benchmark),
        "cases": cases,
        "accepted": not mismatched_sources
        and not bad_pair
        and all(x["accepted"] for x in cases.values()),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bundles", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument(
        "--expected-commit", help="require this full Git SHA in every receipt"
    )
    p.add_argument("--study", choices=("b1", "b2"), default="b1")
    args = p.parse_args()
    result = summarize(
        args.bundles, expected_commit=args.expected_commit, study=args.study
    )
    with args.output.open("x", encoding="utf-8") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")
    return (
        2
        if result["mixed_run_provenance"]
        or result.get("paired_prefix_mismatch", False)
        or any("invalid_evidence" in x for x in result["cases"].values())
        else int(not result["accepted"])
    )


if __name__ == "__main__":
    raise SystemExit(main())
