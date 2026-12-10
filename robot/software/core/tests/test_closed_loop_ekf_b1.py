"""Public B1 protocol and evidence-gate regressions."""

import importlib.util
import json
import shutil
from pathlib import Path

import pytest

from duk_core.experiments.runner import run_experiment
from duk_core.experiments.schema import ExperimentSpec, load_spec
from duk_core.metrics.registry import benchmark_registry

ROOT = Path(__file__).resolve().parents[4]
BENCH = ROOT / "research" / "benchmarks" / "balancing"
loader = importlib.util.spec_from_file_location(
    "duk_b1_summary", BENCH / "summarize_b1.py"
)
b1 = importlib.util.module_from_spec(loader)
loader.loader.exec_module(b1)


def test_protocol_preserves_reference_plant_and_gains():
    s = load_spec(b1.SPEC)
    baseline = load_spec(BENCH / "lean_recovery_lqr_vs_wbc.json").baseline.to_dict()
    assert s.baseline.to_dict() == baseline | {"schedule": []}
    assert tuple(s.data["seeds"]) == (63, 64, 24)
    cases = {name: case.to_dict() for name, case in s.cases()}
    assert set(cases) == {
        "baseline",
        "truth_low_mu",
        "ekf_nominal",
        "ekf_low_mu_dropout",
    }
    for name, case in cases.items():
        for k in baseline.keys() - {"estimator", "sensors", "schedule"}:
            assert case[k] == baseline[k], (name, k)
    assert cases["ekf_low_mu_dropout"]["sensors"] == cases["ekf_nominal"]["sensors"]
    assert cases["ekf_low_mu_dropout"]["estimator"] == cases["ekf_nominal"]["estimator"]
    assert cases["ekf_low_mu_dropout"]["schedule"] == [
        *cases["truth_low_mu"]["schedule"],
        {"time": 0.3, "field": "sensors.encoder_dropout", "value": True},
        {"time": 0.32, "field": "sensors.encoder_dropout", "value": False},
    ]
    assert cases["truth_low_mu"]["schedule"] == [
        {"time": 0.2, "field": "plant.friction", "value": [0.08, 0.65]}
    ]


def test_missing_runs_are_not_excluded(tmp_path):
    report = b1.summarize(tmp_path)
    assert not report["accepted"] and len(report["cases"]) == 12
    assert all(
        "invalid_evidence" in row and not row["accepted"]
        for row in report["cases"].values()
    )


@pytest.fixture(scope="module")
def evidence(tmp_path_factory):
    p = tmp_path_factory.mktemp("b1-source")
    raw = json.loads(b1.SPEC.read_text())
    raw["seeds"] = [63]
    raw["variants"] = [v for v in raw["variants"] if v["name"] == "ekf_low_mu_dropout"]
    spec = ExperimentSpec.from_dict(raw, base_dir=BENCH)
    for ev in run_experiment(spec, registry=benchmark_registry()):
        ev.bundle.save(p / ev.name)
    return p, spec


@pytest.mark.slow
def test_actual_fold_validates_both_arms_and_final_state(evidence):
    p, spec = evidence
    for arm, cfg in spec.cases():
        row = b1.case_output(
            p / (arm + "--seed-63"), arm, cfg, 63, spec.acceptance_for(arm)
        )
        assert (
            row["records"] == 721
            and row["decisions"] == 180
            and row["completed_horizon"]
        )
        assert row["curves"]["state_t_s"][-1] == 0.9
        assert row["curves"]["command_t_s"][-1] == 0.895
        assert row["missing_state_s"] == (
            [0.3, 0.305, 0.31, 0.315] if arm.startswith("ekf") else []
        )
        assert row["accepted"] == all(row["criteria"].values())


@pytest.mark.slow
@pytest.mark.parametrize(
    "change,match",
    [
        ("metric", "archived metric"),
        ("flag", "archived acceptance"),
        ("seed", "wrong scenario"),
        ("bound", "bounds/settings"),
        ("input", "input"),
    ],
)
def test_tampered_or_mispaired_bundle_is_not_a_pass(tmp_path, evidence, change, match):
    p, s = evidence
    arm = "baseline"
    seed = 63
    c = s.baseline
    b = tmp_path / "run"
    shutil.copytree(p / "baseline--seed-63", b)
    if change == "seed":
        seed = 64
    elif change == "input":
        (b / "inputs/geometry.json").write_bytes(b"{}")
    else:
        target = b / ("metrics.json" if change == "metric" else "evaluation.json")
        data = json.loads(target.read_text())
        if change == "metric":
            data["final_lean"] = 0.2
        elif change == "flag":
            data["acceptance"]["settling_time"] = False
        else:
            data["acceptance_bounds"]["final_lean"]["max"] = 1
        target.write_text(json.dumps(data))
    with pytest.raises(ValueError, match=match):
        b1.case_output(b, arm, c, seed, s.acceptance_for(arm))


@pytest.mark.parametrize(
    "change,match",
    [
        ({"git_commit": "0" * 40}, "source revision"),
        ({"git_dirty": "false"}, "git_dirty"),
        ({"python": "wrong"}, "Python"),
        ({"platform": False}, "platform"),
        ({"packages": {"numpy": "2.3.5", "scipy": "1.17.1"}}, "unsupported numpy"),
        ({"packages": {"numpy": "1.26.4", "scipy": "1.10.0"}}, "unsupported scipy"),
        ({"packages": {"numpy": "1.26.4", "scipy": None}}, "scipy release"),
    ],
)
def test_invalid_runtime_receipts(change, match):
    origin = {
        "git_commit": "b" * 40,
        "git_dirty": False,
        "packages": {"numpy": "1.26.4", "scipy": "1.17.1"},
        "python": "3.12.16",
        "platform": "Linux",
    }
    b1.source_receipt(origin, None)
    with pytest.raises(ValueError, match="source revision"):
        b1.source_receipt(origin, "c" * 40)
    with pytest.raises(ValueError, match=match):
        b1.source_receipt(origin | change, None)


def test_mixed_platform_cannot_pass(monkeypatch, tmp_path):
    def row(path, *args):
        return {
            "accepted": True,
            "source_commit": "a" * 40,
            "source_dirty": False,
            "packages": {},
            "python": "3.12.16",
            "platform": "A" if path.name.endswith("24") else "B",
        }

    monkeypatch.setattr(b1, "case_output", row)
    report = b1.summarize(tmp_path)
    assert len(report["cases"]) == 12
    assert report["mixed_run_provenance"] and not report["accepted"]


@pytest.mark.slow
@pytest.mark.parametrize("fake", ["velocity_world", "state", "orientation"])
def test_malformed_estimator_samples_not_scored(tmp_path, evidence, fake):
    from duk_core.simulation.trace import Trace

    p, spec = evidence
    arm = "ekf_low_mu_dropout"
    b = tmp_path / "run"
    shutil.copytree(p / (arm + "--seed-63"), b)
    raw = Trace.load(b / "trace.npz").to_dict()
    e = raw["channels"]["estimate"]["values"][0]
    if fake == "velocity_world":
        e[fake] = e[fake][0]  # Broadcasting a scalar must not create a 3-D estimate.
    elif fake == "state":
        e[fake] = []
    else:
        e["state"]["q"][3:7] = [0, 0, 0, 1]  # Valid rotation, wrong state.
    Trace.from_dict(raw).save(b / "trace.npz")
    with pytest.raises(ValueError, match="EKF"):
        b1.case_output(b, arm, dict(spec.cases())[arm], 63, spec.acceptance_for(arm))


@pytest.mark.slow
@pytest.mark.parametrize("reason", ["cancelled", "t_final"])
def test_good_short_prefix_cannot_pass(tmp_path, evidence, reason):
    from duk_core.simulation.trace import Trace

    p, spec = evidence
    arm = "baseline"
    b = tmp_path / "run"
    shutil.copytree(p / (arm + "--seed-63"), b)
    raw = Trace.load(b / "trace.npz").to_dict()
    # Score an already-settled early prefix ending midway through a held interval.
    n = 402
    raw["time"] = raw["time"][:n]
    for c in raw["channels"].values():
        c["values"] = c["values"][:n]
    raw["metadata"]["terminal_reason"] = reason
    Trace.from_dict(raw).save(b / "trace.npz")
    if reason == "t_final":
        with pytest.raises(ValueError, match="ends before horizon"):
            b1.case_output(b, arm, spec.baseline, 63, spec.acceptance_for(arm))
        return
    # Recompute all archived prefix metrics, as an optimistic prefix-only gate would.
    import math

    import numpy as np

    q = np.asarray(raw["channels"]["q"]["values"])
    x, y, z, w = q[:, 3:7].T
    lean = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)) - b1.UPRIGHT
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    tau = np.asarray(raw["channels"]["tau"]["values"])
    t = np.asarray(raw["time"])
    v = {k: c["values"] for k, c in raw["channels"].items()}
    metrics = json.loads((b / "metrics.json").read_text())
    metrics.update(
        final_lean=abs(lean[-1]),
        peak_lean=max(abs(lean)),
        peak_roll=max(abs(roll)),
        effort_peak=float(np.abs(tau).max()),
        effort_rms=math.sqrt(np.diff(t) @ np.sum(tau[:-1] ** 2, axis=1) / t[-1]),
        saturation_time=np.diff(t) @ [s["saturated"] for s in v["control"][:-1]],
        peak_slip=float(
            np.linalg.norm(v["slip_velocities"], axis=-1)[
                np.asarray(v["contact_geometry_valid"])
            ].max()
        ),
    )
    (b / "metrics.json").write_text(json.dumps(metrics))
    row = b1.case_output(b, arm, spec.baseline, 63, spec.acceptance_for(arm))
    assert all(row["criteria"].values())  # Only completion prevents the false pass.
    assert not row["completed_horizon"] and not row["accepted"]
