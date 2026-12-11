"""Run the four-cell EKF protocol and exercise its cross-arm evidence gates."""

import importlib.util
import json
import shutil
from pathlib import Path

import numpy as np
import pytest

from duk_core.experiments.runner import run_experiment
from duk_core.experiments.schema import ExperimentSpec, load_spec
from duk_core.metrics.registry import benchmark_registry
from duk_core.simulation.trace import Trace

BENCH = Path(__file__).resolve().parents[4] / "research/benchmarks/balancing"
loader = importlib.util.spec_from_file_location("b2_score", BENCH / "summarize_b1.py")
score = importlib.util.module_from_spec(loader)
loader.loader.exec_module(score)
ARMS = ("baseline", "ekf_low_mu", "ekf_dropout", "ekf_low_mu_dropout")


def test_only_declared_factors_change():
    b1, b2 = map(load_spec, (score.SPEC, score.B2_SPEC))
    old = {n: s.to_dict() for n, s in b1.cases()}
    new = {n: s.to_dict() for n, s in b2.cases()}
    assert tuple(new) == ARMS
    assert tuple(b2.data["seeds"]) == tuple(b1.data["seeds"]) == (63, 64, 24)
    assert new["baseline"] == old["ekf_nominal"]
    assert new["ekf_low_mu_dropout"] == old["ekf_low_mu_dropout"]
    assert new["ekf_low_mu"] == new["baseline"] | {
        "schedule": [{"time": 0.200, "field": "plant.friction", "value": [0.08, 0.65]}]
    }
    assert new["ekf_dropout"] == new["baseline"] | {
        "schedule": [
            {"time": 0.300, "field": "sensors.encoder_dropout", "value": True},
            {"time": 0.320, "field": "sensors.encoder_dropout", "value": False},
        ]
    }
    for key in ("metrics", "metric_settings", "acceptance"):
        assert b2.data[key] == b1.data[key]
    for name in ARMS:
        reference = "ekf_low_mu_dropout" if "dropout" in name else "ekf_nominal"
        assert b2.acceptance_for(name) == b1.acceptance_for(reference)


def test_prefix_excludes_fault_row_and_includes_estimate_and_command():
    t = np.array([0, 0.00125, 0.0025])
    channels = {
        k: np.array([1, 1, 1]) for k in ("q", "v", "tau", "control", "estimate")
    }
    wanted = score.prefix_signature(t, channels, 0.0025)
    assert wanted["rows"] == 2
    for k in channels:
        altered = channels | {k: np.array([1, 1, 2])}
        assert score.prefix_signature(t, altered, t[2]) == wanted
        altered[k][1] = 5
        assert score.prefix_signature(t, altered, t[2]) != wanted
    assert score.prefix_signature(t, channels, 0.00375) is None


def four_rows():
    return {
        f"{arm}--seed-24": {
            "completed_horizon": True,
            "matched_prefix": {"0.2": "start", "0.3": b},
            "curves": {"plant_lean_rad": [final]},
        }
        for arm, b, final in zip(ARMS, ("n", "f", "n", "f"), (1, -2, 3, 6), strict=True)
    }


@pytest.mark.parametrize(
    "change", ["clean", "mixed", "before_event", "short", "absent"]
)
def test_contrasts_never_mix_horizons_or_sources(change):
    cases = four_rows()
    if change == "before_event":
        cases["ekf_dropout--seed-24"]["matched_prefix"]["0.2"] = "other"
    elif change == "short":
        cases["baseline--seed-24"]["completed_horizon"] = False
    elif change == "absent":
        cases["ekf_low_mu--seed-24"] = {"invalid_evidence": "missing"}
    paired, mismatch = score.paired_results(cases, [24], change != "mixed")
    assert mismatch is (change == "before_event")
    assert paired["24"]["signed_final_lean_contrasts_rad"] == (
        {
            "friction_without_dropout": -3,
            "friction_with_dropout": 3,
            "dropout_without_friction_switch": 2,
            "dropout_with_friction_switch": 8,
            "interaction": 6,
        }
        if change == "clean"
        else None
    )


def test_missing_archive_is_not_accepted(tmp_path):
    out = score.summarize(tmp_path, study="b2")
    assert out["schema"] == "duk.b2.summary.v1"
    assert not out["accepted"] and len(out["cases"]) == 12
    assert all("invalid_evidence" in row for row in out["cases"].values())
    assert all(
        row["signed_final_lean_contrasts_rad"] is None
        for row in out["paired_by_seed"].values()
    )


@pytest.mark.slow
def test_real_four_cell_outputs_are_checked_and_mislabelled_run_rejected(tmp_path):
    raw = json.loads(score.B2_SPEC.read_text())
    raw["seeds"] = [63]
    spec = ExperimentSpec.from_dict(raw, base_dir=BENCH)
    cases = {}
    cfg = dict(spec.cases())
    for result in run_experiment(spec, registry=benchmark_registry()):
        arm = result.name.split("--")[0]
        directory = tmp_path / result.name
        result.bundle.save(directory)
        row = score.case_output(
            directory, arm, cfg[arm], 63, spec.acceptance_for(arm), factorial=True
        )
        cases[result.name] = row
        assert row["decisions"] == 180
        assert row["records"] == 721
        assert row["completed_horizon"]
        assert row["missing_state_s"] == (
            [0.3, 0.305, 0.31, 0.315] if "dropout" in arm else []
        )
        assert np.linalg.norm(
            row["orientation_rmse_est_body_xyz_rad"]
        ) == pytest.approx(row["metrics"]["orientation_rmse"])
    # Relabel every metadata copy. A seed label is not a seed witness.
    trial = tmp_path / "baseline--seed-63"
    fake = tmp_path / "copied-as-seed-64"
    shutil.copytree(trial, fake)
    for name in ("spec", "provenance"):
        f = fake / (name + ".json")
        obj = json.loads(f.read_text())
        f.write_text(json.dumps(obj | {"seed": 64}))
    with pytest.raises(ValueError, match="encoder samples do not match declared seed"):
        score.case_output(
            fake,
            "baseline",
            cfg["baseline"],
            64,
            spec.acceptance_for("baseline"),
            factorial=True,
        )

    prov = json.loads((fake / "provenance.json").read_text()) | {"git_dirty": True}
    (fake / "provenance.json").write_text(json.dumps(prov))
    with pytest.raises(ValueError, match="clean checkout"):
        score.case_output(
            fake,
            "baseline",
            cfg["baseline"],
            64,
            spec.acceptance_for("baseline"),
            prov["git_commit"],
            True,
        )

    tr = Trace.load(trial / "trace.npz").to_dict()
    for field, value in (
        ("unit", "cm/s"),
        ("frame", "world"),
        ("semantics", "interval_mean"),
    ):
        bad = tr["channels"]["slip_velocities"].copy()
        tr["channels"]["slip_velocities"][field] = value
        with pytest.raises(ValueError, match="channel contract"):
            score.b2_layout(Trace.from_dict(tr).channels, len(tr["time"]))
        tr["channels"]["slip_velocities"] = bad

    paired, mismatch = score.paired_results(cases, [63], True)
    assert not mismatch
    assert all(x["matched"] for x in paired["63"]["paired_prefix"].values())
    assert paired["63"]["signed_final_lean_contrasts_rad"] is not None
    with pytest.raises(ValueError, match="wrong scenario/seed"):
        score.case_output(
            tmp_path / "ekf_dropout--seed-63",
            "ekf_low_mu",
            cfg["ekf_low_mu"],
            63,
            spec.acceptance_for("ekf_low_mu"),
            factorial=True,
        )


def test_encoded_seed_witness_consumes_both_draws_even_through_blackout():
    enc = {"position_noise": 0, "velocity_noise": 0.008}
    by_seed = {}
    for seed in (63, 64, 24):
        draws = score.b2_encoder_draws(seed, enc)
        observed = [next(draws) for _ in range(66)]
        # Scalar reference, not the implementation's vector calls.
        rng = np.random.Generator(
            np.random.PCG64(np.random.SeedSequence(seed, spawn_key=(1,)))
        )
        expect = rng.standard_normal(66 * 8).reshape(66, 8)
        np.testing.assert_array_equal([q for q, _ in observed], np.zeros((66, 4)))
        np.testing.assert_array_equal([v for _, v in observed], 0.008 * expect[:, 4:])
        by_seed[seed] = observed[64][1].tolist()
        assert by_seed[seed] != observed[60][1].tolist()
    assert len({tuple(x) for x in by_seed.values()}) == 3
