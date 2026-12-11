from copy import deepcopy
from pathlib import Path

import pytest
from conftest import _REPO

from duk_core.experiments.bundle import RunBundle
from duk_core.experiments.cli import main
from duk_core.experiments.runner import run_experiment
from duk_core.experiments.schema import ExperimentSpec, ScenarioSpec, load_spec, thaw
from duk_core.metrics.control import effort_rms, settling_time, tracking_rms
from duk_core.metrics.registry import benchmark_registry

_ROOT = _REPO / "research/benchmarks"
_FREE = _ROOT / "dynamics/free_flight_conservation.json"
_AGREEMENT = _ROOT / "dynamics/formulation_agreement.json"


def test_all_benchmarks_validate_with_registered_metrics():
    files = sorted(_ROOT.glob("*/*.json"))
    assert {p.relative_to(_ROOT).as_posix() for p in files} == {
        "balancing/closed_loop_ekf_b1.json",
        "balancing/closed_loop_ekf_b2.json",
        "balancing/lean_recovery_lqr_vs_wbc.json",
        "balancing/whole_body_priority.json",
        "contact/drop_touchdown.json",
        "contact/rolling_refinement.json",
        "dynamics/formulation_agreement.json",
        "dynamics/free_flight_conservation.json",
        "estimation/slip_and_dropout.json",
    }
    registry = benchmark_registry()
    for path in files:
        spec = load_spec(path)
        assert isinstance(spec, ExperimentSpec)
        assert spec.data["status"] == "synthetic_research_only"
        assert set(spec.data["metrics"]) <= registry.metrics.keys()
        for field in ("geometry_path", "parameter_path"):
            assert Path(spec.baseline.data[field]).is_file()


@pytest.mark.parametrize("path, expected", [(_FREE, 1), (_AGREEMENT, 2)])
def test_fastest_benchmarks_run_and_bundle_round_trips(path, expected, tmp_path):
    spec = load_spec(path)
    runs = list(run_experiment(spec, registry=benchmark_registry()))
    assert len(runs) == expected
    for evaluation in runs:
        bundle = evaluation.bundle
        assert set(bundle.metrics) == set(spec.data["metrics"])
        assert all(evaluation.acceptance.values())
        with pytest.raises(TypeError):
            bundle.spec.data["terrain"]["z0"] = 2
        directory = tmp_path / evaluation.name
        bundle.save(directory)
        loaded = RunBundle.load(directory)
        assert loaded.terminal_reason == bundle.terminal_reason
        assert loaded.events == bundle.events
        assert loaded.spec == bundle.spec
        assert loaded.metrics == bundle.metrics
        assert len(loaded.provenance["parameter_sha256"]) == 64
        assert loaded.trace.to_dict() == bundle.trace.to_dict()


def test_bad_fields_have_paths_and_truth_requires_an_explicit_selection():
    good = load_spec(_FREE).baseline.to_dict()
    candidate = deepcopy(good)
    candidate["initial_state"]["hip_angle"] = "95deg"
    with pytest.raises(ValueError, match=r"scenario.initial_state.hip_angle"):
        ScenarioSpec.from_dict(candidate)
    candidate = deepcopy(good)
    candidate["sensors"]["truth"] = True
    with pytest.raises(ValueError, match=r"scenario.sensors.truth"):
        ScenarioSpec.from_dict(candidate)
    candidate = deepcopy(good)
    candidate["schedule"] = [
        {"field": "sensors.imu_dropout", "time": 0.005, "value": True}
    ]
    with pytest.raises(ValueError, match=r"scenario.schedule\[0\].field"):
        ScenarioSpec.from_dict(candidate)
    experiment = load_spec(_FREE)
    data = thaw(experiment.data)
    data["sweeps"] = [{"path": "contact.missing", "values": [0]}]
    with pytest.raises(ValueError, match=r"experiment.sweeps\[0\].path"):
        ExperimentSpec.from_dict(data, base_dir=experiment.base_dir)


def test_cli_run_report_and_time_weighted_metrics(tmp_path, capsys):
    registry = benchmark_registry()
    assert main(registry, ["run", str(_FREE), "--out", str(tmp_path)]) == 0
    assert main(registry, ["report", str(tmp_path)]) == 0
    assert "energy_drift" in capsys.readouterr().out
    assert tracking_rms([0, 1, 4], [0, 2, 2]) == pytest.approx((10 / 3) ** 0.5)
    assert effort_rms([0, 1, 4], [[1], [3], [100]]) == pytest.approx(7**0.5)
    assert settling_time([0, 1, 4], [3, 2, 0], 1) == pytest.approx(2.5)
