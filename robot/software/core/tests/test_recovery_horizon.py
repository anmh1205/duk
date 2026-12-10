"""A recovery verdict needs the declared horizon, not just a favorable prefix."""

import json
from types import SimpleNamespace

import numpy as np
import pytest
from conftest import _REPO

from duk_core.experiments.bundle import RunBundle
from duk_core.experiments.cli import main
from duk_core.experiments.schema import load_spec, thaw
from duk_core.metrics.registry import benchmark_registry

_BENCHMARKS = _REPO / "research/benchmarks"
_RECOVERY = _BENCHMARKS / "balancing/lean_recovery_lqr_vs_wbc.json"


@pytest.mark.parametrize(
    "reason, time, expected",
    [
        ("t_final", [0.0, 0.1], 1),
        (None, [0.0, 0.1], 0),
        ("lean", [0.0, 0.1], 0),
        ("t_final", [], 0),
        ("t_final", [0.1], 0),
        ("t_final", [0.0, np.nextafter(0.1, 0.0)], 0),
        ("t_final", [0.0, np.nextafter(0.1, 1.0)], 0),
        ("t_final", [0.0, np.nan], 0),
        ("t_final", [0.0, np.inf], 0),
    ],
)
def test_complete_horizon_needs_reason_and_exact_endpoints(reason, time, expected):
    measure = benchmark_registry().metrics["complete_horizon"]
    trace = SimpleNamespace(terminal_reason=reason, time=np.array(time))
    value = measure(
        SimpleNamespace(trace=trace, spec=SimpleNamespace(data={"duration": 0.1}))
    )
    assert type(value) is int and value == expected


def _study(path):
    spec = load_spec(path)
    data = thaw(spec.data)
    data.update(baseline=spec.baseline.to_dict(), seeds=[63], variants=[])
    return data


def _sweep(tmp_path, name, data, expected_status):
    spec = tmp_path / f"{name}.json"
    output = tmp_path / name
    spec.write_text(json.dumps(data), encoding="utf-8")
    assert (
        main(benchmark_registry(), ["sweep", str(spec), "--out", str(output)])
        == expected_status
    )
    return RunBundle.load(output / "baseline--seed-63")


def test_lean_guard_prefix_rejected_only_by_new_recovery_requirement(tmp_path, capsys):
    data = _study(_RECOVERY)
    estimator = _study(_BENCHMARKS / "estimation/slip_and_dropout.json")["baseline"]
    initial = data["baseline"]["initial_state"]
    data["baseline"].update(
        duration=0.1,
        estimator=estimator["estimator"],
        sensors=estimator["sensors"],
        initial_state={
            "name": "stance",
            "hip_angle": initial["hip_angle"],
            "preload": True,
            "velocity": [0, 0, 0, 0, 1, 0, 0, 0, 0, 0],
        },
        stop_conditions=[{"name": "lean", "threshold": 0.058, "terminal": True}],
    )
    required = _sweep(tmp_path, "recovery", data, 1)
    assert required.terminal_reason == "lean"
    assert 0.0025 < required.trace.time[-1] < 0.0026
    assert required.metrics["complete_horizon"] == 0
    assert required.acceptance == {
        "complete_horizon": False,
        "settling_time": True,
        "final_lean": True,
        "qp_failures": True,
    }
    capsys.readouterr()
    # report displays archived failures; its exit code is not an acceptance signal.
    assert main(benchmark_registry(), ["report", str(tmp_path / "recovery")]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert any(line.startswith("complete_horizon") and "fail" in line for line in lines)

    data["metrics"].remove("complete_horizon")
    del data["acceptance"]["complete_horizon"]
    original = _sweep(tmp_path, "original_bounds", data, 0)
    assert original.terminal_reason == required.terminal_reason
    assert np.array_equal(original.trace.time, required.trace.time)
    assert original.metrics == {
        k: v for k, v in required.metrics.items() if k != "complete_horizon"
    }
    assert len(original.acceptance) == 3 and all(original.acceptance.values())


def test_terminal_touchdown_study_does_not_require_a_full_horizon(tmp_path):
    data = _study(_BENCHMARKS / "contact/drop_touchdown.json")
    data["baseline"]["stop_conditions"][0]["terminal"] = True
    bundle = _sweep(tmp_path, "first_touchdown", data, 0)
    assert bundle.terminal_reason == "gap_0"
    assert (
        bundle.trace.time[-1]
        == bundle.metrics["touchdown_time"]
        < data["baseline"]["duration"]
    )
    assert "complete_horizon" not in bundle.metrics
    assert all(bundle.acceptance.values())
