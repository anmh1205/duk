import numpy as np
import pytest
from conftest import _REPO

from duk_core.experiments.runner import run_scenario
from duk_core.experiments.schema import ScenarioSpec, load_spec
from duk_core.simulation.session import SimulationSession


@pytest.fixture
def scenario():
    return load_spec(
        _REPO / "research/benchmarks/dynamics/free_flight_conservation.json"
    ).baseline


def test_stepped_session_matches_batch(scenario):
    batch = run_scenario(scenario)
    session = SimulationSession().start(scenario)
    prefix = session.snapshot()
    period = scenario.data["control_period"]
    assert session.run_until(period / 2) == period

    while session.status == "running":
        session.step()
    bundle = session.finish()

    assert session.finish() is bundle
    assert bundle.spec == batch.spec
    assert bundle.terminal_reason == batch.terminal_reason == "t_final"
    assert prefix.time == 0.0
    np.testing.assert_array_equal(prefix.trace.time, [0.0])
    np.testing.assert_array_equal(prefix.q, bundle.trace.channels["q"].values[0])
    np.testing.assert_array_equal(prefix.v, bundle.trace.channels["v"].values[0])
    np.testing.assert_array_equal(bundle.trace.time, batch.trace.time)
    for name, channel in bundle.trace.channels.items():
        expected = batch.trace.channels[name]
        assert (channel.unit, channel.frame, channel.semantics) == (
            expected.unit,
            expected.frame,
            expected.semantics,
        )
        if channel.semantics == "event":
            assert channel.values.tolist() == expected.values.tolist()
        else:
            np.testing.assert_allclose(
                channel.values, expected.values, rtol=0, atol=1e-12
            )


def test_paused_edit_records_requested_and_effective_time(scenario):
    session = SimulationSession().start(scenario)
    session.step()
    entry = {"time": 0.006, "field": "controller.torque", "value": [0, 0, 0.1, -0.1]}
    with pytest.raises(RuntimeError, match="Pause"):
        session.add_schedule(entry["time"], entry["field"], entry["value"])

    session.pause()
    assert session.status == "paused"
    session.add_schedule(entry["time"], entry["field"], entry["value"])
    bundle = session.finish()
    assert bundle.events == (
        {
            "field": entry["field"],
            "value": entry["value"],
            "requested_time": entry["time"],
            "effective_time": 0.01,
            "source": "user",
        },
    )
    assert bundle.provenance["user_schedule"][0]["time"] == entry["time"]
    data = scenario.to_dict()
    data["schedule"] = [entry]
    batch = run_scenario(ScenarioSpec.from_dict(data))
    np.testing.assert_allclose(
        bundle.trace.channels["q"].values,
        batch.trace.channels["q"].values,
        atol=1e-12,
        rtol=0,
    )


def test_edit_without_eligible_tick_is_rejected(scenario):
    session = SimulationSession().start(scenario)
    session.run_until(0.025)
    session.pause()
    with pytest.raises(ValueError, match="no eligible control tick"):
        session.add_schedule(0.025, "controller.torque", [0, 0, 0, 0])


@pytest.mark.parametrize("before_start", [False, True])
def test_cancel_stops_at_last_completed_tick(scenario, before_start):
    session = SimulationSession()
    if before_start:
        session.cancel()
    session.start(scenario)
    if not before_start:
        session.step(2)
        session.pause()
        session.cancel()
    prefix = session.snapshot()
    assert session.run_until(prefix.time) == prefix.time
    bundle = session.finish()
    assert session.status == bundle.terminal_reason == "cancelled"
    np.testing.assert_array_equal(bundle.trace.time, prefix.trace.time)
    assert not bundle.metrics
