import json

import numpy as np
import pytest
from numpy.testing import assert_allclose

from duk_core.contact.rigid import RigidContact
from duk_core.contact.terrain import FlatTerrain
from duk_core.dynamics.plant import DukPlant
from duk_core.integrators.events import Event, lean_event
from duk_core.integrators.schemes import DormandPrince45, ExplicitRK4, SemiImplicitEuler
from duk_core.simulation.loop import TruthObserver, TruthSample, run_sampled
from duk_core.simulation.sensors import (
    IMU,
    EncoderSample,
    JointEncoders,
    SyntheticSensors,
)
from duk_core.simulation.trace import Trace


class Controller:
    def __init__(self):
        self.calls = []
        self.step_command = 0.02  # Synthetic command for verification.

    def step(self, t, observation):
        self.calls.append((t, observation))
        return np.array([self.step_command + t, 0, 0, 0])


class SpyPlant(DukPlant):
    def __init__(self, duk):
        super().__init__(
            duk,
            contact=RigidContact(("inactive", "inactive")),
            terrain=FlatTerrain(),
            friction=(0, 0),
        )
        self.evaluations = []

    def acceleration(self, t, q, v, tau, f_ext=None):
        self.evaluations.append((t, np.asarray(tau).copy()))
        return super().acceleration(t, q, v, tau, f_ext)


def test_trace_interval_means_and_frozen_events():
    trace = Trace({"average": ("W", "", "interval_mean"), "event": ("", "", "event")})
    payload = [{"time": 0.5}]
    trace.append(1, average=5, event=payload)
    trace.freeze()
    payload[0]["time"] = 0
    trace.channels["event"].values[0][0]["time"] = -1
    assert trace.to_dict()["channels"]["event"]["values"] == [[{"time": 0.5}]]
    assert (
        Trace.from_dict(trace.to_dict()).channels["average"].semantics
        == "interval_mean"
    )


@pytest.mark.parametrize(
    "scheme,options",
    [(ExplicitRK4(), {"substeps": 3}), (DormandPrince45(max_step=0.008), {})],
)
def test_sampled_zoh_schedule_round_trip_and_explicit_truth(
    duk, stance, tmp_path, scheme, options
):
    plant = SpyPlant(duk)
    controller = Controller()
    q = stance.q.copy()
    q[2] += 0.5
    trace = run_sampled(
        plant,
        scheme,
        controller,
        TruthObserver(),
        t_final=0.07,
        initial_state=(q, stance.v),
        control_period=0.02,
        schedule=[(0.021, "controller.step_command", 0.3)],
        **options,
    )
    ticks = np.array([t for t, _ in controller.calls])
    assert_allclose(ticks, [0, 0.02, 0.04, 0.06])
    assert all(
        isinstance(obs.measurement, TruthSample) and obs.estimate is None
        for _, obs in controller.calls
    )
    assert trace.metadata == {
        "observation_source": "truth",
        "parameter_status": "synthetic_research_only",
        "terminal_reason": "t_final",
    }
    commands = np.array([0.02, 0.04, 0.34, 0.36])
    channel = trace.channels["tau"]
    assert channel.semantics == "held_command"
    assert_allclose(
        channel.values[:, 0],
        commands[np.searchsorted(ticks, trace.time, side="right") - 1],
    )
    for t, tau in plant.evaluations:
        if np.min(np.abs(ticks - t)) > 1e-12:
            assert_allclose(tau[0], commands[np.searchsorted(ticks, t) - 1])
    records = [
        record for sample in trace.channels["schedule"].values for record in sample
    ]
    assert records == [
        {
            "field": "controller.step_command",
            "value": 0.3,
            "requested_time": 0.021,
            "effective_time": 0.04,
        }
    ]
    assert trace.time[-1] == 0.07
    portable = json.loads(json.dumps(trace.to_dict(), allow_nan=False))
    assert Trace.from_dict(portable).to_dict() == portable
    path = tmp_path / "trace.npz"
    trace.save(path)
    assert Trace.load(path).to_dict() == portable
    with pytest.raises(RuntimeError, match="frozen"):
        trace.append(1)


def _sensors(seed, noise):
    # Sensor parameters are explicit synthetic test values.
    return SyntheticSensors(
        IMU(
            seed=seed,
            gyro_noise=noise,
            acceleration_noise=noise,
            gyro_bias=[0, 0.01, 0],
            acceleration_bias=0,
        ),
        JointEncoders(
            seed=seed + 1,
            position_noise=noise,
            velocity_noise=noise,
            position_bias=0,
            velocity_bias=0,
        ),
    )


def test_sensors_are_seeded_and_observation_exposes_only_measurements_and_estimate(
    duk, stance
):
    plant = SpyPlant(duk)
    sample = _sensors(9, 0).sample(
        0,
        plant,
        stance.q,
        stance.v,
        plant.acceleration(0, stance.q, stance.v, np.zeros(4)),
    )
    assert_allclose(sample.imu.specific_force, 0, atol=1e-12)
    assert_allclose(sample.imu.angular_rate, [0, 0.01, 0])
    assert sample.imu.frame == "torso"
    assert_allclose(sample.encoders.position, stance.q[7:])
    assert_allclose(sample.encoders.velocity, 0)
    assert sample.encoders.joints == ("AB_L", "AB_R", "wheel_L", "wheel_R")

    class Estimator:
        def step(self, t, measurement):
            return measurement.encoders

    runs = []
    for _ in range(2):
        controller = Controller()
        trace = run_sampled(
            plant,
            SemiImplicitEuler(),
            controller,
            _sensors(9, 0.003),
            Estimator(),
            t_final=0.04,
            initial_state=(stance.q, stance.v),
            control_period=0.02,
        )
        assert trace.metadata["observation_source"] == "sensors"
        observations = [obs for _, obs in controller.calls]
        for obs in observations:
            assert not hasattr(obs, "q")
            assert isinstance(obs.estimate, EncoderSample)
            assert obs.measurement.imu.time == obs.time == obs.estimate.time
        runs.append(observations)
    for left, right in zip(*runs):
        assert_allclose(
            left.measurement.imu.angular_rate,
            right.measurement.imu.angular_rate,
            atol=0,
        )
        assert_allclose(left.estimate.position, right.estimate.position, atol=0)


def test_sampled_cut_joint_terminal_event_and_blind_controller(duk, stance):
    plant = DukPlant(
        duk,
        "cut_joint",
        contact=RigidContact(("inactive", "inactive")),
        terrain=FlatTerrain(),
        friction=(0, 0),
    )
    lift = plant.coordinates.evaluate(stance.q, stance.v)
    controller = Controller()
    events = [
        Event("nonterminal", lambda t, q, v: t - 0.012, terminal=False),
        lean_event(lambda t, q, v: t, 0.023),
    ]
    trace = run_sampled(
        plant,
        SemiImplicitEuler(),
        controller,
        t_final=0.1,
        control_period=0.02,
        initial_state=(lift.q, lift.T @ stance.v),
        events=events,
        event_tolerance=1e-9,
    )
    assert trace.terminal_reason == "lean"
    assert trace.metadata["observation_source"] == "none"
    assert all(
        obs.measurement is None and obs.estimate is None for _, obs in controller.calls
    )
    assert_allclose(trace.time[-1], 0.023, atol=1e-9, rtol=0)
    events = [event for hits in trace.channels["events"].values for event in hits]
    assert [event["name"] for event in events] == ["nonterminal", "lean"]
    assert_allclose(events[0]["time"], 0.012, atol=1e-9, rtol=0)
    assert trace.channels["loop_residual"].values.shape == (len(trace.time), 4)
