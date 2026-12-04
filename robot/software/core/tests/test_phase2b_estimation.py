from dataclasses import replace

import numpy as np
from conftest import _REPO
from numpy.testing import assert_allclose
from scipy.stats import chi2

from duk_core.dynamics.inverse import static_equilibrium
from duk_core.estimation.ekf import FloatingBaseEKF
from duk_core.experiments.schema import load_spec
from duk_core.metrics.estimation import nees
from duk_core.metrics.registry import benchmark_registry
from duk_core.simulation.sensors import sample_initial_error
from duk_core.spatial import so3

_SPEC = _REPO / "research/benchmarks/estimation/slip_and_dropout.json"


def _setup(plant):
    spec = load_spec(_SPEC)
    data = spec.baseline.data
    state = static_equilibrium(plant, data["initial_state"]["hip_angle"])
    out = plant.acceleration(0, state.q, state.v, state.tau)
    rotation = plant.duk.model.bodies[0].joint.transform(state.q[:7]).R
    return spec, data, state, out, rotation


def test_ekf_ensemble_nees_uses_so3_error_and_prior_draws(rolling_plant):
    spec, data, state, out, true_R = _setup(rolling_plant)
    settings = data["estimator"]["settings"]
    imu = data["sensors"]["settings"]["imu"]
    period = data["control_period"]
    values = []
    for seed in spec.data["seeds"]:
        sensors = benchmark_registry().sensors["synthetic"](
            seed, **data["sensors"]["settings"]
        )
        estimator = FloatingBaseEKF(
            rolling_plant,
            **{
                **settings,
                "initial_orientation": so3.log(true_R),
                "initial_gyro_bias": imu["gyro_bias"],
                "initial_acceleration_bias": imu["acceleration_bias"],
                "initial_error": sample_initial_error(seed, settings["initial_std"]),
                "gyro_bias_walk": 0,
                "acceleration_bias_walk": 0,
            },
        )
        for i in range(25):
            t = i * period
            sample = estimator.step(
                t, sensors.sample(t, rolling_plant, state.q, state.v, out)
            )
        residual = np.r_[
            so3.log(sample.orientation.T @ true_R),
            -sample.velocity_world,
            np.asarray(imu["gyro_bias"]) - sample.gyro_bias,
            np.asarray(imu["acceleration_bias"]) - sample.acceleration_bias,
        ]
        values.append(nees(residual, sample.covariance))
    # One posterior per independent trial, at t = 24 control periods.
    interval = chi2.ppf([0.025, 0.975], 12 * len(values)) / len(values)
    average = np.mean(values)
    print(f"Ensemble NEES {average:.4f}, interval {interval}, seeds {values}")
    assert interval[0] <= average <= interval[1]


def test_ekf_bias_convergence_and_yaw_variance_growth_without_a_heading_reference(
    rolling_plant,
):
    spec, data, state, out, true_R = _setup(rolling_plant)
    sensors = benchmark_registry().sensors["synthetic"](
        spec.data["seeds"][0], **data["sensors"]["settings"]
    )
    estimator = FloatingBaseEKF(rolling_plant, **data["estimator"]["settings"])
    yaw = true_R[2]
    prior_yaw = yaw @ estimator.P[:3, :3] @ yaw
    period = data["control_period"]
    for i in range(101):
        t = i * period
        estimate = estimator.step(
            t, sensors.sample(t, rolling_plant, state.q, state.v, out)
        )
    imu = data["sensors"]["settings"]["imu"]
    g_error = np.linalg.norm(estimate.gyro_bias - imu["gyro_bias"])
    z_error = abs(estimate.acceleration_bias[2] - imu["acceleration_bias"][2])
    assert g_error < 0.35 * np.linalg.norm(imu["gyro_bias"])
    assert z_error < 0.35 * abs(imu["acceleration_bias"][2])
    assert_allclose(estimate.covariance, estimate.covariance.T, atol=1e-13)
    assert np.linalg.eigvalsh(estimate.covariance).min() > 0
    # No rolling measurements enter after encoder loss. Yaw has no absolute datum.
    start = yaw @ estimate.covariance[:3, :3] @ yaw
    for i in range(101, 151):
        t = i * period
        packet = replace(
            sensors.sample(t, rolling_plant, state.q, state.v, out), encoders=None
        )
        estimate = estimator.step(t, packet)
        assert estimate.state is None and not any(estimate.rolling)
    final = yaw @ estimate.covariance[:3, :3] @ yaw
    print(
        f"Gyro bias error {g_error:.6f}, vertical accel bias error {z_error:.6f}, yaw variance {prior_yaw:.8f} -> {start:.8f} -> {final:.8f}"
    )
    assert final > max(start, prior_yaw)
    assert start >= 0.99 * prior_yaw


def test_both_estimators_gate_injected_slip_and_handle_sensor_dropout(slip_benchmark):
    spec, runs = slip_benchmark
    for run in runs:
        assert all(run.acceptance.values()), dict(run.bundle.metrics)
        assert run.bundle.trace.metadata["observation_source"] == "sensors"
        if run.name.startswith("physical_slip"):
            assert (
                run.bundle.metrics["peak_slip"]
                > spec.baseline.data["estimator"]["settings"]["slip_threshold"]
            )
        reports = run.bundle.trace.channels["estimate"].values
        for time, report in zip(run.bundle.trace.time, reports, strict=True):
            if report is None:
                continue
            if 0.04 <= time < 0.08:
                assert report["slip"] == [True, True]
                assert report["rolling"] == [False, False]
            if 0.10 <= time < 0.14:
                assert report["rolling"] == [False, False]
