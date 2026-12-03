"""Use the wheel support model for encoder odometry and height."""

from dataclasses import dataclass

import numpy as np

from ..contact.wheel import wheel_contact
from ..multibody.algorithms import forward_kinematics
from ..robot.coordinates import ReducedState
from ..spatial import so3


@dataclass(frozen=True, slots=True)
class Estimate:
    state: ReducedState | None
    orientation: np.ndarray
    velocity_world: np.ndarray
    rolling: tuple[bool, bool]
    slip: tuple[bool, bool]
    imu_available: bool
    encoders_available: bool
    gyro_bias: np.ndarray | None = None
    acceleration_bias: np.ndarray | None = None
    covariance: np.ndarray | None = None


def reduced_state(plant, R, position, velocity, angular_rate, encoders, rolling):
    base = plant.duk.model.bodies[0].joint
    q = base.integrate(base.neutral(), np.r_[np.zeros(3), so3.log(R)], 1.0)
    q[:3] = position
    return ReducedState(
        np.r_[q, encoders.position],
        np.r_[R.T @ velocity, angular_rate, encoders.velocity],
        rolling,
    )


def wheel_kinematics(plant, state):
    model = plant.duk.model
    lift = plant.coordinates.evaluate(state.q, state.v)
    fk = forward_kinematics(model, lift.q, lift.T @ state.v)
    return [
        wheel_contact(model, fk, wheel, terrain=plant.terrain)
        for wheel in plant.duk.wheels
    ], lift.T


def contact_gate(wheels, contacts, threshold):
    slip = tuple(
        bool(closed and np.linalg.norm(wheel.velocity[:2]) > threshold)
        for wheel, closed in zip(wheels, contacts, strict=True)
    )
    return tuple(
        closed and not slipping for closed, slipping in zip(contacts, slip)
    ), slip


def sample_interval(previous_time, t, packet):
    if (
        not np.isfinite(t)
        or (previous_time is not None and t <= previous_time)
        or any(
            sample is not None and sample.time != t
            for sample in (packet.imu, packet.encoders)
        )
        or len(packet.contacts) != 2
    ):
        raise ValueError(
            "Estimator needs aligned sensor timestamps and increasing time"
        )
    interval = getattr(packet, "interval_imu", None)
    imu_samples = [packet.imu]
    if interval is not None:
        if (
            previous_time is None
            or interval.start != previous_time
            or (interval.sample is not None and interval.sample.time != t)
        ):
            raise ValueError("Estimator needs an aligned interval IMU sample")
        imu_samples.append(interval.sample)
    for sample in imu_samples:
        if sample is not None and (
            sample.frame != "torso"
            or not _valid_vector(sample.angular_rate, 3)
            or not _valid_vector(sample.specific_force, 3)
        ):
            raise ValueError("Expected finite IMU vectors in torso axes")
    if packet.encoders is not None and (
        packet.encoders.joints != ("AB_L", "AB_R", "wheel_L", "wheel_R")
        or not _valid_vector(packet.encoders.position, 4)
        or not _valid_vector(packet.encoders.velocity, 4)
    ):
        raise ValueError(
            "Expected finite left/right hip and relative wheel encoder vectors"
        )
    return 0.0 if previous_time is None else t - previous_time


def _valid_vector(value, size):
    return np.shape(value) == (size,) and np.isfinite(value).all()


def vector(value, size, *, minimum=None):
    result = np.broadcast_to(np.asarray(value, dtype=float), (size,)).copy()
    if not np.isfinite(result).all() or (
        minimum is not None and np.any(result < minimum)
    ):
        raise ValueError("Invalid estimator vector")
    return result
